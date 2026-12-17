/**
 * @file    eRob70H100I.c
 * @brief   eRob70H100I 单轴零差云控自定义 CAN 协议驱动实现
 * @note    1. 遵循《eRunner V1.7》第 7 章与附录 A:
 *             - 请求 COB-ID = 0x640 + ID, 应答 COB-ID = 0x5C0 + ID, 全字段大端序
 *             - 读正常 5B (<BE32> + 0x3E), 读异常 1B (0x80)
 *             - 写正常 1B (0x3E), 写异常 5B (<ErrBE32> + 0x3E), 严格按 DLC 区分
 *          2. ISR 中仅读 FDCAN1 RX FIFO0 并静态入队, 零阻塞、零日志
 *          3. 全部内核对象采用静态分配, 零堆分配、零第三方协议栈依赖
 */

#include "eRob70H100I.h"
#include "fdcan.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"
#include "ulog.h"
#include <string.h>

#define EROB_RX_QUEUE_DEPTH             (24U)
#define EROB_DWT_LAR_UNLOCK_KEY         (0xC5ACCE55U)
#define EROB_ENABLE_DROP_GRACE_MS       (100U)

typedef enum
{
    EROB_XACT_READ = 0,
    EROB_XACT_WRITE
} eRob_XactType_t;

typedef struct
{
    uint32_t std_id;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t tick_ms;
} eRob_CanFrame_t;

typedef struct
{
    uint8_t  inited;
    uint8_t  dwt_ready;
    uint8_t  quiet_active;
    uint32_t quiet_until_ms;
    uint32_t pending_abort_mask; /* 超时待取消的 FDCAN 硬件 Tx Buffer 掩码 */

    uint32_t xact_ok_cnt;
    uint32_t timeout_cnt;
    uint32_t late_rx_cnt;
    uint32_t rtt_min_us;
    uint32_t rtt_max_us;
    uint64_t rtt_sum_us;
} eRob_BusCtx_t;

static StaticQueue_t         s_rx_queue_cb;
static eRob_CanFrame_t       s_rx_queue_buf[EROB_RX_QUEUE_DEPTH];
static osMessageQueueId_t    s_rx_queue = NULL;
static eRob_BusCtx_t         s_bus;
static volatile uint32_t     s_rx_drop_cnt = 0U;
static volatile uint32_t     s_busoff_cnt = 0U;

static uint8_t prv_time_before(uint32_t now, uint32_t deadline)
{
    return ((int32_t)(now - deadline) < 0) ? 1U : 0U;
}

static uint32_t prv_time_elapsed(uint32_t now, uint32_t start)
{
    return (uint32_t)(now - start);
}

static void prv_put_be16(uint8_t *dst, uint16_t val)
{
    dst[0] = (uint8_t)((val >> 8) & 0xFFU);
    dst[1] = (uint8_t)(val & 0xFFU);
}

static void prv_put_be32(uint8_t *dst, uint32_t val)
{
    dst[0] = (uint8_t)((val >> 24) & 0xFFU);
    dst[1] = (uint8_t)((val >> 16) & 0xFFU);
    dst[2] = (uint8_t)((val >> 8) & 0xFFU);
    dst[3] = (uint8_t)(val & 0xFFU);
}

static uint32_t prv_get_be32(const uint8_t *src)
{
    return (((uint32_t)src[0] << 24) |
            ((uint32_t)src[1] << 16) |
            ((uint32_t)src[2] << 8)  |
            ((uint32_t)src[3]));
}

static void prv_dwt_init(void)
{
    uint32_t start_cyc;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = EROB_DWT_LAR_UNLOCK_KEY;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    start_cyc = DWT->CYCCNT;
    __NOP();
    __NOP();
    __NOP();
    __NOP();

    s_bus.dwt_ready = (DWT->CYCCNT != start_cyc) ? 1U : 0U;
}

static uint32_t prv_len_to_fdcan_dlc(uint8_t len)
{
    switch (len)
    {
        case 0U: return FDCAN_DLC_BYTES_0;
        case 1U: return FDCAN_DLC_BYTES_1;
        case 2U: return FDCAN_DLC_BYTES_2;
        case 3U: return FDCAN_DLC_BYTES_3;
        case 4U: return FDCAN_DLC_BYTES_4;
        case 5U: return FDCAN_DLC_BYTES_5;
        case 6U: return FDCAN_DLC_BYTES_6;
        case 7U: return FDCAN_DLC_BYTES_7;
        default: return FDCAN_DLC_BYTES_8;
    }
}

static uint8_t prv_fdcan_dlc_to_len(uint32_t dlc)
{
    switch (dlc)
    {
        case FDCAN_DLC_BYTES_0: return 0U;
        case FDCAN_DLC_BYTES_1: return 1U;
        case FDCAN_DLC_BYTES_2: return 2U;
        case FDCAN_DLC_BYTES_3: return 3U;
        case FDCAN_DLC_BYTES_4: return 4U;
        case FDCAN_DLC_BYTES_5: return 5U;
        case FDCAN_DLC_BYTES_6: return 6U;
        case FDCAN_DLC_BYTES_7: return 7U;
        case FDCAN_DLC_BYTES_8: return 8U;
        default:                return 0U;
    }
}

static const char *prv_lec_to_str(uint32_t lec)
{
    switch (lec)
    {
        case FDCAN_PROTOCOL_ERROR_NONE:      return "NONE";
        case FDCAN_PROTOCOL_ERROR_STUFF:     return "STUFF";
        case FDCAN_PROTOCOL_ERROR_FORM:      return "FORM";
        case FDCAN_PROTOCOL_ERROR_ACK:       return "ACK_ERR";
        case FDCAN_PROTOCOL_ERROR_BIT1:      return "BIT1";
        case FDCAN_PROTOCOL_ERROR_BIT0:      return "BIT0";
        case FDCAN_PROTOCOL_ERROR_CRC:       return "CRC";
        case FDCAN_PROTOCOL_ERROR_NO_CHANGE: return "NO_CHG";
        default:                             return "UNK";
    }
}

static void prv_deg_to_int_frac(float deg, char *sign_ch, long *int_part, unsigned long *frac_part)
{
    double val = (double)deg;
    long   scaled;

    if (val < 0.0)
    {
        *sign_ch = '-';
        val = -val;
    }
    else
    {
        *sign_ch = '+';
    }

    scaled = (long)(val * 100.0 + 0.5);
    *int_part  = scaled / 100L;
    *frac_part = (unsigned long)(scaled % 100L);
}

static eRob_Status_t prv_send_std_frame(uint32_t std_id, const uint8_t *data, uint8_t len, uint32_t *out_tx_buf)
{
    FDCAN_TxHeaderTypeDef tx_hdr;
    uint8_t               tx_buf[8] = {0};

    if (out_tx_buf != NULL)
    {
        *out_tx_buf = 0U;
    }

    if ((len > 8U) || ((len > 0U) && (data == NULL)))
    {
        return EROB_ERR_PARAM;
    }

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
    {
        return EROB_ERR_HAL;
    }

    if (len > 0U)
    {
        (void)memcpy(tx_buf, data, len);
    }

    tx_hdr.Identifier          = std_id & 0x7FFU;
    tx_hdr.IdType              = FDCAN_STANDARD_ID;
    tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
    tx_hdr.DataLength          = prv_len_to_fdcan_dlc(len);
    tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_hdr.MessageMarker       = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, tx_buf) != HAL_OK)
    {
        return EROB_ERR_HAL;
    }

    if (out_tx_buf != NULL)
    {
        *out_tx_buf = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
    }

    return EROB_OK;
}

/**
 * @brief  排空 RX 队列中残留帧；静默隔离期内到达的自定义 CAN 应答帧计入 late_rx_cnt
 */
static void prv_drain_rx_queue(uint8_t count_late)
{
    eRob_CanFrame_t frame;

    if (s_rx_queue == NULL)
    {
        return;
    }

    while (osMessageQueueGet(s_rx_queue, &frame, NULL, 0U) == osOK)
    {
        if ((count_late != 0U) &&
            (frame.std_id >= (EROB_COB_ID_RX_BASE + EROB_NODE_ID_MIN)) &&
            (frame.std_id <= (EROB_COB_ID_RX_BASE + EROB_NODE_ID_MAX)))
        {
            s_bus.late_rx_cnt++;
        }
    }
}

static void prv_update_rtt(uint32_t start_cyc, uint32_t start_tick_ms)
{
    uint32_t rtt_us;

    if (s_bus.dwt_ready != 0U)
    {
        uint32_t cycles = DWT->CYCCNT - start_cyc;
        uint32_t mhz    = SystemCoreClock / 1000000U;
        rtt_us = (mhz > 0U) ? (cycles / mhz) : 0U;
    }
    else
    {
        rtt_us = prv_time_elapsed(osKernelGetTickCount(), start_tick_ms) * 1000U;
    }

    if ((s_bus.xact_ok_cnt == 0U) || (rtt_us < s_bus.rtt_min_us))
    {
        s_bus.rtt_min_us = rtt_us;
    }
    if (rtt_us > s_bus.rtt_max_us)
    {
        s_bus.rtt_max_us = rtt_us;
    }
    s_bus.rtt_sum_us += (uint64_t)rtt_us;
    s_bus.xact_ok_cnt++;
}

/**
 * @brief  取消 FDCAN 硬件中挂起待重发的超时请求帧，防止 AutoRetransmission 在静默窗后幽灵重发
 */
static void prv_abort_tx_mask(uint32_t tx_buf_mask)
{
    s_bus.pending_abort_mask |= tx_buf_mask;
    if (s_bus.pending_abort_mask == 0U)
    {
        return;
    }

    if (HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, s_bus.pending_abort_mask) != 0U)
    {
        (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, s_bus.pending_abort_mask);
    }

    if (HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, s_bus.pending_abort_mask) == 0U)
    {
        s_bus.pending_abort_mask = 0U;
    }
}

static void prv_enter_bus_quiet(uint32_t tx_buf_mask)
{
    prv_abort_tx_mask(tx_buf_mask);
    s_bus.quiet_active   = 1U;
    s_bus.quiet_until_ms = osKernelGetTickCount() + EROB_BUS_QUIET_MS;
    s_bus.timeout_cnt++;
}

/**
 * @brief  核心半双工一问一答事务引擎 (Read / WriteData / WriteCmd)
 * @param  bypass_quiet  1: 仅限急停通道, 跳过静默隔离窗直接发帧
 */
static eRob_Status_t prv_transact(uint8_t node_id,
                                  eRob_XactType_t type,
                                  const uint8_t *tx_data,
                                  uint8_t tx_len,
                                  int32_t *out_read_val,
                                  uint32_t *out_comm_err,
                                  uint8_t bypass_quiet)
{
    uint32_t        tx_id;
    uint32_t        rx_id;
    uint32_t        tx_buf_mask = 0U;
    uint32_t        start_tick;
    uint32_t        start_cyc;
    uint32_t        deadline;
    eRob_CanFrame_t frame;
    eRob_Status_t   st;

    if (out_comm_err != NULL)
    {
        *out_comm_err = EROB_COMM_ERR_NONE;
    }

    if (s_bus.inited == 0U)
    {
        return EROB_ERR_NOT_INIT;
    }

    if ((node_id < EROB_NODE_ID_MIN) || (node_id > EROB_NODE_ID_MAX) ||
        (tx_data == NULL) || (tx_len == 0U) || (tx_len > 8U))
    {
        return EROB_ERR_PARAM;
    }

    eRob_BusServiceQuiet();
    if (((s_bus.quiet_active != 0U) || (s_bus.pending_abort_mask != 0U)) && (bypass_quiet == 0U))
    {
        return EROB_ERR_BUS_QUIET;
    }

    if (bypass_quiet != 0U)
    {
        /* 急停直发前先取消可能残留挂起的旧发送帧 */
        prv_abort_tx_mask(0U);
    }

    prv_drain_rx_queue(s_bus.quiet_active);

    tx_id = EROB_COB_ID_TX_BASE + (uint32_t)node_id;
    rx_id = EROB_COB_ID_RX_BASE + (uint32_t)node_id;

    start_tick = osKernelGetTickCount();
    start_cyc  = (s_bus.dwt_ready != 0U) ? DWT->CYCCNT : 0U;
    deadline   = start_tick + EROB_XACT_TIMEOUT_MS;

    st = prv_send_std_frame(tx_id, tx_data, tx_len, &tx_buf_mask);
    if (st != EROB_OK)
    {
        return st;
    }

    for (;;)
    {
        uint32_t now       = osKernelGetTickCount();
        uint32_t remain_ms = prv_time_before(now, deadline) ? (deadline - now) : 0U;

        if (osMessageQueueGet(s_rx_queue, &frame, NULL, remain_ms) != osOK)
        {
            prv_enter_bus_quiet(tx_buf_mask);
            return EROB_ERR_TIMEOUT;
        }

        if (frame.std_id != rx_id)
        {
            if (prv_time_before(osKernelGetTickCount(), deadline) == 0U)
            {
                prv_enter_bus_quiet(tx_buf_mask);
                return EROB_ERR_TIMEOUT;
            }
            continue;
        }

        /* 命中目标节点应答帧 0x5C0 + ID, 严格按 DLC 区分成功与异常 */
        if (type == EROB_XACT_READ)
        {
            if ((frame.dlc == 5U) && (frame.data[4] == EROB_RESP_OK_BYTE))
            {
                prv_update_rtt(start_cyc, start_tick);
                if (out_read_val != NULL)
                {
                    *out_read_val = (int32_t)prv_get_be32(frame.data);
                }
                return EROB_OK;
            }
            if ((frame.dlc == 1U) && (frame.data[0] == EROB_RESP_READ_ERR_BYTE))
            {
                prv_update_rtt(start_cyc, start_tick);
                return EROB_ERR_READ_ABNORMAL;
            }

            ULOG_WARNING("[eRob%u] unexpected READ resp: DLC=%u B0=0x%02X B4=0x%02X",
                         (unsigned int)node_id, (unsigned int)frame.dlc,
                         (unsigned int)frame.data[0], (unsigned int)frame.data[4]);
            return EROB_ERR_READ_ABNORMAL;
        }
        else
        {
            /* 写操作成功必为 1B [0x3E], 异常必为 5B [<ErrBE32> 0x3E] */
            if ((frame.dlc == 1U) && (frame.data[0] == EROB_RESP_OK_BYTE))
            {
                prv_update_rtt(start_cyc, start_tick);
                return EROB_OK;
            }
            if ((frame.dlc == 5U) && (frame.data[4] == EROB_RESP_OK_BYTE))
            {
                uint32_t comm_err = prv_get_be32(frame.data);
                prv_update_rtt(start_cyc, start_tick);
                if (out_comm_err != NULL)
                {
                    *out_comm_err = comm_err;
                }
                return EROB_ERR_PROTO_NAK;
            }

            ULOG_WARNING("[eRob%u] unexpected WRITE resp: DLC=%u B0=0x%02X B4=0x%02X",
                         (unsigned int)node_id, (unsigned int)frame.dlc,
                         (unsigned int)frame.data[0], (unsigned int)frame.data[4]);
            return EROB_ERR_PROTO_NAK;
        }
    }
}

/* ============================= HAL FDCAN 回调 (ISR) ============================= */

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((hfdcan->Instance != FDCAN1) || ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U))
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        FDCAN_RxHeaderTypeDef rx_hdr;
        eRob_CanFrame_t       frame;

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_hdr, frame.data) != HAL_OK)
        {
            break;
        }

        if ((rx_hdr.IdType != FDCAN_STANDARD_ID) || (rx_hdr.RxFrameType != FDCAN_DATA_FRAME))
        {
            continue;
        }

        frame.std_id  = rx_hdr.Identifier & 0x7FFU;
        frame.dlc     = prv_fdcan_dlc_to_len(rx_hdr.DataLength);
        frame.tick_ms = HAL_GetTick();

        if ((s_rx_queue == NULL) || (osMessageQueuePut(s_rx_queue, &frame, 0U, 0U) != osOK))
        {
            s_rx_drop_cnt++;
        }
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if (hfdcan->Instance != FDCAN1)
    {
        return;
    }

    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        /* STM32H7 FDCAN 不会自动退出 Bus-Off, 需清 INIT 位触发恢复序列 */
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
        s_busoff_cnt++;
    }
}

eRob_Status_t eRob_BusInit(void)
{
    osMessageQueueAttr_t q_attr;

    if (s_bus.inited != 0U)
    {
        return EROB_OK;
    }

    (void)memset(&s_bus, 0, sizeof(s_bus));
    prv_dwt_init();

    if (s_rx_queue == NULL)
    {
        (void)memset(&q_attr, 0, sizeof(q_attr));
        q_attr.name    = "eRobRxQ";
        q_attr.cb_mem  = &s_rx_queue_cb;
        q_attr.cb_size = sizeof(s_rx_queue_cb);
        q_attr.mq_mem  = s_rx_queue_buf;
        q_attr.mq_size = sizeof(s_rx_queue_buf);

        s_rx_queue = osMessageQueueNew(EROB_RX_QUEUE_DEPTH, sizeof(eRob_CanFrame_t), &q_attr);
        if (s_rx_queue == NULL)
        {
            return EROB_ERR_HAL;
        }
    }

    /* 接收全部标准数据帧进入 FIFO0, 拒绝扩展帧与远程帧 */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE,
                                     FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        return EROB_ERR_HAL;
    }

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        return EROB_ERR_HAL;
    }

    if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF,
                                       0U) != HAL_OK)
    {
        return EROB_ERR_HAL;
    }

    s_bus.inited = 1U;
    ULOG_INFO("[eRob Bus] FDCAN1 ready @1Mbps Classic (DWT=%u, timeout=%ums, quiet=%ums)",
              (unsigned int)s_bus.dwt_ready,
              (unsigned int)EROB_XACT_TIMEOUT_MS,
              (unsigned int)EROB_BUS_QUIET_MS);

    return EROB_OK;
}

void eRob_BusServiceQuiet(void)
{
    uint32_t now;

    if (s_bus.inited == 0U)
    {
        return;
    }

    /* 持续推进超时挂起发送帧的硬件取消确认 */
    if (s_bus.pending_abort_mask != 0U)
    {
        prv_abort_tx_mask(0U);
    }

    if (s_bus.quiet_active == 0U)
    {
        return;
    }

    /* 静默隔离期内持续排空迟到帧并统计 late_rx_cnt */
    prv_drain_rx_queue(1U);

    now = osKernelGetTickCount();
    if ((prv_time_before(now, s_bus.quiet_until_ms) == 0U) && (s_bus.pending_abort_mask == 0U))
    {
        /* 窗满且确认旧帧不再挂起、队列已空后再解除隔离 */
        prv_drain_rx_queue(1U);
        s_bus.quiet_active = 0U;
    }
}

uint8_t eRob_BusIsQuiet(void)
{
    eRob_BusServiceQuiet();
    return ((s_bus.quiet_active != 0U) || (s_bus.pending_abort_mask != 0U)) ? 1U : 0U;
}

void eRob_BusGetStats(eRob_BusStats_t *out_stats)
{
    if (out_stats == NULL)
    {
        return;
    }

    out_stats->xact_ok_cnt    = s_bus.xact_ok_cnt;
    out_stats->timeout_cnt    = s_bus.timeout_cnt;
    out_stats->late_rx_cnt    = s_bus.late_rx_cnt;
    out_stats->rx_drop_cnt    = s_rx_drop_cnt;
    out_stats->busoff_cnt     = s_busoff_cnt;
    out_stats->rtt_min_us     = (s_bus.xact_ok_cnt > 0U) ? s_bus.rtt_min_us : 0U;
    out_stats->rtt_avg_us     = (s_bus.xact_ok_cnt > 0U)
                                    ? (uint32_t)(s_bus.rtt_sum_us / (uint64_t)s_bus.xact_ok_cnt)
                                    : 0U;
    out_stats->rtt_max_us     = s_bus.rtt_max_us;
    out_stats->quiet_active   = s_bus.quiet_active;
    out_stats->quiet_until_ms = s_bus.quiet_until_ms;
}

eRob_Status_t eRob_ReadReg(uint8_t node_id, uint16_t index, int32_t *out_val)
{
    uint8_t tx[2];

    if (out_val == NULL)
    {
        return EROB_ERR_PARAM;
    }

    prv_put_be16(&tx[0], index);
    return prv_transact(node_id, EROB_XACT_READ, tx, 2U, out_val, NULL, 0U);
}

eRob_Status_t eRob_ReadSubReg(uint8_t node_id, uint16_t index, uint16_t sub_index, int32_t *out_val)
{
    uint8_t tx[4];

    if (out_val == NULL)
    {
        return EROB_ERR_PARAM;
    }

    prv_put_be16(&tx[0], index);
    prv_put_be16(&tx[2], sub_index);
    return prv_transact(node_id, EROB_XACT_READ, tx, 4U, out_val, NULL, 0U);
}

eRob_Status_t eRob_WriteReg(uint8_t node_id, uint16_t index, int32_t val, uint32_t *out_comm_err)
{
    uint8_t tx[6];

    prv_put_be16(&tx[0], index);
    prv_put_be32(&tx[2], (uint32_t)val);
    return prv_transact(node_id, EROB_XACT_WRITE, tx, 6U, NULL, out_comm_err, 0U);
}

eRob_Status_t eRob_WriteSubReg(uint8_t node_id, uint16_t index, uint16_t sub_index, int32_t val, uint32_t *out_comm_err)
{
    uint8_t tx[8];

    prv_put_be16(&tx[0], index);
    prv_put_be16(&tx[2], sub_index);
    prv_put_be32(&tx[4], (uint32_t)val);
    return prv_transact(node_id, EROB_XACT_WRITE, tx, 8U, NULL, out_comm_err, 0U);
}

eRob_Status_t eRob_WriteCmd(uint8_t node_id, uint16_t index, uint8_t has_arg, int32_t arg, uint32_t *out_comm_err)
{
    uint8_t tx[6];
    uint8_t len;

    prv_put_be16(&tx[0], index);
    if (has_arg != 0U)
    {
        prv_put_be32(&tx[2], (uint32_t)arg);
        len = 6U;
    }
    else
    {
        len = 2U;
    }

    return prv_transact(node_id, EROB_XACT_WRITE, tx, len, NULL, out_comm_err, 0U);
}

static void prv_set_state(eRob_Axis_t *axis, eRob_State_t new_state, const char *reason)
{
    if (axis->state != new_state)
    {
        eRob_State_t old_state = axis->state;
        axis->state = new_state;
        ULOG_INFO("[eRob%u] state %s -> %s (%s)",
                  (unsigned int)axis->cfg.node_id,
                  eRob_StateName(old_state),
                  eRob_StateName(new_state),
                  (reason != NULL) ? reason : "-");
    }
}

static void prv_record_comm_err(eRob_Axis_t *axis, uint16_t reg_or_cmd, uint32_t comm_err)
{
    axis->last_comm_err = comm_err;
    ULOG_WARNING("[eRob%u] NAK idx=0x%04X err=0x%04lX (%s)",
                 (unsigned int)axis->cfg.node_id,
                 (unsigned int)reg_or_cmd,
                 (unsigned long)comm_err,
                 eRob_CommErrName(comm_err));
}

static eRob_Status_t prv_axis_write_reg(eRob_Axis_t *axis, uint16_t index, int32_t val)
{
    uint32_t      comm_err = EROB_COMM_ERR_NONE;
    eRob_Status_t st;

    st = eRob_WriteReg(axis->cfg.node_id, index, val, &comm_err);
    if (st == EROB_ERR_PROTO_NAK)
    {
        prv_record_comm_err(axis, index, comm_err);
    }
    return st;
}

static eRob_Status_t prv_axis_write_cmd(eRob_Axis_t *axis, uint16_t index, uint8_t has_arg, int32_t arg, uint8_t bypass_quiet)
{
    uint8_t       tx[6];
    uint8_t       len;
    uint32_t      comm_err = EROB_COMM_ERR_NONE;
    eRob_Status_t st;

    prv_put_be16(&tx[0], index);
    if (has_arg != 0U)
    {
        prv_put_be32(&tx[2], (uint32_t)arg);
        len = 6U;
    }
    else
    {
        len = 2U;
    }

    st = prv_transact(axis->cfg.node_id, EROB_XACT_WRITE, tx, len, NULL, &comm_err, bypass_quiet);
    if (st == EROB_ERR_PROTO_NAK)
    {
        prv_record_comm_err(axis, index, comm_err);
    }
    return st;
}

/**
 * @brief  处理单次通信超时: 累加失败计数, 连续 5 次切入 OFFLINE 500ms 轻探针退避态
 */
static eRob_Status_t prv_handle_poll_timeout(eRob_Axis_t *axis, eRob_Status_t st)
{
    if (st == EROB_ERR_TIMEOUT)
    {
        if (axis->comm_fail_cnt < 255U)
        {
            axis->comm_fail_cnt++;
        }

        if (axis->comm_fail_cnt >= EROB_OFFLINE_FAIL_THRESHOLD)
        {
            axis->last_probe_tick_ms = osKernelGetTickCount();
            prv_set_state(axis, EROB_STATE_OFFLINE, "5 consecutive timeouts");
            return EROB_ERR_OFFLINE;
        }
    }

    return st;
}

static eRob_Status_t prv_validate_config(const eRob_AxisConfig_t *cfg)
{
    if (cfg == NULL)
    {
        return EROB_ERR_PARAM;
    }
    if ((cfg->node_id < EROB_NODE_ID_MIN) || (cfg->node_id > EROB_NODE_ID_MAX))
    {
        return EROB_ERR_PARAM;
    }
    if (cfg->soft_limit_min_counts >= cfg->soft_limit_max_counts)
    {
        return EROB_ERR_PARAM;
    }
    return EROB_OK;
}

/**
 * @brief  执行硬件只读快照 + 安全下使能 + 位置模式与默认轮廓配置
 */
static eRob_Status_t prv_axis_configure_hw(eRob_Axis_t *axis)
{
    int32_t       val = 0;
    eRob_Status_t st;

    /* 1. 只读快照: 固件版本 / 硬件版本 / 位置 / 故障码 / 母线电压 / 目标状态 */
    st = eRob_ReadSubReg(axis->cfg.node_id, EROB_REG_VERSION, EROB_SUB_HW_VERSION, &val);
    if (st == EROB_OK)
    {
        axis->hw_version = (uint32_t)val;
    }
    else if (st == EROB_ERR_TIMEOUT || st == EROB_ERR_BUS_QUIET || st == EROB_ERR_HAL)
    {
        return st;
    }

    st = eRob_ReadSubReg(axis->cfg.node_id, EROB_REG_VERSION, EROB_SUB_FW_VERSION, &val);
    if (st != EROB_OK)
    {
        return st;
    }
    axis->fw_version = (uint32_t)val;

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ACTUAL_POS, &axis->actual_pos_counts);
    if (st != EROB_OK)
    {
        return st;
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ERROR_CODE, &val);
    if (st != EROB_OK)
    {
        return st;
    }
    axis->error_code = (uint32_t)val;

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_DC_BUS_VOLTAGE, &axis->dc_bus_mv);
    if (st != EROB_OK)
    {
        return st;
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_TARGET_STATE, &axis->target_state);
    if (st != EROB_OK)
    {
        return st;
    }

    /* 补充读取温度/电流/速度用于启动快照 (仅忽略读异常 0x80, 超时/总线错立即返回) */
    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_POWER_TEMP, &val);
    if (st == EROB_OK)
    {
        axis->power_temp_c = val;
    }
    else if (st != EROB_ERR_READ_ABNORMAL)
    {
        return st;
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ACTUAL_CURRENT, &val);
    if (st == EROB_OK)
    {
        axis->actual_current_ma = val;
    }
    else if (st != EROB_ERR_READ_ABNORMAL)
    {
        return st;
    }

    st = eRob_ReadSubReg(axis->cfg.node_id, EROB_REG_ACTUAL_SPEED, EROB_SUB_ACTUAL_SPEED_LOAD, &val);
    if (st == EROB_OK)
    {
        axis->actual_speed_cps = val;
    }
    else if (st != EROB_ERR_READ_ABNORMAL)
    {
        return st;
    }

    /* 2. 若驱动器当前仍使能, 先发 Stop + Disable 确保安全起点 */
    if (axis->target_state != EROB_TGT_POWER_OFF)
    {
        eRob_Status_t st_stop;
        ULOG_WARNING("[eRob%u] motor enabled at init (0x010C=%ld), forcing safe stop & disable",
                     (unsigned int)axis->cfg.node_id, (long)axis->target_state);
        st_stop = prv_axis_write_cmd(axis, EROB_CMD_STOP_MOTION, 0U, 0, 0U);
        if ((st_stop != EROB_OK) && (st_stop != EROB_ERR_PROTO_NAK))
        {
            return st_stop;
        }
        st = prv_axis_write_cmd(axis, EROB_CMD_ENABLE_MOTOR, 1U, 0, 0U);
        if (st != EROB_OK)
        {
            return st;
        }
        axis->disable_tick_ms = osKernelGetTickCount();
        axis->has_disabled    = 1U;
        axis->target_state    = EROB_TGT_POWER_OFF;
    }

    /* 3. 配置位置控制模式 (0x004E = 3) 与目标位置运动模式 (0x008D = 1) */
    st = prv_axis_write_reg(axis, EROB_REG_OP_MODE, EROB_OPMODE_POSITION);
    if (st != EROB_OK)
    {
        return st;
    }

    st = prv_axis_write_reg(axis, EROB_REG_MOTION_MODE, EROB_MOTION_TARGET_POS);
    if (st != EROB_OK)
    {
        return st;
    }

    /* 4. 配置默认轮廓速度与加减速度 (15 RPM, 0.5s) */
    st = eRob_AxisSetProfile(axis,
                             axis->cfg.default_rpm,
                             axis->cfg.default_acc_time_s,
                             axis->cfg.default_dec_time_s);
    if (st != EROB_OK)
    {
        return st;
    }

    /* 5. 清相对位移寄存器 0x0087 = 0, 同步目标位置为当前实际位置 */
    st = prv_axis_write_reg(axis, EROB_REG_TARGET_REL_POS, 0);
    if (st != EROB_OK)
    {
        return st;
    }

    axis->target_pos_counts = axis->actual_pos_counts;
    axis->comm_fail_cnt     = 0U;
    axis->hw_configured     = 1U;

    if (axis->error_code != 0U)
    {
        axis->last_logged_fault = axis->error_code;
        prv_set_state(axis, EROB_STATE_FAULT, "device fault present at init");
    }
    else
    {
        prv_set_state(axis, EROB_STATE_DISABLED, "init complete, motor kept OFF");
    }

    eRob_AxisLogDiag(axis);
    return EROB_OK;
}

void eRob_AxisConfigDefault(eRob_AxisConfig_t *cfg, uint8_t node_id)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->node_id               = node_id;
    cfg->zero_pos_counts       = EROB_ZERO_POS_COUNTS;
    cfg->soft_limit_min_counts = EROB_SOFT_LIMIT_MIN_COUNTS;
    cfg->soft_limit_max_counts = EROB_SOFT_LIMIT_MAX_COUNTS;
    cfg->default_rpm           = EROB_DEFAULT_SPEED_RPM;
    cfg->default_acc_time_s    = EROB_DEFAULT_ACC_TIME_S;
    cfg->default_dec_time_s    = EROB_DEFAULT_DEC_TIME_S;
}

eRob_Status_t eRob_AxisPrepareBootWait(eRob_Axis_t *axis, const eRob_AxisConfig_t *cfg)
{
    eRob_Status_t st;

    if (axis == NULL)
    {
        return EROB_ERR_PARAM;
    }

    st = prv_validate_config(cfg);
    if (st != EROB_OK)
    {
        return st;
    }

    (void)memset(axis, 0, sizeof(*axis));
    axis->cfg    = *cfg;
    axis->state  = EROB_STATE_BOOT_WAIT;
    axis->inited = 1U;

    return EROB_OK;
}

uint32_t eRob_AxisBootWaitRemainingMs(void)
{
    uint32_t now = osKernelGetTickCount();
    if (now >= EROB_POWERON_WAIT_MS)
    {
        return 0U;
    }
    return (EROB_POWERON_WAIT_MS - now);
}

eRob_Status_t eRob_AxisInit(eRob_Axis_t *axis, const eRob_AxisConfig_t *cfg)
{
    eRob_Status_t st;

    if (axis == NULL)
    {
        return EROB_ERR_PARAM;
    }

    if (cfg != NULL)
    {
        st = prv_validate_config(cfg);
        if (st != EROB_OK)
        {
            return st;
        }
        if (axis->inited == 0U)
        {
            (void)memset(axis, 0, sizeof(*axis));
            axis->state  = EROB_STATE_BOOT_WAIT;
            axis->inited = 1U;
        }
        axis->cfg = *cfg;
    }
    else if (axis->inited == 0U)
    {
        return EROB_ERR_PARAM;
    }

    /* 上电未满 8 秒严禁发送任何探测、配置或使能指令 */
    if (eRob_AxisBootWaitRemainingMs() > 0U)
    {
        axis->state = EROB_STATE_BOOT_WAIT;
        return EROB_ERR_COOLDOWN;
    }

    if (s_bus.inited == 0U)
    {
        st = eRob_BusInit();
        if (st != EROB_OK)
        {
            return st;
        }
    }

    st = prv_axis_configure_hw(axis);
    if (st == EROB_ERR_TIMEOUT)
    {
        axis->comm_fail_cnt      = EROB_OFFLINE_FAIL_THRESHOLD;
        axis->last_probe_tick_ms = osKernelGetTickCount();
        prv_set_state(axis, EROB_STATE_OFFLINE, "no response at init");
        return EROB_ERR_OFFLINE;
    }

    return st;
}

eRob_Status_t eRob_AxisPoll(eRob_Axis_t *axis)
{
    int32_t       val = 0;
    eRob_Status_t st;
    uint32_t      now;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    if (axis->state == EROB_STATE_BOOT_WAIT)
    {
        return EROB_OK;
    }

    /* 静默隔离窗维护: 窗内直接跳过发帧, 保持零阻塞 */
    eRob_BusServiceQuiet();
    if (s_bus.quiet_active != 0U)
    {
        return EROB_ERR_BUS_QUIET;
    }

    now = osKernelGetTickCount();

    if (axis->state == EROB_STATE_OFFLINE)
    {
        if (prv_time_elapsed(now, axis->last_probe_tick_ms) < EROB_OFFLINE_PROBE_MS)
        {
            return EROB_ERR_OFFLINE;
        }

        axis->last_probe_tick_ms = now;
        st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ACTUAL_POS, &val);
        if (st != EROB_OK)
        {
            return EROB_ERR_OFFLINE;
        }

        axis->actual_pos_counts = val;
        axis->comm_fail_cnt     = 0U;
        ULOG_INFO("[eRob%u] link recovered (pos=%ld), syncing safe DISABLED state",
                  (unsigned int)axis->cfg.node_id, (long)axis->actual_pos_counts);

        if (axis->hw_configured == 0U)
        {
            st = prv_axis_configure_hw(axis);
            if (st != EROB_OK)
            {
                return prv_handle_poll_timeout(axis, st);
            }
            return EROB_OK;
        }

        st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_TARGET_STATE, &axis->target_state);
        if (st != EROB_OK)
        {
            return prv_handle_poll_timeout(axis, st);
        }
        if (axis->target_state != EROB_TGT_POWER_OFF)
        {
            eRob_Status_t st_stop = prv_axis_write_cmd(axis, EROB_CMD_STOP_MOTION, 0U, 0, 0U);
            if ((st_stop != EROB_OK) && (st_stop != EROB_ERR_PROTO_NAK))
            {
                ULOG_WARNING("[eRob%u] Offline recovery stop failed (%s), staying OFFLINE",
                             (unsigned int)axis->cfg.node_id, eRob_StatusName(st_stop));
                return EROB_ERR_OFFLINE;
            }

            st = prv_axis_write_cmd(axis, EROB_CMD_ENABLE_MOTOR, 1U, 0, 0U);
            if (st != EROB_OK)
            {
                ULOG_WARNING("[eRob%u] Offline recovery disable failed (%s), staying OFFLINE",
                             (unsigned int)axis->cfg.node_id, eRob_StatusName(st));
                return EROB_ERR_OFFLINE;
            }

            axis->disable_tick_ms = osKernelGetTickCount();
            axis->has_disabled    = 1U;
            axis->target_state    = EROB_TGT_POWER_OFF;
        }

        if (eRob_ReadReg(axis->cfg.node_id, EROB_REG_ERROR_CODE, &val) == EROB_OK)
        {
            axis->error_code = (uint32_t)val;
        }

        if (axis->error_code != 0U)
        {
            prv_set_state(axis, EROB_STATE_FAULT, "recovered with fault");
        }
        else
        {
            prv_set_state(axis, EROB_STATE_DISABLED, "recovered offline -> DISABLED");
        }
        return EROB_OK;
    }

    /* 正常在线态: 核心 3 项串行读 (0x0002 / 0x010C / 0x001F), 任意超时立即短路不重试 */
    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ACTUAL_POS, &axis->actual_pos_counts);
    if (st != EROB_OK)
    {
        return prv_handle_poll_timeout(axis, st);
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_TARGET_STATE, &axis->target_state);
    if (st != EROB_OK)
    {
        return prv_handle_poll_timeout(axis, st);
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ERROR_CODE, &val);
    if (st != EROB_OK)
    {
        return prv_handle_poll_timeout(axis, st);
    }
    axis->error_code = (uint32_t)val;

    /* 核心 3 项全部正常应答, 清除连续超时计数 */
    axis->comm_fail_cnt = 0U;

    /* 运动中补充轮询 0x0020 (Operation State) 用于精确判定停止/到位 */
    if (axis->state == EROB_STATE_MOVING)
    {
        st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_OP_STATE, &axis->op_state);
        if (st != EROB_OK)
        {
            return prv_handle_poll_timeout(axis, st);
        }
    }

    /* 每 5 轮分时读 1 项低频诊断寄存器 (速度 / 电流 / 母线电压 / 温度) */
    axis->poll_cycle_cnt++;
    if ((axis->poll_cycle_cnt % EROB_LOW_FREQ_POLL_DIV) == 0U)
    {
        switch (axis->low_freq_slot)
        {
            case 0U:
                st = eRob_ReadSubReg(axis->cfg.node_id, EROB_REG_ACTUAL_SPEED, EROB_SUB_ACTUAL_SPEED_LOAD, &axis->actual_speed_cps);
                break;
            case 1U:
                st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ACTUAL_CURRENT, &axis->actual_current_ma);
                break;
            case 2U:
                st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_DC_BUS_VOLTAGE, &axis->dc_bus_mv);
                break;
            default:
                st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_POWER_TEMP, &axis->power_temp_c);
                break;
        }
        axis->low_freq_slot = (uint8_t)((axis->low_freq_slot + 1U) & 0x03U);
        if (st == EROB_ERR_TIMEOUT)
        {
            return prv_handle_poll_timeout(axis, st);
        }
    }

    /* 状态机跃迁判定 */
    if (axis->error_code != 0U)
    {
        if (axis->last_logged_fault != axis->error_code)
        {
            axis->last_logged_fault = axis->error_code;
            ULOG_ERROR("[eRob%u] DEVICE FAULT detected! 0x001F=0x%08lX",
                       (unsigned int)axis->cfg.node_id, (unsigned long)axis->error_code);
        }
        prv_set_state(axis, EROB_STATE_FAULT, "0x001F != 0");
        return EROB_OK;
    }

    axis->last_logged_fault = 0U;

    switch (axis->state)
    {
        case EROB_STATE_FAULT:
            if (axis->target_state == EROB_TGT_POWER_OFF)
            {
                prv_set_state(axis, EROB_STATE_DISABLED, "fault cleared & power OFF confirmed");
            }
            else
            {
                ULOG_WARNING("[eRob%u] fault cleared while 0x010C=%ld, forcing safe disable",
                             (unsigned int)axis->cfg.node_id, (long)axis->target_state);
                st = eRob_AxisDisable(axis);
                if (st != EROB_OK)
                {
                    ULOG_WARNING("[eRob%u] post-fault disable failed (%s), staying FAULT",
                                 (unsigned int)axis->cfg.node_id, eRob_StatusName(st));
                    return prv_handle_poll_timeout(axis, st);
                }
            }
            break;

        case EROB_STATE_ENABLING_WAIT:
        {
            uint32_t elapsed = prv_time_elapsed(osKernelGetTickCount(), axis->enable_tick_ms);
            if ((axis->target_state == EROB_TGT_POWER_OFF) && (elapsed >= EROB_ENABLE_DROP_GRACE_MS))
            {
                prv_set_state(axis, EROB_STATE_DISABLED, "drive dropped enable during brake wait");
            }
            else if ((elapsed >= EROB_BRAKE_RELEASE_WAIT_MS) &&
                     ((axis->target_state == EROB_TGT_POWER_ON) || (axis->target_state == EROB_TGT_ACHIEVE_TARGET)))
            {
                prv_set_state(axis, EROB_STATE_ENABLED_IDLE, "500ms brake release done");
            }
            break;
        }

        case EROB_STATE_MOVING:
            if (axis->target_state == EROB_TGT_POWER_OFF)
            {
                prv_set_state(axis, EROB_STATE_DISABLED, "power OFF during motion");
            }
            else if ((axis->target_state == EROB_TGT_ACHIEVE_TARGET) ||
                     ((axis->target_state == EROB_TGT_POWER_ON) && (axis->op_state == EROB_OPSTATE_STOP)))
            {
                prv_set_state(axis, EROB_STATE_ENABLED_IDLE, "target achieved / stopped");
            }
            break;

        case EROB_STATE_ENABLED_IDLE:
            if (axis->target_state == EROB_TGT_POWER_OFF)
            {
                prv_set_state(axis, EROB_STATE_DISABLED, "drive reported Power OFF");
            }
            else if ((axis->target_state == EROB_TGT_IN_MOTION) || (axis->target_state == EROB_TGT_WAIT_SETTLING))
            {
                prv_set_state(axis, EROB_STATE_MOVING, "drive reported motion");
            }
            break;

        case EROB_STATE_DISABLED:
            if ((axis->target_state == EROB_TGT_IN_MOTION) || (axis->target_state == EROB_TGT_WAIT_SETTLING))
            {
                prv_set_state(axis, EROB_STATE_MOVING, "external motion detected");
            }
            break;

        default:
            break;
    }

    return EROB_OK;
}

eRob_Status_t eRob_AxisEnable(eRob_Axis_t *axis)
{
    int32_t       val = 0;
    eRob_Status_t st;
    uint32_t      now;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    if ((axis->state == EROB_STATE_BOOT_WAIT) || (eRob_AxisBootWaitRemainingMs() > 0U))
    {
        ULOG_WARNING("[eRob%u] Enable blocked: boot wait %lu ms remaining",
                     (unsigned int)axis->cfg.node_id, (unsigned long)eRob_AxisBootWaitRemainingMs());
        return EROB_ERR_COOLDOWN;
    }

    if (axis->state == EROB_STATE_OFFLINE)
    {
        ULOG_WARNING("[eRob%u] Enable blocked: axis OFFLINE", (unsigned int)axis->cfg.node_id);
        return EROB_ERR_OFFLINE;
    }

    if ((axis->state == EROB_STATE_ENABLING_WAIT) ||
        (axis->state == EROB_STATE_ENABLED_IDLE) ||
        (axis->state == EROB_STATE_MOVING))
    {
        return EROB_OK;
    }

    /* 下使能后 300ms 冷却期保护 */
    now = osKernelGetTickCount();
    if (axis->has_disabled != 0U)
    {
        uint32_t since_dis = prv_time_elapsed(now, axis->disable_tick_ms);
        if (since_dis < EROB_DISABLE_COOLDOWN_MS)
        {
            ULOG_WARNING("[eRob%u] Enable blocked: disable cooldown (%lu/%u ms)",
                         (unsigned int)axis->cfg.node_id,
                         (unsigned long)since_dis,
                         (unsigned int)EROB_DISABLE_COOLDOWN_MS);
            return EROB_ERR_COOLDOWN;
        }
    }

    /* 上使能前实时检查 0x001F 设备故障码与 0x0024 母线电压 */
    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ERROR_CODE, &val);
    if (st != EROB_OK)
    {
        return st;
    }
    axis->error_code = (uint32_t)val;
    if (axis->error_code != 0U)
    {
        prv_set_state(axis, EROB_STATE_FAULT, "enable pre-check fault");
        ULOG_ERROR("[eRob%u] Enable rejected: device fault 0x001F=0x%08lX",
                   (unsigned int)axis->cfg.node_id, (unsigned long)axis->error_code);
        return EROB_ERR_DEVICE_FAULT;
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_DC_BUS_VOLTAGE, &axis->dc_bus_mv);
    if (st != EROB_OK)
    {
        return st;
    }
    if ((axis->dc_bus_mv < EROB_VBUS_MIN_MV) || (axis->dc_bus_mv > EROB_VBUS_MAX_MV))
    {
        ULOG_ERROR("[eRob%u] Enable rejected: Vbus=%ld mV out of [%d, %d] mV",
                   (unsigned int)axis->cfg.node_id,
                   (long)axis->dc_bus_mv,
                   EROB_VBUS_MIN_MV,
                   EROB_VBUS_MAX_MV);
        return EROB_ERR_DEVICE_FAULT;
    }

    /* 发送 0x0100 = 1 上使能并自动松抱闸 */
    st = prv_axis_write_cmd(axis, EROB_CMD_ENABLE_MOTOR, 1U, 1, 0U);
    if (st != EROB_OK)
    {
        if ((st == EROB_ERR_PROTO_NAK) &&
            ((axis->last_comm_err == EROB_COMM_ERR_COMMUTATION_PENDING) ||
             (axis->last_comm_err == EROB_COMM_ERR_RELAY_OPEN)))
        {
            ULOG_WARNING("[eRob%u] Drive self-init not finished (0x%04lX), wait >=8s after drive power-on and retry",
                         (unsigned int)axis->cfg.node_id, (unsigned long)axis->last_comm_err);
        }
        return st;
    }

    axis->enable_tick_ms = osKernelGetTickCount();
    prv_set_state(axis, EROB_STATE_ENABLING_WAIT, "0x0100=1 sent, waiting 500ms brake");
    return EROB_OK;
}

eRob_Status_t eRob_AxisDisable(eRob_Axis_t *axis)
{
    eRob_Status_t st_stop;
    eRob_Status_t st_dis;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    if (axis->state == EROB_STATE_BOOT_WAIT)
    {
        return EROB_ERR_COOLDOWN;
    }

    /* 先发 0x0084 停机, 通信失败立即透传错误码; 仅 OK 或 NAK 时继续下使能抱闸 */
    st_stop = prv_axis_write_cmd(axis, EROB_CMD_STOP_MOTION, 0U, 0, 0U);
    if ((st_stop != EROB_OK) && (st_stop != EROB_ERR_PROTO_NAK))
    {
        return st_stop;
    }

    st_dis = prv_axis_write_cmd(axis, EROB_CMD_ENABLE_MOTOR, 1U, 0, 0U);
    if (st_dis != EROB_OK)
    {
        return st_dis;
    }

    axis->disable_tick_ms = osKernelGetTickCount();
    axis->has_disabled    = 1U;
    axis->target_state    = EROB_TGT_POWER_OFF;

    if (axis->error_code != 0U)
    {
        prv_set_state(axis, EROB_STATE_FAULT, "disabled with fault");
    }
    else
    {
        prv_set_state(axis, EROB_STATE_DISABLED, "0x0084 + 0x0100=0 sent, 300ms cooldown");
    }

    return EROB_OK;
}

eRob_Status_t eRob_AxisStop(eRob_Axis_t *axis)
{
    eRob_Status_t st;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    if (axis->state == EROB_STATE_BOOT_WAIT)
    {
        return EROB_ERR_COOLDOWN;
    }

    st = prv_axis_write_cmd(axis, EROB_CMD_STOP_MOTION, 0U, 0, 0U);
    if (st == EROB_OK)
    {
        ULOG_INFO("[eRob%u] Stop command (0x0084) accepted", (unsigned int)axis->cfg.node_id);
    }
    return st;
}

eRob_Status_t eRob_AxisEmergencyStop(eRob_Axis_t *axis)
{
    eRob_Status_t st_stop;
    eRob_Status_t st_dis;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    if (axis->state == EROB_STATE_BOOT_WAIT)
    {
        ULOG_WARNING("[eRob%u] E-STOP during BOOT_WAIT (motor never enabled)", (unsigned int)axis->cfg.node_id);
        return EROB_OK;
    }

    ULOG_WARNING("[eRob%u] EMERGENCY STOP! Bypassing quiet window -> 0x0084 + 0x0100=0",
                 (unsigned int)axis->cfg.node_id);

    /* 急停通道: 取消挂起帧并绕过静默窗直发 0x0084 + 0x0100=0 */
    st_stop = prv_axis_write_cmd(axis, EROB_CMD_STOP_MOTION, 0U, 0, 1U);
    st_dis  = prv_axis_write_cmd(axis, EROB_CMD_ENABLE_MOTOR, 1U, 0, 1U);

    axis->disable_tick_ms = osKernelGetTickCount();
    axis->has_disabled    = 1U;

    /* 仅当停机应答已完整收毕(无迟到 0x3E 错配风险)且失能确认 OK 时，才直接切 DISABLED */
    if (((st_stop == EROB_OK) || (st_stop == EROB_ERR_PROTO_NAK)) && (st_dis == EROB_OK))
    {
        axis->target_state = EROB_TGT_POWER_OFF;
        prv_set_state(axis,
                      (axis->error_code != 0U) ? EROB_STATE_FAULT : EROB_STATE_DISABLED,
                      "emergency stop confirmed");
        return EROB_OK;
    }

    /* 若停机超时或失能未确认，强制维持静默隔离，交由下轮轮询回读 0x010C 核对真实状态 */
    prv_abort_tx_mask(0U);
    s_bus.quiet_active   = 1U;
    s_bus.quiet_until_ms = osKernelGetTickCount() + EROB_BUS_QUIET_MS;
    ULOG_WARNING("[eRob%u] E-STOP unconfirmed (stop=%s, dis=%s); deferring state sync to poll",
                 (unsigned int)axis->cfg.node_id,
                 eRob_StatusName(st_stop),
                 eRob_StatusName(st_dis));

    return (st_stop != EROB_OK) ? st_stop : st_dis;
}

eRob_Status_t eRob_AxisSetProfile(eRob_Axis_t *axis, float rpm, float acc_time_s, float dec_time_s)
{
    double        vel_d;
    double        acc_d;
    double        dec_d;
    uint32_t      vel_cps;
    uint32_t      acc_cps2;
    uint32_t      dec_cps2;
    uint32_t      max_acc_dec;
    eRob_Status_t st;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    if (axis->state == EROB_STATE_MOVING)
    {
        ULOG_WARNING("[eRob%u] SetProfile rejected: axis MOVING (avoid 0x0015)", (unsigned int)axis->cfg.node_id);
        return EROB_ERR_BUSY;
    }

    if (rpm <= 0.0f)
    {
        return EROB_ERR_PARAM;
    }

    /* 速度硬钳位: <= 30 RPM (262144 count/s) */
    if (rpm > EROB_MAX_SPEED_RPM)
    {
        rpm = EROB_MAX_SPEED_RPM;
    }
    vel_d   = ((double)rpm * (double)EROB_ENCODER_CPR) / 60.0;
    vel_cps = (uint32_t)(vel_d + 0.5);
    if (vel_cps < 1U)
    {
        vel_cps = 1U;
    }
    if (vel_cps > EROB_MAX_SPEED_CPS)
    {
        vel_cps = EROB_MAX_SPEED_CPS;
    }

    /* 加减速时间下限 >= 0.3s, 加减速度硬钳位 <= min(3 * vel, vel / 0.3) */
    if (acc_time_s < EROB_MIN_ACC_DEC_TIME_S)
    {
        acc_time_s = EROB_MIN_ACC_DEC_TIME_S;
    }
    if (dec_time_s < EROB_MIN_ACC_DEC_TIME_S)
    {
        dec_time_s = EROB_MIN_ACC_DEC_TIME_S;
    }

    max_acc_dec = vel_cps * EROB_MAX_ACC_VEL_RATIO;
    if (max_acc_dec < 1U)
    {
        max_acc_dec = 1U;
    }

    acc_d    = (double)vel_cps / (double)acc_time_s;
    dec_d    = (double)vel_cps / (double)dec_time_s;
    acc_cps2 = (uint32_t)(acc_d + 0.5);
    dec_cps2 = (uint32_t)(dec_d + 0.5);

    if (acc_cps2 < 1U)
    {
        acc_cps2 = 1U;
    }
    if (acc_cps2 > max_acc_dec)
    {
        acc_cps2 = max_acc_dec;
    }

    if (dec_cps2 < 1U)
    {
        dec_cps2 = 1U;
    }
    if (dec_cps2 > max_acc_dec)
    {
        dec_cps2 = max_acc_dec;
    }

    st = prv_axis_write_reg(axis, EROB_REG_PROFILE_SPEED, (int32_t)vel_cps);
    if (st != EROB_OK)
    {
        return st;
    }

    st = prv_axis_write_reg(axis, EROB_REG_PROFILE_ACC, (int32_t)acc_cps2);
    if (st != EROB_OK)
    {
        return st;
    }

    st = prv_axis_write_reg(axis, EROB_REG_PROFILE_DEC, (int32_t)dec_cps2);
    if (st != EROB_OK)
    {
        return st;
    }

    axis->profile_speed_cps = vel_cps;
    axis->profile_acc_cps2  = acc_cps2;
    axis->profile_dec_cps2  = dec_cps2;

    ULOG_INFO("[eRob%u] Profile set: vel=%lu count/s, acc=%lu, dec=%lu count/s2",
              (unsigned int)axis->cfg.node_id,
              (unsigned long)vel_cps,
              (unsigned long)acc_cps2,
              (unsigned long)dec_cps2);
    return EROB_OK;
}

static eRob_Status_t prv_move_abs_counts(eRob_Axis_t *axis, int32_t target_counts)
{
    int32_t       val = 0;
    eRob_Status_t st;
    uint32_t      since_en;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    /* 1. 状态机门禁: 仅允许在 ENABLED_IDLE 静止就绪态下发目标 */
    if ((axis->state == EROB_STATE_BOOT_WAIT) || (axis->state == EROB_STATE_ENABLING_WAIT))
    {
        return EROB_ERR_COOLDOWN;
    }
    if (axis->state == EROB_STATE_MOVING)
    {
        return EROB_ERR_BUSY;
    }
    if (axis->state == EROB_STATE_FAULT)
    {
        return EROB_ERR_DEVICE_FAULT;
    }
    if (axis->state == EROB_STATE_OFFLINE)
    {
        return EROB_ERR_OFFLINE;
    }
    if (axis->state != EROB_STATE_ENABLED_IDLE)
    {
        return EROB_ERR_NOT_INIT;
    }

    /* 二次核对 500ms 抱闸释放期 */
    since_en = prv_time_elapsed(osKernelGetTickCount(), axis->enable_tick_ms);
    if (since_en < EROB_BRAKE_RELEASE_WAIT_MS)
    {
        return EROB_ERR_COOLDOWN;
    }

    /* 2. 强制单圈软限位校验: [7282, 517006] (-175° ~ +175°) */
    if ((target_counts < axis->cfg.soft_limit_min_counts) ||
        (target_counts > axis->cfg.soft_limit_max_counts))
    {
        ULOG_WARNING("[eRob%u] Move blocked: target=%ld out of soft limit [%ld, %ld]",
                     (unsigned int)axis->cfg.node_id,
                     (long)target_counts,
                     (long)axis->cfg.soft_limit_min_counts,
                     (long)axis->cfg.soft_limit_max_counts);
        return EROB_ERR_SOFT_LIMIT;
    }

    /* 3. 发令前实时读取 0x001F / 0x010C / 0x0020 确认无故障且彻底静止 (严格防 0x0015) */
    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ERROR_CODE, &val);
    if (st != EROB_OK)
    {
        return st;
    }
    axis->error_code = (uint32_t)val;
    if (axis->error_code != 0U)
    {
        prv_set_state(axis, EROB_STATE_FAULT, "fault detected before move");
        return EROB_ERR_DEVICE_FAULT;
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_TARGET_STATE, &axis->target_state);
    if (st != EROB_OK)
    {
        return st;
    }
    if (axis->target_state == EROB_TGT_POWER_OFF)
    {
        prv_set_state(axis, EROB_STATE_DISABLED, "drive OFF before move");
        return EROB_ERR_NOT_INIT;
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_OP_STATE, &axis->op_state);
    if (st != EROB_OK)
    {
        return st;
    }

    if (((axis->target_state != EROB_TGT_POWER_ON) && (axis->target_state != EROB_TGT_ACHIEVE_TARGET)) ||
        (axis->op_state != EROB_OPSTATE_STOP))
    {
        prv_set_state(axis, EROB_STATE_MOVING, "drive not stationary before move");
        return EROB_ERR_BUSY;
    }

    /* 4. 严格按《eRunner》7.4.1 顺序下发: 0x0087=0 -> 0x0086=target -> 0x0083 */
    st = prv_axis_write_reg(axis, EROB_REG_TARGET_REL_POS, 0);
    if (st != EROB_OK)
    {
        return st;
    }

    st = prv_axis_write_reg(axis, EROB_REG_TARGET_ABS_POS, target_counts);
    if (st != EROB_OK)
    {
        return st;
    }

    st = prv_axis_write_cmd(axis, EROB_CMD_START_MOTION, 0U, 0, 0U);
    if (st != EROB_OK)
    {
        return st;
    }

    axis->target_pos_counts = target_counts;
    prv_set_state(axis, EROB_STATE_MOVING, "0x0083 start motion sent");
    return EROB_OK;
}

eRob_Status_t eRob_AxisMoveAbsDeg(eRob_Axis_t *axis, float deg_from_zero)
{
    int32_t target_counts;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    target_counts = eRob_DegToCounts(deg_from_zero, axis->cfg.zero_pos_counts);
    return prv_move_abs_counts(axis, target_counts);
}

eRob_Status_t eRob_AxisMoveRelDeg(eRob_Axis_t *axis, float delta_deg)
{
    double  delta_d;
    int32_t delta_counts;
    int32_t target_counts;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    delta_d      = ((double)delta_deg * (double)EROB_ENCODER_CPR) / 360.0;
    delta_counts = (delta_d >= 0.0) ? (int32_t)(delta_d + 0.5) : (int32_t)(delta_d - 0.5);
    target_counts = axis->actual_pos_counts + delta_counts;

    return prv_move_abs_counts(axis, target_counts);
}

eRob_Status_t eRob_AxisRefreshDiag(eRob_Axis_t *axis)
{
    int32_t       val = 0;
    eRob_Status_t st;

    if ((axis == NULL) || (axis->inited == 0U))
    {
        return EROB_ERR_NOT_INIT;
    }

    if (axis->state == EROB_STATE_BOOT_WAIT)
    {
        return EROB_ERR_COOLDOWN;
    }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ACTUAL_POS, &axis->actual_pos_counts);
    if (st != EROB_OK) { return st; }

    st = eRob_ReadSubReg(axis->cfg.node_id, EROB_REG_ACTUAL_SPEED, EROB_SUB_ACTUAL_SPEED_LOAD, &axis->actual_speed_cps);
    if (st != EROB_OK) { return st; }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ACTUAL_CURRENT, &axis->actual_current_ma);
    if (st != EROB_OK) { return st; }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_DC_BUS_VOLTAGE, &axis->dc_bus_mv);
    if (st != EROB_OK) { return st; }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_POWER_TEMP, &axis->power_temp_c);
    if (st != EROB_OK) { return st; }

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_ERROR_CODE, &val);
    if (st != EROB_OK) { return st; }
    axis->error_code = (uint32_t)val;

    st = eRob_ReadReg(axis->cfg.node_id, EROB_REG_TARGET_STATE, &axis->target_state);
    if (st != EROB_OK) { return st; }

    (void)eRob_ReadReg(axis->cfg.node_id, EROB_REG_OP_STATE, &axis->op_state);
    (void)eRob_ReadReg(axis->cfg.node_id, EROB_REG_LOAD_ANGLE, &axis->load_angle_raw);

    return EROB_OK;
}

void eRob_AxisLogDiag(const eRob_Axis_t *axis)
{
    eRob_BusStats_t             bstat;
    FDCAN_ProtocolStatusTypeDef psr;
    FDCAN_ErrorCountersTypeDef  ecr;
    char                        sign_ch;
    long                        deg_int;
    unsigned long               deg_frac;

    if (axis == NULL)
    {
        return;
    }

    eRob_BusGetStats(&bstat);
    (void)HAL_FDCAN_GetProtocolStatus(&hfdcan1, &psr);
    (void)HAL_FDCAN_GetErrorCounters(&hfdcan1, &ecr);

    prv_deg_to_int_frac(eRob_CountsToDeg(axis->actual_pos_counts, axis->cfg.zero_pos_counts),
                        &sign_ch, &deg_int, &deg_frac);

    ULOG_INFO("[eRob%u DIAG] st=%s FW=%lu HW=%lu Vbus=%ldmV Temp=%ldC Cur=%ldmA",
              (unsigned int)axis->cfg.node_id,
              eRob_StateName(axis->state),
              (unsigned long)axis->fw_version,
              (unsigned long)axis->hw_version,
              (long)axis->dc_bus_mv,
              (long)axis->power_temp_c,
              (long)axis->actual_current_ma);

    ULOG_INFO("[eRob%u DIAG] pos=%ld(%c%ld.%02lddeg) vel=%ld tgt_st=%ld op_st=%ld err=0x%08lX comm_err=0x%04lX",
              (unsigned int)axis->cfg.node_id,
              (long)axis->actual_pos_counts,
              sign_ch, deg_int, deg_frac,
              (long)axis->actual_speed_cps,
              (long)axis->target_state,
              (long)axis->op_state,
              (unsigned long)axis->error_code,
              (unsigned long)axis->last_comm_err);

    ULOG_INFO("[eRob%u BUS ] TEC=%lu REC=%lu LEC=%s BO=%lu | ok=%lu to=%lu late=%lu drop=%lu rtt(us)=%lu/%lu/%lu",
              (unsigned int)axis->cfg.node_id,
              (unsigned long)ecr.TxErrorCnt,
              (unsigned long)ecr.RxErrorCnt,
              prv_lec_to_str(psr.LastErrorCode),
              (unsigned long)psr.BusOff,
              (unsigned long)bstat.xact_ok_cnt,
              (unsigned long)bstat.timeout_cnt,
              (unsigned long)bstat.late_rx_cnt,
              (unsigned long)bstat.rx_drop_cnt,
              (unsigned long)bstat.rtt_min_us,
              (unsigned long)bstat.rtt_avg_us,
              (unsigned long)bstat.rtt_max_us);
}

void eRob_AxisLogSummary(const eRob_Axis_t *axis)
{
    eRob_BusStats_t bstat;
    char            sign_ch;
    long            deg_int;
    unsigned long   deg_frac;

    if (axis == NULL)
    {
        return;
    }

    eRob_BusGetStats(&bstat);
    prv_deg_to_int_frac(eRob_CountsToDeg(axis->actual_pos_counts, axis->cfg.zero_pos_counts),
                        &sign_ch, &deg_int, &deg_frac);

    ULOG_INFO("[eRob%u] st=%s tgt=%ld pos=%ld(%c%ld.%02lddeg) vel=%ld cur=%ldmA err=0x%04lX rtt(max)=%luus",
              (unsigned int)axis->cfg.node_id,
              eRob_StateName(axis->state),
              (long)axis->target_state,
              (long)axis->actual_pos_counts,
              sign_ch, deg_int, deg_frac,
              (long)axis->actual_speed_cps,
              (long)axis->actual_current_ma,
              (unsigned long)axis->error_code,
              (unsigned long)bstat.rtt_max_us);
}

/* ============================= 单位换算与译码辅助 ============================= */

float eRob_CountsToDeg(int32_t counts, int32_t zero_pos_counts)
{
    double delta = (double)(counts - zero_pos_counts);
    return (float)((delta * 360.0) / (double)EROB_ENCODER_CPR);
}

int32_t eRob_DegToCounts(float deg_from_zero, int32_t zero_pos_counts)
{
    double  delta = ((double)deg_from_zero * (double)EROB_ENCODER_CPR) / 360.0;
    int32_t offset = (delta >= 0.0) ? (int32_t)(delta + 0.5) : (int32_t)(delta - 0.5);
    return (zero_pos_counts + offset);
}

const char *eRob_StateName(eRob_State_t state)
{
    switch (state)
    {
        case EROB_STATE_BOOT_WAIT:     return "BOOT_WAIT";
        case EROB_STATE_OFFLINE:       return "OFFLINE";
        case EROB_STATE_DISABLED:      return "DISABLED";
        case EROB_STATE_ENABLING_WAIT: return "EN_WAIT";
        case EROB_STATE_ENABLED_IDLE:  return "EN_IDLE";
        case EROB_STATE_MOVING:        return "MOVING";
        case EROB_STATE_FAULT:         return "FAULT";
        default:                       return "UNKNOWN";
    }
}

const char *eRob_StatusName(eRob_Status_t status)
{
    switch (status)
    {
        case EROB_OK:                 return "OK";
        case EROB_ERR_PARAM:          return "ERR_PARAM";
        case EROB_ERR_NOT_INIT:       return "ERR_NOT_INIT";
        case EROB_ERR_HAL:            return "ERR_HAL";
        case EROB_ERR_TIMEOUT:        return "ERR_TIMEOUT";
        case EROB_ERR_BUS_QUIET:      return "ERR_BUS_QUIET";
        case EROB_ERR_READ_ABNORMAL:  return "ERR_READ_ABNORMAL";
        case EROB_ERR_PROTO_NAK:      return "ERR_PROTO_NAK";
        case EROB_ERR_OFFLINE:        return "ERR_OFFLINE";
        case EROB_ERR_DEVICE_FAULT:   return "ERR_DEVICE_FAULT";
        case EROB_ERR_COOLDOWN:       return "ERR_COOLDOWN";
        case EROB_ERR_BUSY:           return "ERR_BUSY";
        case EROB_ERR_SOFT_LIMIT:     return "ERR_SOFT_LIMIT";
        default:                      return "ERR_UNK";
    }
}

const char *eRob_CommErrName(uint32_t comm_err)
{
    switch (comm_err)
    {
        case EROB_COMM_ERR_NONE:                return "NONE";
        case EROB_COMM_ERR_IN_MOTION:           return "IN_MOTION (stop first via 0x0084)";
        case EROB_COMM_ERR_MOTOR_ENABLED:       return "MOTOR_ENABLED (disable first via 0x0100=0)";
        case EROB_COMM_ERR_COMMUTATION_PENDING: return "COMMUTATION_PENDING (wait >=8s after power-on)";
        case EROB_COMM_ERR_MOTOR_OFF:           return "MOTOR_OFF (enable motor before start)";
        case EROB_COMM_ERR_INVALID_MODE:        return "INVALID_MODE (reconfig 0x004E=3, 0x008D=1)";
        case EROB_COMM_ERR_MISSING_ARG:         return "MISSING_ARG (frame length mismatch)";
        case EROB_COMM_ERR_UNEXPECTED_ARG:      return "UNEXPECTED_ARG (frame length mismatch)";
        case EROB_COMM_ERR_RELAY_OPEN:          return "RELAY_OPEN (wait >=8s after power-on)";
        case EROB_COMM_ERR_BRAKE_DISABLED:      return "BRAKE_DISABLED (check eTuner brake cfg)";
        default:                                return "OTHER_COMM_ERR";
    }
}
