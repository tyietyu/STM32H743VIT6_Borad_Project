/**
 * @file    w25q128.c
 * @brief   W25Q128 QSPI NOR Flash STM32H7 HAL 适配层与应用接口实现
 * @note    内部划分为两部分:
 *          1. HAL 回调适配层 (static): 实现 driver_w25qxx 所需的全部 6 个底层回调
 *          2. 对外应用 API 层 (W25Q128_*): 提供线程安全、边界与对齐受控的读写擦除接口
 */

#include "w25q128.h"
#include "quadspi.h"
#include "cmsis_os.h"
#include <string.h>

#if (W25Q128_DEBUG_ENABLE == 1)
#include <stdarg.h>
#include "ulog.h"
#endif

/* ============================= 私有常量与静态状态 ============================= */

#define W25Q128_CMD_EXIT_QPI        0xFFU           /* 退出 QPI 模式指令 (4 线发送) */
#define W25Q128_DWT_LAR_UNLOCK_KEY  0xC5ACCE55U     /* Cortex-M7 DWT 写访问解锁密钥 */
#define W25Q128_SELFTEST_LEN        512U            /* 自检字节数 (跨越 2 个 256B 页) */

/* 含 4KB 扇区内部缓冲，严格静态分配于 AXI SRAM (.bss)，禁止放栈上 */
static w25qxx_handle_t  gs_handle;
static osMutexId_t      gs_mutex     = NULL;
static uint8_t          gs_inited    = 0U;
static uint8_t          gs_dwt_ready = 0U;

static const osMutexAttr_t gs_mutex_attr = {
    .name      = "W25Q128_Mutex",
    .attr_bits = osMutexPrioInherit,
    .cb_mem    = NULL,
    .cb_size   = 0U,
};

/* ============================================================================
 * 第一部分: HAL 回调适配层 (对接 driver_w25qxx)
 * ============================================================================ */

static void prv_dwt_init(void)
{
    uint32_t start;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR          = W25Q128_DWT_LAR_UNLOCK_KEY;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;

    start = DWT->CYCCNT;
    __NOP();
    __NOP();
    __NOP();
    __NOP();

    gs_dwt_ready = (DWT->CYCCNT != start) ? 1U : 0U;
}

static uint8_t prv_map_inst_line(uint8_t line, uint32_t *mode)
{
    switch (line)
    {
        case 0U: *mode = QSPI_INSTRUCTION_NONE;    return 0U;
        case 1U: *mode = QSPI_INSTRUCTION_1_LINE;  return 0U;
        case 2U: *mode = QSPI_INSTRUCTION_2_LINES; return 0U;
        case 4U: *mode = QSPI_INSTRUCTION_4_LINES; return 0U;
        default: return 1U;
    }
}

static uint8_t prv_map_addr_line(uint8_t line, uint32_t *mode)
{
    switch (line)
    {
        case 0U: *mode = QSPI_ADDRESS_NONE;    return 0U;
        case 1U: *mode = QSPI_ADDRESS_1_LINE;  return 0U;
        case 2U: *mode = QSPI_ADDRESS_2_LINES; return 0U;
        case 4U: *mode = QSPI_ADDRESS_4_LINES; return 0U;
        default: return 1U;
    }
}

static uint8_t prv_map_addr_size(uint8_t len, uint32_t *size)
{
    switch (len)
    {
        case 1U: *size = QSPI_ADDRESS_8_BITS;  return 0U;
        case 2U: *size = QSPI_ADDRESS_16_BITS; return 0U;
        case 3U: *size = QSPI_ADDRESS_24_BITS; return 0U;
        case 4U: *size = QSPI_ADDRESS_32_BITS; return 0U;
        default: return 1U;
    }
}

static uint8_t prv_map_alt_line(uint8_t line, uint32_t *mode)
{
    switch (line)
    {
        case 0U: *mode = QSPI_ALTERNATE_BYTES_NONE;    return 0U;
        case 1U: *mode = QSPI_ALTERNATE_BYTES_1_LINE;  return 0U;
        case 2U: *mode = QSPI_ALTERNATE_BYTES_2_LINES; return 0U;
        case 4U: *mode = QSPI_ALTERNATE_BYTES_4_LINES; return 0U;
        default: return 1U;
    }
}

static uint8_t prv_map_alt_size(uint8_t len, uint32_t *size)
{
    switch (len)
    {
        case 1U: *size = QSPI_ALTERNATE_BYTES_8_BITS;  return 0U;
        case 2U: *size = QSPI_ALTERNATE_BYTES_16_BITS; return 0U;
        case 3U: *size = QSPI_ALTERNATE_BYTES_24_BITS; return 0U;
        case 4U: *size = QSPI_ALTERNATE_BYTES_32_BITS; return 0U;
        default: return 1U;
    }
}

static uint8_t prv_map_data_line(uint8_t line, uint32_t *mode)
{
    switch (line)
    {
        case 0U: *mode = QSPI_DATA_NONE;    return 0U;
        case 1U: *mode = QSPI_DATA_1_LINE;  return 0U;
        case 2U: *mode = QSPI_DATA_2_LINES; return 0U;
        case 4U: *mode = QSPI_DATA_4_LINES; return 0U;
        default: return 1U;
    }
}

/**
 * @brief  QSPI 外设初始化回调
 * @note   1. 若 hqspi 处于 RESET 态则初始化外设；
 *         2. 解锁并启振 DWT 周期计数器供微秒延时使用；
 *         3. 发送 4 线 0xFF 退出可能因 MCU 软复位/SWD 重启残留的 QPI 模式。
 */
static uint8_t prv_qspi_init(void)
{
    QSPI_CommandTypeDef cmd;

    if (HAL_QSPI_GetState(&hqspi) == HAL_QSPI_STATE_RESET)
    {
        MX_QUADSPI_Init();
    }

    if (HAL_QSPI_GetState(&hqspi) != HAL_QSPI_STATE_READY)
    {
        return 1U;
    }

    prv_dwt_init();

    memset(&cmd, 0, sizeof(cmd));
    cmd.InstructionMode   = QSPI_INSTRUCTION_4_LINES;
    cmd.Instruction       = W25Q128_CMD_EXIT_QPI;
    cmd.AddressMode       = QSPI_ADDRESS_NONE;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_NONE;
    cmd.DummyCycles       = 0U;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    if (HAL_QSPI_Command(&hqspi, &cmd, W25Q128_QSPI_TIMEOUT_MS) != HAL_OK)
    {
        (void)HAL_QSPI_Abort(&hqspi);
        return 1U;
    }

    return 0U;
}

static uint8_t prv_qspi_deinit(void)
{
    return 0U;
}

/**
 * @brief  driver_w25qxx 统一 QSPI 命令/收发回调
 */
static uint8_t prv_qspi_write_read(uint8_t instruction, uint8_t instruction_line,
                                   uint32_t address, uint8_t address_line, uint8_t address_len,
                                   uint32_t alternate, uint8_t alternate_line, uint8_t alternate_len,
                                   uint8_t dummy, uint8_t *in_buf, uint32_t in_len,
                                   uint8_t *out_buf, uint32_t out_len, uint8_t data_line)
{
    QSPI_CommandTypeDef cmd;
    uint32_t            data_len;
    uint32_t            timeout;

    /* QSPI 为半双工外设，单次事务不可同时发送与接收数据 */
    if ((in_len > 0U) && (out_len > 0U))
    {
        return 1U;
    }
    if (((in_len > 0U) && (in_buf == NULL)) || ((out_len > 0U) && (out_buf == NULL)))
    {
        return 1U;
    }
    /* STM32H7 QUADSPI CCR.DCYC 为 5-bit (上限 31)；单线指令且未使用 Alternate Bytes 时，
     * 借用 32-bit 单线 Alternate Bytes 吸收 32 个时钟周期（适配 0x4B Read Unique ID 的 32/40 dummy） */
    if ((dummy >= 32U) && (instruction_line == 1U) && (alternate_line == 0U))
    {
        alternate      = 0x00000000U;
        alternate_line = 1U;
        alternate_len  = 4U;
        dummy          = (uint8_t)(dummy - 32U);
    }

    if (dummy > 31U)
    {
        return 1U;
    }

    memset(&cmd, 0, sizeof(cmd));
    cmd.Instruction       = instruction;
    cmd.Address           = address;
    cmd.AlternateBytes    = alternate;
    cmd.DummyCycles       = dummy;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    if (prv_map_inst_line(instruction_line, &cmd.InstructionMode) != 0U)
    {
        return 1U;
    }

    if (prv_map_addr_line(address_line, &cmd.AddressMode) != 0U)
    {
        return 1U;
    }
    if (address_line != 0U)
    {
        if (prv_map_addr_size(address_len, &cmd.AddressSize) != 0U)
        {
            return 1U;
        }
    }

    if (prv_map_alt_line(alternate_line, &cmd.AlternateByteMode) != 0U)
    {
        return 1U;
    }
    if (alternate_line != 0U)
    {
        if (prv_map_alt_size(alternate_len, &cmd.AlternateBytesSize) != 0U)
        {
            return 1U;
        }
    }

    data_len = (in_len > 0U) ? in_len : out_len;
    if (data_len > 0U)
    {
        if ((data_line == 0U) || (prv_map_data_line(data_line, &cmd.DataMode) != 0U))
        {
            return 1U;
        }
        cmd.NbData = data_len;
    }
    else
    {
        cmd.DataMode = QSPI_DATA_NONE;
        cmd.NbData   = 0U;
    }

    timeout = W25Q128_QSPI_TIMEOUT_MS + (data_len >> 10U);

    if (HAL_QSPI_Command(&hqspi, &cmd, timeout) != HAL_OK)
    {
        (void)HAL_QSPI_Abort(&hqspi);
        return 1U;
    }

    if (in_len > 0U)
    {
        if (HAL_QSPI_Transmit(&hqspi, in_buf, timeout) != HAL_OK)
        {
            (void)HAL_QSPI_Abort(&hqspi);
            return 1U;
        }
    }
    else if (out_len > 0U)
    {
        if (HAL_QSPI_Receive(&hqspi, out_buf, timeout) != HAL_OK)
        {
            (void)HAL_QSPI_Abort(&hqspi);
            return 1U;
        }
    }

    return 0U;
}

static void prv_delay_ms(uint32_t ms)
{
    if (ms == 0U)
    {
        return;
    }

    if (osKernelGetState() == osKernelRunning)
    {
        (void)osDelay(ms);
    }
    else
    {
        HAL_Delay(ms);
    }
}

static void prv_delay_us(uint32_t us)
{
    uint32_t ms_part;
    uint32_t rem_us;

    if (us == 0U)
    {
        return;
    }

    ms_part = us / 1000U;
    rem_us  = us % 1000U;
    if (ms_part > 0U)
    {
        prv_delay_ms(ms_part);
    }

    if (rem_us == 0U)
    {
        return;
    }

    if (gs_dwt_ready != 0U)
    {
        uint32_t start = DWT->CYCCNT;
        uint32_t ticks = rem_us * (SystemCoreClock / 1000000U);

        while ((uint32_t)(DWT->CYCCNT - start) < ticks)
        {
        }
    }
    else
    {
        volatile uint32_t loops = rem_us * (SystemCoreClock / 4000000U);

        while (loops > 0U)
        {
            loops--;
        }
    }
}

static void prv_debug_print(const char *const fmt, ...)
{
#if (W25Q128_DEBUG_ENABLE == 1)
    va_list args;

    va_start(args, fmt);
    ulog_vmessage(ULOG_DEBUG_LEVEL, fmt, args);
    va_end(args);
#else
    (void)fmt;
#endif
}

/* ============================================================================
 * 第二部分: 内部辅助函数 (ISR 拦截、并发锁、边界校验与无锁实现)
 * ============================================================================ */

static uint8_t prv_in_isr(void)
{
    return (__get_IPSR() != 0U) ? 1U : 0U;
}

static w25q128_status_t prv_ensure_mutex(void)
{
    osMutexId_t new_mutex;
    int32_t     lock_state;

    if (gs_mutex != NULL)
    {
        return W25Q128_OK;
    }

    if (osKernelGetState() == osKernelInactive)
    {
        return W25Q128_OK;
    }

    new_mutex = osMutexNew(&gs_mutex_attr);
    if (new_mutex == NULL)
    {
        return W25Q128_ERR_IO;
    }

    if (osKernelGetState() == osKernelRunning)
    {
        lock_state = osKernelLock();
        if (gs_mutex == NULL)
        {
            gs_mutex  = new_mutex;
            new_mutex = NULL;
        }
        (void)osKernelRestoreLock(lock_state);
    }
    else
    {
        gs_mutex  = new_mutex;
        new_mutex = NULL;
    }

    if (new_mutex != NULL)
    {
        (void)osMutexDelete(new_mutex);
    }

    return W25Q128_OK;
}

static w25q128_status_t prv_lock(uint8_t *locked)
{
    osStatus_t os_ret;

    *locked = 0U;

    if (osKernelGetState() != osKernelRunning)
    {
        return W25Q128_OK;
    }

    if (prv_ensure_mutex() != W25Q128_OK)
    {
        return W25Q128_ERR_IO;
    }

    os_ret = osMutexAcquire(gs_mutex, W25Q128_MUTEX_TIMEOUT_MS);
    if (os_ret != osOK)
    {
        return W25Q128_ERR_TIMEOUT;
    }

    *locked = 1U;
    return W25Q128_OK;
}

static void prv_unlock(uint8_t locked)
{
    if ((locked != 0U) && (gs_mutex != NULL))
    {
        (void)osMutexRelease(gs_mutex);
    }
}

static w25q128_status_t prv_check_range(uint32_t addr, uint32_t len)
{
    if (len == 0U)
    {
        return W25Q128_ERR_PARAM;
    }

    if ((addr >= W25Q128_TOTAL_SIZE) || (len > (W25Q128_TOTAL_SIZE - addr)))
    {
        return W25Q128_ERR_RANGE;
    }

    return W25Q128_OK;
}

static w25q128_status_t prv_read_unlocked(uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint8_t drv_ret;

#if (W25Q128_USE_QPI_MODE == 1)
    drv_ret = w25qxx_read(&gs_handle, addr, buf, len);
#else
    drv_ret = w25qxx_fast_read_quad_io(&gs_handle, addr, buf, len);
#endif

    return (drv_ret == 0U) ? W25Q128_OK : W25Q128_ERR_IO;
}

static w25q128_status_t prv_write_no_erase_unlocked(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    uint32_t cur_addr = addr;
    uint32_t remain   = len;
    const uint8_t *ptr = buf;

    while (remain > 0U)
    {
        uint16_t chunk = (remain > W25Q128_PAGE_SIZE) ? (uint16_t)W25Q128_PAGE_SIZE : (uint16_t)remain;
        uint8_t  drv_ret;

#if (W25Q128_USE_QPI_MODE == 1)
        drv_ret = w25qxx_page_program(&gs_handle, cur_addr, (uint8_t *)ptr, chunk);
#else
        drv_ret = w25qxx_page_program_quad_input(&gs_handle, cur_addr, (uint8_t *)ptr, chunk);
#endif
        if (drv_ret == 6U)
        {
            return W25Q128_ERR_TIMEOUT;
        }
        if (drv_ret != 0U)
        {
            return W25Q128_ERR_IO;
        }

        cur_addr += chunk;
        ptr      += chunk;
        remain   -= chunk;
    }

    return W25Q128_OK;
}

static w25q128_status_t prv_map_erase_err(uint8_t drv_ret)
{
    switch (drv_ret)
    {
        case 0U: return W25Q128_OK;
        case 4U: return W25Q128_ERR_ALIGN;
        case 6U: return W25Q128_ERR_TIMEOUT;
        default: return W25Q128_ERR_IO;
    }
}

/* ============================================================================
 * 第三部分: 对外应用 API 实现
 * ============================================================================ */

w25q128_status_t W25Q128_Init(void)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;
#if (W25Q128_USE_QPI_MODE == 0)
    uint8_t          sr2 = 0U;
#endif

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    status = prv_ensure_mutex();
    if (status != W25Q128_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited != 0U)
    {
        prv_unlock(locked);
        return W25Q128_OK;
    }

    DRIVER_W25QXX_LINK_INIT(&gs_handle, w25qxx_handle_t);
    DRIVER_W25QXX_LINK_SPI_QSPI_INIT(&gs_handle, prv_qspi_init);
    DRIVER_W25QXX_LINK_SPI_QSPI_DEINIT(&gs_handle, prv_qspi_deinit);
    DRIVER_W25QXX_LINK_SPI_QSPI_WRITE_READ(&gs_handle, prv_qspi_write_read);
    DRIVER_W25QXX_LINK_DELAY_MS(&gs_handle, prv_delay_ms);
    DRIVER_W25QXX_LINK_DELAY_US(&gs_handle, prv_delay_us);
    DRIVER_W25QXX_LINK_DEBUG_PRINT(&gs_handle, prv_debug_print);

    (void)w25qxx_set_type(&gs_handle, W25Q128);
#if (W25Q128_USE_QPI_MODE == 1)
    (void)w25qxx_set_interface(&gs_handle, W25QXX_INTERFACE_QSPI);
    (void)w25qxx_set_dual_quad_spi(&gs_handle, W25QXX_BOOL_FALSE);
#else
    (void)w25qxx_set_interface(&gs_handle, W25QXX_INTERFACE_SPI);
    (void)w25qxx_set_dual_quad_spi(&gs_handle, W25QXX_BOOL_TRUE);
#endif

    drv_ret = w25qxx_init(&gs_handle);
    if (drv_ret != 0U)
    {
        gs_handle.inited = 0U;
        prv_unlock(locked);
        return (drv_ret == 6U) ? W25Q128_ERR_ID : W25Q128_ERR_IO;
    }

#if (W25Q128_USE_QPI_MODE == 0)
    /* Quad SPI 模式下须确保 Status Register 2 的 QE 位置位，才能使用 0xEB / 0x32 四线指令 */
    if (w25qxx_get_status2(&gs_handle, &sr2) != 0U)
    {
        gs_handle.inited = 0U;
        prv_unlock(locked);
        return W25Q128_ERR_IO;
    }

    if ((sr2 & (uint8_t)W25QXX_STATUS2_QUAD_ENABLE) == 0U)
    {
        if (w25qxx_set_status2(&gs_handle, (uint8_t)(sr2 | (uint8_t)W25QXX_STATUS2_QUAD_ENABLE)) != 0U)
        {
            gs_handle.inited = 0U;
            prv_unlock(locked);
            return W25Q128_ERR_IO;
        }
    }
#endif

    gs_inited = 1U;
    prv_unlock(locked);
    return W25Q128_OK;
}

w25q128_status_t W25Q128_DeInit(void)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_OK;
    }

    drv_ret = w25qxx_deinit(&gs_handle);
    /* 补齐 driver_w25qxx.c w25qxx_deinit() 未清零 handle->inited 的遗漏 */
    gs_handle.inited = 0U;
    gs_inited        = 0U;

    prv_unlock(locked);
    return (drv_ret == 0U) ? W25Q128_OK : W25Q128_ERR_IO;
}

w25q128_status_t W25Q128_ReadJedecId(uint8_t *manufacturer, uint16_t *device_id)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          mfr    = 0U;
    uint8_t          dev[2] = {0U, 0U};
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if ((manufacturer == NULL) && (device_id == NULL))
    {
        return W25Q128_ERR_PARAM;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_get_jedec_id(&gs_handle, &mfr, dev);
    prv_unlock(locked);

    if (drv_ret != 0U)
    {
        return W25Q128_ERR_IO;
    }

    if (manufacturer != NULL)
    {
        *manufacturer = mfr;
    }
    if (device_id != NULL)
    {
        *device_id = (uint16_t)(((uint16_t)dev[0] << 8) | (uint16_t)dev[1]);
    }

    return W25Q128_OK;
}

w25q128_status_t W25Q128_ReadUniqueId(uint8_t uid[8])
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (uid == NULL)
    {
        return W25Q128_ERR_PARAM;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_get_unique_id(&gs_handle, uid);
    prv_unlock(locked);

    return (drv_ret == 0U) ? W25Q128_OK : W25Q128_ERR_IO;
}

w25q128_status_t W25Q128_GetInfo(w25qxx_info_t *info)
{
    if (info == NULL)
    {
        return W25Q128_ERR_PARAM;
    }

    return (w25qxx_info(info) == 0U) ? W25Q128_OK : W25Q128_ERR_PARAM;
}

w25q128_status_t W25Q128_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (buf == NULL)
    {
        return W25Q128_ERR_PARAM;
    }

    status = prv_check_range(addr, len);
    if (status != W25Q128_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    status = prv_read_unlocked(addr, buf, len);
    prv_unlock(locked);
    return status;
}

w25q128_status_t W25Q128_Write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (buf == NULL)
    {
        return W25Q128_ERR_PARAM;
    }

    status = prv_check_range(addr, len);
    if (status != W25Q128_OK)
    {
        return status;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    /* w25qxx_write 仅读取 buf 内容，不修改调用方缓冲区 */
    drv_ret = w25qxx_write(&gs_handle, addr, (uint8_t *)buf, len);
    prv_unlock(locked);

    return (drv_ret == 0U) ? W25Q128_OK : W25Q128_ERR_IO;
}

w25q128_status_t W25Q128_WriteNoErase(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (buf == NULL)
    {
        return W25Q128_ERR_PARAM;
    }

    status = prv_check_range(addr, len);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if ((addr % W25Q128_PAGE_SIZE) != 0U)
    {
        return W25Q128_ERR_ALIGN;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    status = prv_write_no_erase_unlocked(addr, buf, len);
    prv_unlock(locked);
    return status;
}

w25q128_status_t W25Q128_EraseSector4K(uint32_t addr)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (addr >= W25Q128_TOTAL_SIZE)
    {
        return W25Q128_ERR_RANGE;
    }

    if ((addr % W25Q128_SECTOR_SIZE) != 0U)
    {
        return W25Q128_ERR_ALIGN;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_sector_erase_4k(&gs_handle, addr);
    prv_unlock(locked);
    return prv_map_erase_err(drv_ret);
}

w25q128_status_t W25Q128_EraseBlock32K(uint32_t addr)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (addr >= W25Q128_TOTAL_SIZE)
    {
        return W25Q128_ERR_RANGE;
    }

    if ((addr % W25Q128_BLOCK_32K_SIZE) != 0U)
    {
        return W25Q128_ERR_ALIGN;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_block_erase_32k(&gs_handle, addr);
    prv_unlock(locked);
    return prv_map_erase_err(drv_ret);
}

w25q128_status_t W25Q128_EraseBlock64K(uint32_t addr)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (addr >= W25Q128_TOTAL_SIZE)
    {
        return W25Q128_ERR_RANGE;
    }

    if ((addr % W25Q128_BLOCK_64K_SIZE) != 0U)
    {
        return W25Q128_ERR_ALIGN;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_block_erase_64k(&gs_handle, addr);
    prv_unlock(locked);
    return prv_map_erase_err(drv_ret);
}

w25q128_status_t W25Q128_EraseRange(uint32_t addr, uint32_t len)
{
    w25q128_status_t status;
    uint8_t          locked   = 0U;
    uint32_t         cur_addr = addr;
    uint32_t         remain   = len;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    status = prv_check_range(addr, len);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (((addr % W25Q128_SECTOR_SIZE) != 0U) || ((len % W25Q128_SECTOR_SIZE) != 0U))
    {
        return W25Q128_ERR_ALIGN;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    /* 贪心选用最大合法块尺寸擦除，减少总等待时间 */
    while (remain > 0U)
    {
        uint8_t  drv_ret;
        uint32_t step;

        if (((cur_addr % W25Q128_BLOCK_64K_SIZE) == 0U) && (remain >= W25Q128_BLOCK_64K_SIZE))
        {
            drv_ret = w25qxx_block_erase_64k(&gs_handle, cur_addr);
            step    = W25Q128_BLOCK_64K_SIZE;
        }
        else if (((cur_addr % W25Q128_BLOCK_32K_SIZE) == 0U) && (remain >= W25Q128_BLOCK_32K_SIZE))
        {
            drv_ret = w25qxx_block_erase_32k(&gs_handle, cur_addr);
            step    = W25Q128_BLOCK_32K_SIZE;
        }
        else
        {
            drv_ret = w25qxx_sector_erase_4k(&gs_handle, cur_addr);
            step    = W25Q128_SECTOR_SIZE;
        }

        status = prv_map_erase_err(drv_ret);
        if (status != W25Q128_OK)
        {
            prv_unlock(locked);
            return status;
        }

        cur_addr += step;
        remain   -= step;
    }

    prv_unlock(locked);
    return W25Q128_OK;
}

w25q128_status_t W25Q128_EraseChip(void)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_chip_erase(&gs_handle);
    prv_unlock(locked);

    if (drv_ret == 4U)
    {
        return W25Q128_ERR_TIMEOUT;
    }
    return (drv_ret == 0U) ? W25Q128_OK : W25Q128_ERR_IO;
}

w25q128_status_t W25Q128_PowerDown(void)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_power_down(&gs_handle);
    prv_unlock(locked);
    return (drv_ret == 0U) ? W25Q128_OK : W25Q128_ERR_IO;
}

w25q128_status_t W25Q128_WakeUp(void)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    drv_ret = w25qxx_release_power_down(&gs_handle);
    prv_unlock(locked);
    return (drv_ret == 0U) ? W25Q128_OK : W25Q128_ERR_IO;
}

#if (W25Q128_ENABLE_SELFTEST == 1)
w25q128_status_t W25Q128_SelfTest(uint32_t sector_addr)
{
    w25q128_status_t status;
    uint8_t          locked = 0U;
    uint8_t          drv_ret;
    uint32_t         i;

    if (prv_in_isr() != 0U)
    {
        return W25Q128_ERR_ISR;
    }

    if (sector_addr >= W25Q128_TOTAL_SIZE)
    {
        return W25Q128_ERR_RANGE;
    }

    if ((sector_addr % W25Q128_SECTOR_SIZE) != 0U)
    {
        return W25Q128_ERR_ALIGN;
    }

    status = prv_lock(&locked);
    if (status != W25Q128_OK)
    {
        return status;
    }

    if (gs_inited == 0U)
    {
        prv_unlock(locked);
        return W25Q128_ERR_NOT_INIT;
    }

    /* 1. 擦除目标 4KB 扇区并校验全 0xFF（复用 gs_handle.buf_4k，零大栈帧） */
    drv_ret = w25qxx_sector_erase_4k(&gs_handle, sector_addr);
    status  = prv_map_erase_err(drv_ret);
    if (status != W25Q128_OK)
    {
        prv_unlock(locked);
        return status;
    }

    status = prv_read_unlocked(sector_addr, gs_handle.buf_4k, W25Q128_SELFTEST_LEN);
    if (status != W25Q128_OK)
    {
        prv_unlock(locked);
        return status;
    }
    for (i = 0U; i < W25Q128_SELFTEST_LEN; i++)
    {
        if (gs_handle.buf_4k[i] != 0xFFU)
        {
            prv_unlock(locked);
            return W25Q128_ERR_VERIFY;
        }
    }

    /* 2. 生成 512B 伪随机测试序列并跨 2 个 256B 页写入 */
    for (i = 0U; i < W25Q128_SELFTEST_LEN; i++)
    {
        gs_handle.buf_4k[i] = (uint8_t)(((i * 37U) ^ 0xA5U) & 0xFFU);
    }

    status = prv_write_no_erase_unlocked(sector_addr, gs_handle.buf_4k, W25Q128_SELFTEST_LEN);
    if (status != W25Q128_OK)
    {
        prv_unlock(locked);
        return status;
    }

    /* 3. 四线回读并逐字节比对 */
    memset(gs_handle.buf_4k, 0, W25Q128_SELFTEST_LEN);
    status = prv_read_unlocked(sector_addr, gs_handle.buf_4k, W25Q128_SELFTEST_LEN);
    if (status != W25Q128_OK)
    {
        prv_unlock(locked);
        return status;
    }
    for (i = 0U; i < W25Q128_SELFTEST_LEN; i++)
    {
        uint8_t expected = (uint8_t)(((i * 37U) ^ 0xA5U) & 0xFFU);
        if (gs_handle.buf_4k[i] != expected)
        {
            prv_unlock(locked);
            return W25Q128_ERR_VERIFY;
        }
    }

    /* 4. 清理测试扇区恢复为擦空状态 */
    drv_ret = w25qxx_sector_erase_4k(&gs_handle, sector_addr);
    status  = prv_map_erase_err(drv_ret);

    prv_unlock(locked);
    return status;
}
#endif
