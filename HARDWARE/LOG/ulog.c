/**
MIT License

Copyright (c) 2019 R. Dunbar Poor <rdpoor@gmail.com>

Permission is hereby granted, free of charge, to any person obtaining a copy of
this software and associated documentation files (the "Software"), to deal in
the Software without restriction, including without limitation the rights to
use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
the Software, and to permit persons to whom the Software is furnished to do so,
subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

/**
 * @file    ulog.c
 * @brief   uLog 核心分发 + STM32H743 FreeRTOS/USART1 异步日志后端实现
 */

#include "ulog.h"

#if (ULOG_ENABLED == 1)

#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "usart.h"
#include "cmsis_os.h"

/* 编译期校验环形缓冲大小必须为 2 的幂 */
typedef char ulog_ringbuf_pow2_check[((ULOG_RINGBUF_SIZE > 0U) &&
                                      ((ULOG_RINGBUF_SIZE & (ULOG_RINGBUF_SIZE - 1U)) == 0U)) ? 1 : -1];

#define ULOG_RINGBUF_MASK   (ULOG_RINGBUF_SIZE - 1U)

/* ============================================================================
 * 私有类型与静态存储
 * ============================================================================ */

typedef struct {
    ulog_function_t fn;
    ulog_level_t    threshold;
} subscriber_t;

/* uLog 核心分发状态（受 s_log_mutex 保护） */
static subscriber_t s_subscribers[ULOG_MAX_SUBSCRIBERS];
static char         s_message[ULOG_MAX_MESSAGE_LENGTH];
static char         s_line_buf[ULOG_LINE_BUF_SIZE];
static ulog_level_t s_lowest_log_level = ULOG_ALWAYS_LEVEL;
#if (ULOG_SHOW_FILE_LINE == 1)
static const char  *s_cur_file = NULL;
static int          s_cur_line = 0;
#endif

/* SPSC 静态环形缓冲：生产者持 s_log_mutex 推进 head，消费者持 s_tx_mutex 推进 tail */
static uint8_t           s_ringbuf[ULOG_RINGBUF_SIZE];
static volatile uint32_t s_rb_head     = 0U;
static volatile uint32_t s_rb_tail     = 0U;
static volatile uint32_t s_drop_count  = 0U;
static volatile uint8_t  s_tx_error    = 0U;
static volatile uint8_t  s_port_inited = 0U;

/* FreeRTOS 同步原语 */
static osMutexId_t     s_log_mutex   = NULL;  /* 保护格式化、订阅表与 RingBuffer 写端 */
static osMutexId_t     s_tx_mutex    = NULL;  /* 保护 USART1 发送与 RingBuffer 读端 */
static osSemaphoreId_t s_data_sem    = NULL;  /* 通知 LOG_Task 有新数据待发送 */
static osSemaphoreId_t s_tx_done_sem = NULL;  /* USART1 IT 发送完成同步信号量 */

static const osMutexAttr_t s_log_mutex_attr = {
    .name      = "ULOG_LogMutex",
    .attr_bits = osMutexPrioInherit,
    .cb_mem    = NULL,
    .cb_size   = 0U,
};

static const osMutexAttr_t s_tx_mutex_attr = {
    .name      = "ULOG_TxMutex",
    .attr_bits = osMutexPrioInherit,
    .cb_mem    = NULL,
    .cb_size   = 0U,
};

static const osSemaphoreAttr_t s_data_sem_attr = {
    .name    = "ULOG_DataSem",
    .cb_mem  = NULL,
    .cb_size = 0U,
};

static const osSemaphoreAttr_t s_tx_done_sem_attr = {
    .name    = "ULOG_TxDoneSem",
    .cb_mem  = NULL,
    .cb_size = 0U,
};

/* 私有前向声明 */
static ulog_level_t prv_lowest_log_level_unlocked(void);
static ulog_err_t   prv_subscribe_unlocked(ulog_function_t fn, ulog_level_t threshold);
static ulog_err_t   prv_unsubscribe_unlocked(ulog_function_t fn);
static void         prv_uart_subscriber(ulog_level_t severity, char *msg);
static void         prv_vmessage_impl(ulog_level_t severity, const char *file, int line,
                                      const char *fmt, va_list ap);

/* ============================================================================
 * 内部辅助函数 (ISR 判别、并发锁、RingBuffer 与格式化)
 * ============================================================================ */

static uint8_t prv_in_isr(void)
{
    return (__get_IPSR() != 0U) ? 1U : 0U;
}

static uint8_t prv_log_lock(uint8_t *locked)
{
    *locked = 0U;

    if (osKernelGetState() != osKernelRunning)
    {
        return 1U;
    }

    if (s_log_mutex == NULL)
    {
        return 1U;
    }

    if (osMutexAcquire(s_log_mutex, ULOG_MUTEX_TIMEOUT_MS) != osOK)
    {
        s_drop_count++;
        return 0U;
    }

    *locked = 1U;
    return 1U;
}

static void prv_log_unlock(uint8_t locked)
{
    if ((locked != 0U) && (s_log_mutex != NULL))
    {
        (void)osMutexRelease(s_log_mutex);
    }
}

static uint8_t prv_tx_lock(uint8_t *locked, uint32_t timeout_ms)
{
    *locked = 0U;

    if ((osKernelGetState() != osKernelRunning) || (s_tx_mutex == NULL))
    {
        return 1U;
    }

    if (osMutexAcquire(s_tx_mutex, timeout_ms) != osOK)
    {
        return 0U;
    }

    *locked = 1U;
    return 1U;
}

static void prv_tx_unlock(uint8_t locked)
{
    if ((locked != 0U) && (s_tx_mutex != NULL))
    {
        (void)osMutexRelease(s_tx_mutex);
    }
}

static const char *prv_short_level_name(ulog_level_t severity)
{
    switch (severity)
    {
        case ULOG_TRACE_LEVEL:    return "TRACE";
        case ULOG_DEBUG_LEVEL:    return "DEBUG";
        case ULOG_INFO_LEVEL:     return "INFO ";
        case ULOG_WARNING_LEVEL:  return "WARN ";
        case ULOG_ERROR_LEVEL:    return "ERROR";
        case ULOG_CRITICAL_LEVEL: return "CRIT ";
        case ULOG_ALWAYS_LEVEL:   return "ALWYS";
        default:                  return "UNKWN";
    }
}

#if (ULOG_USE_COLOR == 1)
static const char *prv_level_color(ulog_level_t severity)
{
    switch (severity)
    {
        case ULOG_TRACE_LEVEL:    return "\x1b[90m";
        case ULOG_DEBUG_LEVEL:    return "\x1b[36m";
        case ULOG_INFO_LEVEL:     return "\x1b[32m";
        case ULOG_WARNING_LEVEL:  return "\x1b[33m";
        case ULOG_ERROR_LEVEL:    return "\x1b[31m";
        case ULOG_CRITICAL_LEVEL: return "\x1b[1;35m";
        default:                  return "\x1b[0m";
    }
}
#endif

#if (ULOG_SHOW_FILE_LINE == 1)
static const char *prv_basename(const char *path)
{
    const char *p;
    const char *last = path;

    if (path == NULL)
    {
        return "";
    }

    for (p = path; *p != '\0'; p++)
    {
        if ((*p == '\\') || (*p == '/'))
        {
            last = p + 1;
        }
    }

    return last;
}
#endif

/**
 * @brief  向环形缓冲写入整行数据（需在持有 s_log_mutex 时调用）
 * @retval 1 写入成功，0 空间不足已整行丢弃
 */
static uint8_t prv_rb_push_unlocked(const uint8_t *data, uint16_t len)
{
    uint32_t head;
    uint32_t tail;
    uint32_t used;
    uint32_t pos;
    uint32_t first;

    if ((data == NULL) || (len == 0U))
    {
        return 0U;
    }

    head = s_rb_head;
    tail = s_rb_tail;
    used = head - tail;

    if ((used >= ULOG_RINGBUF_SIZE) || ((ULOG_RINGBUF_SIZE - used) < (uint32_t)len))
    {
        s_drop_count++;
        return 0U;
    }

    pos   = head & ULOG_RINGBUF_MASK;
    first = ULOG_RINGBUF_SIZE - pos;

    if (first >= (uint32_t)len)
    {
        memcpy(&s_ringbuf[pos], data, len);
    }
    else
    {
        memcpy(&s_ringbuf[pos], data, first);
        memcpy(&s_ringbuf[0], data + first, (uint32_t)len - first);
    }

    __DMB();
    s_rb_head = head + (uint32_t)len;

    return 1U;
}

/**
 * @brief  默认 USART1 订阅回调：拼装时间戳与级别后投递至 RingBuffer 或同步直发
 */
static void prv_uart_subscriber(ulog_level_t severity, char *msg)
{
    uint32_t tick;
    uint32_t sec;
    uint32_t ms;
    size_t   msg_len;
    int      n;
    uint16_t line_len;

    if (msg == NULL)
    {
        return;
    }

    /* 剥离正文尾部可能自带的 \r/\n，避免重复换行 */
    msg_len = strlen(msg);
    while ((msg_len > 0U) && ((msg[msg_len - 1U] == '\n') || (msg[msg_len - 1U] == '\r')))
    {
        msg[msg_len - 1U] = '\0';
        msg_len--;
    }

    tick = HAL_GetTick();
    sec  = tick / 1000U;
    ms   = tick % 1000U;

#if (ULOG_USE_COLOR == 1)
  #if (ULOG_SHOW_FILE_LINE == 1)
    if (s_cur_file != NULL)
    {
        n = snprintf(s_line_buf, sizeof(s_line_buf), "%s[%05lu.%03lu][%s][%s:%d] %s\x1b[0m\r\n",
                     prv_level_color(severity),
                     (unsigned long)sec, (unsigned long)ms,
                     prv_short_level_name(severity),
                     prv_basename(s_cur_file), s_cur_line,
                     msg);
    }
    else
    {
        n = snprintf(s_line_buf, sizeof(s_line_buf), "%s[%05lu.%03lu][%s] %s\x1b[0m\r\n",
                     prv_level_color(severity),
                     (unsigned long)sec, (unsigned long)ms,
                     prv_short_level_name(severity),
                     msg);
    }
  #else
    n = snprintf(s_line_buf, sizeof(s_line_buf), "%s[%05lu.%03lu][%s] %s\x1b[0m\r\n",
                 prv_level_color(severity),
                 (unsigned long)sec, (unsigned long)ms,
                 prv_short_level_name(severity),
                 msg);
  #endif
#else
  #if (ULOG_SHOW_FILE_LINE == 1)
    if (s_cur_file != NULL)
    {
        n = snprintf(s_line_buf, sizeof(s_line_buf), "[%05lu.%03lu][%s][%s:%d] %s\r\n",
                     (unsigned long)sec, (unsigned long)ms,
                     prv_short_level_name(severity),
                     prv_basename(s_cur_file), s_cur_line,
                     msg);
    }
    else
    {
        n = snprintf(s_line_buf, sizeof(s_line_buf), "[%05lu.%03lu][%s] %s\r\n",
                     (unsigned long)sec, (unsigned long)ms,
                     prv_short_level_name(severity),
                     msg);
    }
  #else
    n = snprintf(s_line_buf, sizeof(s_line_buf), "[%05lu.%03lu][%s] %s\r\n",
                 (unsigned long)sec, (unsigned long)ms,
                 prv_short_level_name(severity),
                 msg);
  #endif
#endif

    if (n <= 0)
    {
        return;
    }

    if ((size_t)n >= sizeof(s_line_buf))
    {
        /* 发生截断时保证行尾以 \r\n 结束 */
        s_line_buf[sizeof(s_line_buf) - 3U] = '\r';
        s_line_buf[sizeof(s_line_buf) - 2U] = '\n';
        s_line_buf[sizeof(s_line_buf) - 1U] = '\0';
        line_len = (uint16_t)(sizeof(s_line_buf) - 1U);
    }
    else
    {
        line_len = (uint16_t)n;
    }

    if ((osKernelGetState() == osKernelRunning) && (s_port_inited != 0U) && (s_data_sem != NULL))
    {
        if (prv_rb_push_unlocked((const uint8_t *)s_line_buf, line_len) != 0U)
        {
            (void)osSemaphoreRelease(s_data_sem);
        }
    }
    else
    {
        /* 调度器启动前自动降级为轮询直发，保障开机早期日志可见 */
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)s_line_buf, line_len, ULOG_TX_TIMEOUT_MS);
    }
}

/* ============================================================================
 * uLog 核心分发实现（修复原版缺陷并内置并发保护）
 * ============================================================================ */

static ulog_level_t prv_lowest_log_level_unlocked(void)
{
    ulog_level_t lowest_log_level = ULOG_ALWAYS_LEVEL;
    int i;

    for (i = 0; i < ULOG_MAX_SUBSCRIBERS; i++)
    {
        if (s_subscribers[i].fn != NULL)
        {
            if (s_subscribers[i].threshold < lowest_log_level)
            {
                lowest_log_level = s_subscribers[i].threshold;
            }
        }
    }

    return lowest_log_level;
}

static ulog_err_t prv_subscribe_unlocked(ulog_function_t fn, ulog_level_t threshold)
{
    int available_slot = -1;
    int i;

    if (fn == NULL)
    {
        return ULOG_ERR_NOT_SUBSCRIBED;
    }

    for (i = 0; i < ULOG_MAX_SUBSCRIBERS; i++)
    {
        if (s_subscribers[i].fn == fn)
        {
            /* 修复原版缺陷：更新已订阅者阈值后必须刷新最低级别缓存 */
            s_subscribers[i].threshold = threshold;
            s_lowest_log_level = prv_lowest_log_level_unlocked();
            return ULOG_ERR_NONE;
        }
        else if (s_subscribers[i].fn == NULL)
        {
            if (available_slot == -1)
            {
                available_slot = i;
            }
        }
    }

    if (available_slot == -1)
    {
        return ULOG_ERR_SUBSCRIBERS_EXCEEDED;
    }

    s_subscribers[available_slot].fn        = fn;
    s_subscribers[available_slot].threshold = threshold;
    s_lowest_log_level = prv_lowest_log_level_unlocked();

    return ULOG_ERR_NONE;
}

static ulog_err_t prv_unsubscribe_unlocked(ulog_function_t fn)
{
    int i;

    for (i = 0; i < ULOG_MAX_SUBSCRIBERS; i++)
    {
        if (s_subscribers[i].fn == fn)
        {
            s_subscribers[i].fn = NULL;
            s_lowest_log_level  = prv_lowest_log_level_unlocked();
            return ULOG_ERR_NONE;
        }
    }

    return ULOG_ERR_NOT_SUBSCRIBED;
}

void ulog_init(void)
{
    uint8_t locked = 0U;

    if (prv_in_isr() != 0U)
    {
        return;
    }

    if (prv_log_lock(&locked) == 0U)
    {
        return;
    }

    memset(s_subscribers, 0, sizeof(s_subscribers));
    s_lowest_log_level = prv_lowest_log_level_unlocked();

    prv_log_unlock(locked);
}

ulog_err_t ulog_subscribe(ulog_function_t fn, ulog_level_t threshold)
{
    uint8_t    locked = 0U;
    ulog_err_t err;

    if (prv_in_isr() != 0U)
    {
        return ULOG_ERR_SUBSCRIBERS_EXCEEDED;
    }

    if (prv_log_lock(&locked) == 0U)
    {
        return ULOG_ERR_SUBSCRIBERS_EXCEEDED;
    }

    err = prv_subscribe_unlocked(fn, threshold);
    prv_log_unlock(locked);

    return err;
}

ulog_err_t ulog_unsubscribe(ulog_function_t fn)
{
    uint8_t    locked = 0U;
    ulog_err_t err;

    if (prv_in_isr() != 0U)
    {
        return ULOG_ERR_NOT_SUBSCRIBED;
    }

    if (prv_log_lock(&locked) == 0U)
    {
        return ULOG_ERR_NOT_SUBSCRIBED;
    }

    err = prv_unsubscribe_unlocked(fn);
    prv_log_unlock(locked);

    return err;
}

const char *ulog_level_name(ulog_level_t severity)
{
    switch (severity)
    {
        case ULOG_TRACE_LEVEL:    return "TRACE";
        case ULOG_DEBUG_LEVEL:    return "DEBUG";
        case ULOG_INFO_LEVEL:     return "INFO";
        case ULOG_WARNING_LEVEL:  return "WARNING";
        case ULOG_ERROR_LEVEL:    return "ERROR";
        case ULOG_CRITICAL_LEVEL: return "CRITICAL";
        case ULOG_ALWAYS_LEVEL:   return "ALWAYS";
        default:                  return "UNKNOWN";
    }
}

static void prv_vmessage_impl(ulog_level_t severity, const char *file, int line,
                              const char *fmt, va_list ap)
{
    uint8_t locked = 0U;
    int     i;

    if (prv_in_isr() != 0U)
    {
        s_drop_count++;
        return;
    }

    if (fmt == NULL)
    {
        return;
    }

    /* 快速过滤：低于所有订阅者阈值时直接返回 */
    if (severity < s_lowest_log_level)
    {
        return;
    }

    if (prv_log_lock(&locked) == 0U)
    {
        return;
    }

    /* 持锁后二次校验，防止期间阈值变化 */
    if (severity >= s_lowest_log_level)
    {
#if (ULOG_SHOW_FILE_LINE == 1)
        s_cur_file = file;
        s_cur_line = line;
#else
        (void)file;
        (void)line;
#endif

        (void)vsnprintf(s_message, sizeof(s_message), fmt, ap);

        for (i = 0; i < ULOG_MAX_SUBSCRIBERS; i++)
        {
            if ((s_subscribers[i].fn != NULL) && (severity >= s_subscribers[i].threshold))
            {
                s_subscribers[i].fn(severity, s_message);
            }
        }

#if (ULOG_SHOW_FILE_LINE == 1)
        s_cur_file = NULL;
        s_cur_line = 0;
#endif
    }

    prv_log_unlock(locked);

    /* 严重故障日志在释放 s_log_mutex 后立即阻塞刷盘，规避双锁嵌套与现场丢失 */
    if (severity == ULOG_CRITICAL_LEVEL)
    {
        ulog_flush_blocking(ULOG_TX_TIMEOUT_MS);
    }
}

void ulog_vmessage(ulog_level_t severity, const char *fmt, va_list ap)
{
    prv_vmessage_impl(severity, NULL, 0, fmt, ap);
}

void ulog_message(ulog_level_t severity, const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    prv_vmessage_impl(severity, NULL, 0, fmt, ap);
    va_end(ap);
}

void ulog_message_ex(ulog_level_t severity, const char *file, int line, const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    prv_vmessage_impl(severity, file, line, fmt, ap);
    va_end(ap);
}

/* ============================================================================
 * STM32 平台适配与异步消费实现
 * ============================================================================ */

int32_t ulog_port_init(void)
{
    if (prv_in_isr() != 0U)
    {
        return -1;
    }

    if (s_port_inited != 0U)
    {
        return 0;
    }

    /* 仅在 RTOS 内核已初始化后创建内核对象（支持 MX_FREERTOS_Init 中提前调用） */
    if (osKernelGetState() != osKernelInactive)
    {
        if (s_log_mutex == NULL)
        {
            s_log_mutex = osMutexNew(&s_log_mutex_attr);
            if (s_log_mutex == NULL)
            {
                return -2;
            }
        }

        if (s_tx_mutex == NULL)
        {
            s_tx_mutex = osMutexNew(&s_tx_mutex_attr);
            if (s_tx_mutex == NULL)
            {
                return -3;
            }
        }

        if (s_data_sem == NULL)
        {
            s_data_sem = osSemaphoreNew(1U, 0U, &s_data_sem_attr);
            if (s_data_sem == NULL)
            {
                return -4;
            }
        }

        if (s_tx_done_sem == NULL)
        {
            s_tx_done_sem = osSemaphoreNew(1U, 0U, &s_tx_done_sem_attr);
            if (s_tx_done_sem == NULL)
            {
                return -5;
            }
        }
    }

    s_rb_head    = 0U;
    s_rb_tail    = 0U;
    s_drop_count = 0U;
    s_tx_error   = 0U;

    memset(s_subscribers, 0, sizeof(s_subscribers));
    (void)prv_subscribe_unlocked(prv_uart_subscriber, ULOG_DEFAULT_LEVEL);

    s_port_inited = 1U;
    return 0;
}

void ulog_set_level(ulog_level_t level)
{
    (void)ulog_subscribe(prv_uart_subscriber, level);
}

uint32_t ulog_get_drop_count(void)
{
    return s_drop_count;
}

void ulog_task_loop(void)
{
    (void)ulog_port_init();

    for (;;)
    {
        uint32_t          head;
        uint32_t          tail;
        uint32_t          avail;
        uint32_t          pos;
        uint32_t          contig;
        uint32_t          chunk;
        uint8_t           tx_locked = 0U;
        HAL_StatusTypeDef hal_ret;

        head  = s_rb_head;
        tail  = s_rb_tail;
        avail = head - tail;

        if (avail == 0U)
        {
            if (s_data_sem != NULL)
            {
                (void)osSemaphoreAcquire(s_data_sem, osWaitForever);
            }
            else
            {
                (void)osDelay(10U);
            }
            continue;
        }

        if (prv_tx_lock(&tx_locked, ULOG_TX_TIMEOUT_MS) == 0U)
        {
            (void)osDelay(1U);
            continue;
        }

        /* 持锁后重新读取，防止刚被 ulog_flush_blocking 刷空 */
        head  = s_rb_head;
        tail  = s_rb_tail;
        avail = head - tail;

        if (avail == 0U)
        {
            prv_tx_unlock(tx_locked);
            continue;
        }

        pos    = tail & ULOG_RINGBUF_MASK;
        contig = ULOG_RINGBUF_SIZE - pos;
        chunk  = avail;

        if (chunk > contig)
        {
            chunk = contig;
        }
        if (chunk > ULOG_TX_CHUNK_MAX)
        {
            chunk = ULOG_TX_CHUNK_MAX;
        }

        /* 清除可能残留的完成信号量并启动中断发送 */
        if (s_tx_done_sem != NULL)
        {
            (void)osSemaphoreAcquire(s_tx_done_sem, 0U);
        }
        s_tx_error = 0U;

        hal_ret = HAL_UART_Transmit_IT(&huart1, &s_ringbuf[pos], (uint16_t)chunk);
        if (hal_ret == HAL_OK)
        {
            if (s_tx_done_sem != NULL)
            {
                if ((osSemaphoreAcquire(s_tx_done_sem, ULOG_TX_TIMEOUT_MS) != osOK) ||
                    (s_tx_error != 0U))
                {
                    (void)HAL_UART_AbortTransmit_IT(&huart1);
                }
            }
            __DMB();
            s_rb_tail = tail + chunk;
        }
        else if (hal_ret == HAL_BUSY)
        {
            /* 串口暂时忙，不推进 tail，短暂让出后重试 */
            prv_tx_unlock(tx_locked);
            (void)osDelay(1U);
            continue;
        }
        else
        {
            (void)HAL_UART_AbortTransmit_IT(&huart1);
            __DMB();
            s_rb_tail = tail + chunk;
        }

        prv_tx_unlock(tx_locked);
    }
}

void ulog_flush_blocking(uint32_t timeout_ms)
{
    uint8_t tx_locked = 0U;

    if (prv_in_isr() != 0U)
    {
        return;
    }

    if (timeout_ms == 0U)
    {
        timeout_ms = ULOG_TX_TIMEOUT_MS;
    }

    if (prv_tx_lock(&tx_locked, timeout_ms) == 0U)
    {
        return;
    }

    /* 若正在进行中断发送，先安全中止使其回到 READY 态 */
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        (void)HAL_UART_AbortTransmit_IT(&huart1);
    }

    for (;;)
    {
        uint32_t head  = s_rb_head;
        uint32_t tail  = s_rb_tail;
        uint32_t avail = head - tail;
        uint32_t pos;
        uint32_t contig;
        uint32_t chunk;

        if (avail == 0U)
        {
            break;
        }

        pos    = tail & ULOG_RINGBUF_MASK;
        contig = ULOG_RINGBUF_SIZE - pos;
        chunk  = (avail > contig) ? contig : avail;

        (void)HAL_UART_Transmit(&huart1, &s_ringbuf[pos], (uint16_t)chunk, timeout_ms);
        __DMB();
        s_rb_tail = tail + chunk;
    }

    prv_tx_unlock(tx_locked);
}

void ulog_uart_tx_cplt_callback(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart->Instance == USART1))
    {
        if (s_tx_done_sem != NULL)
        {
            (void)osSemaphoreRelease(s_tx_done_sem);
        }
    }
}

void ulog_uart_error_callback(UART_HandleTypeDef *huart)
{
    if ((huart != NULL) && (huart->Instance == USART1))
    {
        s_tx_error = 1U;
        if (s_tx_done_sem != NULL)
        {
            (void)osSemaphoreRelease(s_tx_done_sem);
        }
    }
}

#else /* ULOG_ENABLED == 0 */

void ulog_init(void) {}
ulog_err_t ulog_subscribe(ulog_function_t fn, ulog_level_t threshold) { (void)fn; (void)threshold; return ULOG_ERR_NONE; }
ulog_err_t ulog_unsubscribe(ulog_function_t fn) { (void)fn; return ULOG_ERR_NONE; }
const char *ulog_level_name(ulog_level_t severity) { (void)severity; return ""; }
void ulog_message(ulog_level_t severity, const char *fmt, ...) { (void)severity; (void)fmt; }
void ulog_message_ex(ulog_level_t severity, const char *file, int line, const char *fmt, ...) { (void)severity; (void)file; (void)line; (void)fmt; }
void ulog_vmessage(ulog_level_t severity, const char *fmt, va_list ap) { (void)severity; (void)fmt; (void)ap; }
int32_t ulog_port_init(void) { return 0; }
void ulog_task_loop(void) { for (;;) { HAL_Delay(1000U); } }
void ulog_flush_blocking(uint32_t timeout_ms) { (void)timeout_ms; }
void ulog_set_level(ulog_level_t level) { (void)level; }
uint32_t ulog_get_drop_count(void) { return 0U; }
void ulog_uart_tx_cplt_callback(UART_HandleTypeDef *huart) { (void)huart; }
void ulog_uart_error_callback(UART_HandleTypeDef *huart) { (void)huart; }

#endif /* ULOG_ENABLED == 1 */
