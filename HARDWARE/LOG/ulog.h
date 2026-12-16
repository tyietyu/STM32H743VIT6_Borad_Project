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
 * @file    ulog.h
 * @brief   uLog 轻量级嵌入式日志库
 * @note    - 线程安全: 内置 CMSIS-RTOS V2 互斥锁与 ISR 拦截
 *          - 异步发送: 业务任务仅写入 2KB 静态 RingBuffer，由 LOG_Task 经 USART1 IT 刷出
 *          - 零半主机: 仅使用 vsnprintf/snprintf 内存格式化，不依赖 stdio/time.h
 */

#ifndef ULOG_H_
#define ULOG_H_

#include <stdint.h>
#include <stdarg.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= 编译与参数配置 ============================= */

/* 日志总开关: 1 启用，0 关闭（可在编译选项中通过 -DULOG_ENABLED=0 覆盖） */
#ifndef ULOG_ENABLED
#define ULOG_ENABLED                1
#endif

/* 最大并发订阅者数量（默认含 USART1 控制台，可追加 SD 卡 / Flash 后端） */
#ifndef ULOG_MAX_SUBSCRIBERS
#define ULOG_MAX_SUBSCRIBERS        6
#endif

/* 单条日志正文最大格式化长度 (Bytes) */
#ifndef ULOG_MAX_MESSAGE_LENGTH
#define ULOG_MAX_MESSAGE_LENGTH     160
#endif

/* STM32 串口异步发送配置 */
#ifndef ULOG_RINGBUF_SIZE
#define ULOG_RINGBUF_SIZE           2048U   /* 必须为 2 的幂 */
#endif

#ifndef ULOG_TX_CHUNK_MAX
#define ULOG_TX_CHUNK_MAX           256U    /* 单次 HAL_UART_Transmit_IT 最大字节数 */
#endif

#ifndef ULOG_LINE_BUF_SIZE
#define ULOG_LINE_BUF_SIZE          224U    /* 单行完整输出缓冲 (时间戳 + 级别 + 正文 + CRLF) */
#endif

#ifndef ULOG_MUTEX_TIMEOUT_MS
#define ULOG_MUTEX_TIMEOUT_MS       50U     /* 业务任务抢占日志锁超时 (ms) */
#endif

#ifndef ULOG_TX_TIMEOUT_MS
#define ULOG_TX_TIMEOUT_MS          100U    /* 单块 UART IT 发送完成超时 (ms) */
#endif

#ifndef ULOG_DEFAULT_LEVEL
#define ULOG_DEFAULT_LEVEL          ULOG_DEBUG_LEVEL
#endif

/* 1: 日志前缀附加裁剪后的短文件名与行号 [freertos.c:306] */
#ifndef ULOG_SHOW_FILE_LINE
#define ULOG_SHOW_FILE_LINE         0
#endif

/* 1: 启用 ANSI 分级着色输出（适配支持 VT100 的串口终端） */
#ifndef ULOG_USE_COLOR
#define ULOG_USE_COLOR              0
#endif

/* ============================= 类型定义 ============================= */

typedef enum {
    ULOG_TRACE_LEVEL = 100,
    ULOG_DEBUG_LEVEL,
    ULOG_INFO_LEVEL,
    ULOG_WARNING_LEVEL,
    ULOG_ERROR_LEVEL,
    ULOG_CRITICAL_LEVEL,
    ULOG_ALWAYS_LEVEL
} ulog_level_t;

typedef enum {
    ULOG_ERR_NONE = 0,
    ULOG_ERR_SUBSCRIBERS_EXCEEDED,
    ULOG_ERR_NOT_SUBSCRIBED,
} ulog_err_t;

/**
 * @brief uLog 订阅者回调原型
 */
typedef void (*ulog_function_t)(ulog_level_t severity, char *msg);

/* ============================= 日志调用宏 ============================= */

#if (ULOG_ENABLED == 1)
  #define ULOG_INIT()               ulog_init()
  #define ULOG_SUBSCRIBE(a, b)      ulog_subscribe((a), (b))
  #define ULOG_UNSUBSCRIBE(a)       ulog_unsubscribe((a))
  #define ULOG_LEVEL_NAME(a)        ulog_level_name((a))

  #if (ULOG_SHOW_FILE_LINE == 1)
    #define ULOG(s, ...)            ulog_message_ex((s), __FILE__, __LINE__, __VA_ARGS__)
    #define ULOG_TRACE(...)         ulog_message_ex(ULOG_TRACE_LEVEL,    __FILE__, __LINE__, __VA_ARGS__)
    #define ULOG_DEBUG(...)         ulog_message_ex(ULOG_DEBUG_LEVEL,    __FILE__, __LINE__, __VA_ARGS__)
    #define ULOG_INFO(...)          ulog_message_ex(ULOG_INFO_LEVEL,     __FILE__, __LINE__, __VA_ARGS__)
    #define ULOG_WARNING(...)       ulog_message_ex(ULOG_WARNING_LEVEL,  __FILE__, __LINE__, __VA_ARGS__)
    #define ULOG_ERROR(...)         ulog_message_ex(ULOG_ERROR_LEVEL,    __FILE__, __LINE__, __VA_ARGS__)
    #define ULOG_CRITICAL(...)      ulog_message_ex(ULOG_CRITICAL_LEVEL, __FILE__, __LINE__, __VA_ARGS__)
    #define ULOG_ALWAYS(...)        ulog_message_ex(ULOG_ALWAYS_LEVEL,   __FILE__, __LINE__, __VA_ARGS__)
  #else
    #define ULOG(...)               ulog_message(__VA_ARGS__)
    #define ULOG_TRACE(...)         ulog_message(ULOG_TRACE_LEVEL,    __VA_ARGS__)
    #define ULOG_DEBUG(...)         ulog_message(ULOG_DEBUG_LEVEL,    __VA_ARGS__)
    #define ULOG_INFO(...)          ulog_message(ULOG_INFO_LEVEL,     __VA_ARGS__)
    #define ULOG_WARNING(...)       ulog_message(ULOG_WARNING_LEVEL,  __VA_ARGS__)
    #define ULOG_ERROR(...)         ulog_message(ULOG_ERROR_LEVEL,    __VA_ARGS__)
    #define ULOG_CRITICAL(...)      ulog_message(ULOG_CRITICAL_LEVEL, __VA_ARGS__)
    #define ULOG_ALWAYS(...)        ulog_message(ULOG_ALWAYS_LEVEL,   __VA_ARGS__)
  #endif
#else
  #define ULOG_INIT()               do {} while (0)
  #define ULOG_SUBSCRIBE(a, b)      do { (void)(a); (void)(b); } while (0)
  #define ULOG_UNSUBSCRIBE(a)       do { (void)(a); } while (0)
  #define ULOG_LEVEL_NAME(a)        ""
  #define ULOG(...)                 do {} while (0)
  #define ULOG_TRACE(...)           do {} while (0)
  #define ULOG_DEBUG(...)           do {} while (0)
  #define ULOG_INFO(...)            do {} while (0)
  #define ULOG_WARNING(...)         do {} while (0)
  #define ULOG_ERROR(...)           do {} while (0)
  #define ULOG_CRITICAL(...)        do {} while (0)
  #define ULOG_ALWAYS(...)          do {} while (0)
#endif

/* ============================= 原生核心接口 ============================= */

void ulog_init(void);
ulog_err_t ulog_subscribe(ulog_function_t fn, ulog_level_t threshold);
ulog_err_t ulog_unsubscribe(ulog_function_t fn);
const char *ulog_level_name(ulog_level_t level);
void ulog_message(ulog_level_t severity, const char *fmt, ...);
void ulog_message_ex(ulog_level_t severity, const char *file, int line, const char *fmt, ...);
void ulog_vmessage(ulog_level_t severity, const char *fmt, va_list ap);

/* ============================= STM32 平台适配接口 ============================= */

/**
 * @brief  幂等初始化 STM32 异步日志系统（创建互斥锁/信号量、初始化 RingBuffer 并订阅 USART1）
 * @note   建议在 MX_FREERTOS_Init() 中调用，确保所有高优先级任务启动前已就绪
 * @retval 0 成功，负值表示内核对象创建失败
 */
int32_t ulog_port_init(void);

/**
 * @brief  LOG_Task 消费主循环（从 RingBuffer 取出连续段并经 USART1 中断异步发送）
 */
void ulog_task_loop(void);

/**
 * @brief  将 RingBuffer 中积压日志阻塞刷出至 USART1（适用于严重故障或复位前）
 * @param  timeout_ms 单次 HAL_UART_Transmit 超时时间 (ms)，传 0 使用默认值
 */
void ulog_flush_blocking(uint32_t timeout_ms);

/**
 * @brief  动态调整默认 USART1 后端的输出日志级别
 * @param  level 新日志阈值
 */
void ulog_set_level(ulog_level_t level);

/**
 * @brief  获取累计丢弃日志计数（缓冲满、等锁超时或 ISR 误调）
 * @retval 丢包计数
 */
uint32_t ulog_get_drop_count(void);

/**
 * @brief  USART1 发送完成中断回调派发钩子（在 usart.c 的 HAL_UART_TxCpltCallback 中调用）
 */
void ulog_uart_tx_cplt_callback(UART_HandleTypeDef *huart);

/**
 * @brief  USART1 错误中断回调派发钩子（在 usart.c 的 HAL_UART_ErrorCallback 中调用）
 */
void ulog_uart_error_callback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* ULOG_H_ */
