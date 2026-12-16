/**
 * @file    key.h
 * @brief   板载按键 multi_button 应用封装接口
 * @note    对应原理图 Page 2 (按键):
 *          - KEY1: PE3 (对地轻触开关，低电平有效，已启用内部上拉)
 *          - KEY2: PE4 (对地轻触开关，低电平有效，已启用内部上拉)
 */

#ifndef KEY_H
#define KEY_H

#include <stdint.h>
#include "multi_button.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 按键扫描周期 (ms)，严格与 multi_button.h 的 TICKS_INTERVAL 保持一致 */
#define KEY_SCAN_PERIOD_MS      TICKS_INTERVAL

typedef enum
{
    KEY_1 = 0,              /* PE3，低电平有效 */
    KEY_2,                  /* PE4，低电平有效 */
    KEY_MAX
} key_id_t;

typedef enum
{
    KEY_EVENT_PRESS_DOWN       = BTN_PRESS_DOWN,        /* 按下（消抖 15ms 后） */
    KEY_EVENT_PRESS_UP         = BTN_PRESS_UP,          /* 松开 */
    KEY_EVENT_PRESS_REPEAT     = BTN_PRESS_REPEAT,      /* 连击触发（repeat >= 2） */
    KEY_EVENT_SINGLE_CLICK     = BTN_SINGLE_CLICK,      /* 单击确认（释放后约 305ms） */
    KEY_EVENT_DOUBLE_CLICK     = BTN_DOUBLE_CLICK,      /* 双击确认 */
    KEY_EVENT_LONG_PRESS_START = BTN_LONG_PRESS_START,  /* 长按触发（持续约 1005ms） */
    KEY_EVENT_LONG_PRESS_HOLD  = BTN_LONG_PRESS_HOLD,   /* 长按保持（每 5ms 触发一次） */
    KEY_EVENT_COUNT            = BTN_EVENT_COUNT,
    KEY_EVENT_NONE             = BTN_NONE_PRESS
} key_event_t;

typedef enum
{
    KEY_OK = 0,
    KEY_ERR_PARAM,          /* 参数非法（按键 ID 或事件越界） */
    KEY_ERR_NOT_INIT,       /* 模块未初始化 */
    KEY_ERR_ISR             /* 禁止在中断上下文调用 */
} key_status_t;

/**
 * @brief  按键事件回调函数原型
 * @note   在 LED_KEY_Task 任务上下文执行，回调内禁止长时间阻塞；
 *         耗时操作请通过队列或事件标志异步投递给目标业务任务。
 */
typedef void (*key_callback_t)(key_id_t key, key_event_t event, void *user_data);

/**
 * @brief  初始化板载按键硬件与 multi_button 实例（幂等安全）
 * @note   内部强制配置 PE3/PE4 为内部上拉输入，防止无外部上拉导致浮空误触发；
 *         兼容调度器启动前（MX_FREERTOS_Init）与任务内调用。
 */
key_status_t KEY_Init(void);

/**
 * @brief  反初始化按键模块，停止扫描并清空已注册回调
 */
void KEY_DeInit(void);

/**
 * @brief  周期性推进 multi_button 状态机并分发按键事件
 * @note   须在 LED_KEY_Task 中严格按 KEY_SCAN_PERIOD_MS (5ms) 固定周期调用
 */
void KEY_Process(void);

/**
 * @brief  为指定按键的指定事件注册独立回调与上下文（线程安全）
 * @note   同一按键的不同事件各自独立保存 user_data，互不覆盖；
 *         传入 cb == NULL 等效于注销该事件回调。
 */
key_status_t KEY_RegisterCallback(key_id_t key, key_event_t event, key_callback_t cb, void *user_data);

/**
 * @brief  注销指定按键指定事件的回调（线程安全）
 */
key_status_t KEY_UnregisterCallback(key_id_t key, key_event_t event);

/**
 * @brief  查询指定按键消抖后的当前按压状态
 * @retval 1: 已按下，0: 未按下（或未初始化/参数非法）
 */
uint8_t KEY_IsPressed(key_id_t key);

/**
 * @brief  直接读取按键原始 GPIO 电平并按有效电平归一
 * @note   适用于上电早期（KEY_Process 尚未运行前）检测开机按住状态
 * @retval 1: 物理有效按下，0: 松开或参数非法
 */
uint8_t KEY_ReadRawActive(key_id_t key);

/**
 * @brief  获取指定按键当前连击次数（可在 KEY_EVENT_PRESS_REPEAT 回调内读取）
 */
uint8_t KEY_GetRepeatCount(key_id_t key);

/**
 * @brief  请求将指定按键状态机复位至 IDLE（延迟至下次 KEY_Process 安全生效）
 */
key_status_t KEY_Reset(key_id_t key);

/**
 * @brief  获取按键名称字符串（"KEY1" / "KEY2" / "UNKNOWN"）
 */
const char *KEY_GetName(key_id_t key);

/**
 * @brief  获取按键事件名称字符串（用于日志输出）
 */
const char *KEY_GetEventName(key_event_t event);

#ifdef __cplusplus
}
#endif

#endif /* KEY_H */
