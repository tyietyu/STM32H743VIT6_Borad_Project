/**
 * @file    led.h
 * @brief   板载 LED 驱动应用接口
 * @note    对应原理图 Page 1:
 *          - LED1: PE9  (低电平点亮)
 *          - LED2: PE10 (低电平点亮)
 *          - LED3: 电源指示灯 (不可控)
 */

#ifndef LED_H
#define LED_H

#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    LED_1 = 0,      /* PE9  */
    LED_2,          /* PE10 */
    LED_ALL,        /* 同时控制 LED1 与 LED2 */
} led_type_t;

/**
 * @brief  设置指定 LED 常亮或常灭
 * @param  led LED 类型 (LED_1 / LED_2 / LED_ALL)
 * @param  on  1 点亮，0 熄灭
 */
void LED_Set(led_type_t led, uint8_t on);

/**
 * @brief  非阻塞控制指定 LED 按给定间隔闪烁
 * @note   需在任务循环中周期调用（如 10ms 周期），内部基于 HAL_GetTick() 判断间隔
 * @param  led         LED 类型 (LED_1 / LED_2 / LED_ALL)
 * @param  interval_ms 翻转间隔 (ms): >0 按该间隔翻转；0 停止闪烁并熄灭
 */
void LED_Blink(led_type_t led, uint32_t interval_ms);

#ifdef __cplusplus
}
#endif

#endif /* LED_H */
