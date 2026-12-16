/**
 * @file    led.c
 * @brief   板载 LED 非阻塞闪烁与开关控制实现
 */

#include "led.h"

#define LED_COUNT   2U

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint32_t      last_tick;
} led_ctrl_t;

static led_ctrl_t s_leds[LED_COUNT] = {
    { LED1_GPIO_Port, LED1_Pin, 0U },
    { LED2_GPIO_Port, LED2_Pin, 0U },
};

static void prv_led_set_one(uint8_t idx, uint8_t on, uint32_t now)
{
    /* 低电平点亮 */
    GPIO_PinState state = (on != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;

    HAL_GPIO_WritePin(s_leds[idx].port, s_leds[idx].pin, state);
    s_leds[idx].last_tick = now;
}

static void prv_led_blink_one(uint8_t idx, uint32_t interval_ms, uint32_t now)
{
    if ((uint32_t)(now - s_leds[idx].last_tick) >= interval_ms)
    {
        HAL_GPIO_TogglePin(s_leds[idx].port, s_leds[idx].pin);
        s_leds[idx].last_tick = now;
    }
}

void LED_Set(led_type_t led, uint8_t on)
{
    uint32_t now = HAL_GetTick();

    if (led == LED_ALL)
    {
        uint8_t i;
        for (i = 0U; i < LED_COUNT; i++)
        {
            prv_led_set_one(i, on, now);
        }
    }
    else if ((uint32_t)led < LED_COUNT)
    {
        prv_led_set_one((uint8_t)led, on, now);
    }
}

void LED_Blink(led_type_t led, uint32_t interval_ms)
{
    uint32_t now;

    if (interval_ms == 0U)
    {
        LED_Set(led, 0U);
        return;
    }

    now = HAL_GetTick();

    if (led == LED_ALL)
    {
        uint8_t i;
        for (i = 0U; i < LED_COUNT; i++)
        {
            prv_led_blink_one(i, interval_ms, now);
        }
    }
    else if ((uint32_t)led < LED_COUNT)
    {
        prv_led_blink_one((uint8_t)led, interval_ms, now);
    }
}
