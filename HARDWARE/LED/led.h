#ifndef LED_H
#define LED_H

#include "main.h"

typedef struct
{
    GPIO_TypeDef* port;
    uint16_t pin;
    uint32_t timing;
} led_t;

void LED_Blink_Timing(led_t led, uint32_t timing);
#endif // LED_H
