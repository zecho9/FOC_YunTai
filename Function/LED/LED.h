#ifndef __LED_H
#define __LED_H

#include "main.h"

typedef enum {
    LED_ID_1 = 0,
    LED_ID_2,
    LED_ID_3,
    LED_ID_4,
    LED_ID_ALL
} LED_ID;

void LED_Init(void);
void LED_On(LED_ID led);
void LED_Off(LED_ID led);
void LED_Toggle(LED_ID led);
void LED_Set(LED_ID led, uint8_t state);

#endif
