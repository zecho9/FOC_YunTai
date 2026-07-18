#include "LED.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} LED_GPIO;

static const LED_GPIO led_gpio[] = {
    {LED1_GPIO_Port, LED1_Pin},
    {LED2_GPIO_Port, LED2_Pin},
    {LED3_GPIO_Port, LED3_Pin},
    {LED4_GPIO_Port, LED4_Pin},
};

#define LED_ACTIVE_LEVEL GPIO_PIN_SET
#define LED_INACTIVE_LEVEL GPIO_PIN_RESET

static void LED_WriteOne(LED_ID led, GPIO_PinState state)
{
    if (led < LED_ID_ALL) {
        HAL_GPIO_WritePin(led_gpio[led].port, led_gpio[led].pin, state);
    }
}

void LED_Init(void)
{
    LED_Off(LED_ID_ALL);
}

void LED_On(LED_ID led)
{
    if (led == LED_ID_ALL) {
        for (uint8_t i = 0; i < LED_ID_ALL; i++) {
            LED_WriteOne((LED_ID)i, LED_ACTIVE_LEVEL);
        }
    } else {
        LED_WriteOne(led, LED_ACTIVE_LEVEL);
    }
}

void LED_Off(LED_ID led)
{
    if (led == LED_ID_ALL) {
        for (uint8_t i = 0; i < LED_ID_ALL; i++) {
            LED_WriteOne((LED_ID)i, LED_INACTIVE_LEVEL);
        }
    } else {
        LED_WriteOne(led, LED_INACTIVE_LEVEL);
    }
}

void LED_Toggle(LED_ID led)
{
    if (led == LED_ID_ALL) {
        for (uint8_t i = 0; i < LED_ID_ALL; i++) {
            HAL_GPIO_TogglePin(led_gpio[i].port, led_gpio[i].pin);
        }
    } else if (led < LED_ID_ALL) {
        HAL_GPIO_TogglePin(led_gpio[led].port, led_gpio[led].pin);
    }
}

void LED_Set(LED_ID led, uint8_t state)
{
    if (state) {
        LED_On(led);
    } else {
        LED_Off(led);
    }
}
