#ifndef __USART_DATA_H
#define __USART_DATA_H

#include "main.h"

typedef struct {
    uint8_t motor_id;
    int16_t speed_rpm;
    int32_t position_0p1deg;
} Usart_MotorCommand;

void Usart_Data_PushByte(uint8_t byte);
uint8_t Usart_Data_TryParseMotorCommand(Usart_MotorCommand *cmd);

#endif
