#ifndef __SPEED_LOOP_H
#define __SPEED_LOOP_H

#include "main.h"

#define SPEED_LOOP_DEFAULT_TIMEOUT_MS 20U

typedef enum {
    SPEED_LOOP_MOTOR_1 = 1,
    SPEED_LOOP_MOTOR_2 = 2
} SpeedLoop_Motor;

typedef struct {
    uint8_t motor1_id;
    uint8_t motor2_id;
    int16_t motor1_speed_rpm;
    int16_t motor2_speed_rpm;
} SpeedLoop_HandleTypeDef;

void SpeedLoop_Init(SpeedLoop_HandleTypeDef *loop, uint8_t motor1_id, uint8_t motor2_id);
void SpeedLoop_SetSpeed(SpeedLoop_HandleTypeDef *loop, int16_t motor1_rpm, int16_t motor2_rpm);
void SpeedLoop_SetMotorSpeed(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor, int16_t speed_rpm);
HAL_StatusTypeDef SpeedLoop_Start(SpeedLoop_HandleTypeDef *loop);
HAL_StatusTypeDef SpeedLoop_StartMotor(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor);
HAL_StatusTypeDef SpeedLoop_Disable(SpeedLoop_HandleTypeDef *loop);
HAL_StatusTypeDef SpeedLoop_DisableMotor(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor);
HAL_StatusTypeDef SpeedLoop_Update(SpeedLoop_HandleTypeDef *loop);
HAL_StatusTypeDef SpeedLoop_UpdateMotor(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor);
HAL_StatusTypeDef SpeedLoop_RequestFeedback(SpeedLoop_HandleTypeDef *loop);
HAL_StatusTypeDef SpeedLoop_RequestMotorFeedback(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor);

#endif
