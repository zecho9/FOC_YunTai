#ifndef __POSITION_LOOP_H
#define __POSITION_LOOP_H

#include "main.h"

#define POSITION_LOOP_DEFAULT_TIMEOUT_MS 20U

typedef enum {
    POSITION_LOOP_MOTOR_1 = 1,
    POSITION_LOOP_MOTOR_2 = 2
} PositionLoop_Motor;

typedef enum {
    POSITION_LOOP_MODE_MULTI_T = 1,
    POSITION_LOOP_MODE_SINGLE_T = 2,
    POSITION_LOOP_MODE_MULTI_DIRECT = 3,
    POSITION_LOOP_MODE_SINGLE_DIRECT = 4
} PositionLoop_Mode;

typedef struct {
    uint8_t motor1_id;
    uint8_t motor2_id;
    PositionLoop_Mode mode;
    int16_t motor1_speed_rpm;
    int16_t motor2_speed_rpm;
    int32_t motor1_target_position;
    int32_t motor2_target_position;
} PositionLoop_HandleTypeDef;

void PositionLoop_Init(PositionLoop_HandleTypeDef *loop, uint8_t motor1_id, uint8_t motor2_id, PositionLoop_Mode mode);
void PositionLoop_SetSpeed(PositionLoop_HandleTypeDef *loop, int16_t motor1_rpm, int16_t motor2_rpm);
void PositionLoop_SetMotorSpeed(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor, int16_t speed_rpm);
void PositionLoop_SetTarget(PositionLoop_HandleTypeDef *loop, int32_t motor1_position, int32_t motor2_position);
void PositionLoop_SetMotorTarget(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor, int32_t target_position);
HAL_StatusTypeDef PositionLoop_Start(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_StartFast(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_StartDisabled(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_StartMotor(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor);
HAL_StatusTypeDef PositionLoop_Disable(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_DisableMotor(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor);
HAL_StatusTypeDef PositionLoop_UpdateSpeed(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_UpdateMotorSpeed(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor);
HAL_StatusTypeDef PositionLoop_Update(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_UpdateMotor(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor);
HAL_StatusTypeDef PositionLoop_RequestFeedback(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_RequestMotorFeedback(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor);
HAL_StatusTypeDef PositionLoop_RequestSpeedFeedback(PositionLoop_HandleTypeDef *loop);
HAL_StatusTypeDef PositionLoop_RequestMotorSpeedFeedback(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor);

#endif
