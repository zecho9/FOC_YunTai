#ifndef __MOTION_CONTROL_H
#define __MOTION_CONTROL_H

#include "main.h"

#define MOTION_CONTROL_POWERON_SPEED_RPM          50
#define MOTION_CONTROL_MOTOR1_POWERON_POS_0P1DEG  900
#define MOTION_CONTROL_MOTOR2_POWERON_POS_0P1DEG -900
#define MOTION_CONTROL_FACE_TRACK_SPEED_RPM       160
#define MOTION_CONTROL_FACE_YAW_SPEED_RPM         80

void MotionControl_Init(void);
void MotionControl_Task(void);
void MotionControl_DisplayTask(void);
void MotionControl_PushFeedbackByte(uint8_t byte);
HAL_StatusTypeDef MotionControl_TrackFaceOffset(int16_t face_x, int16_t face_y);
HAL_StatusTypeDef MotionControl_DisableAll(void);
HAL_StatusTypeDef MotionControl_DisableMotor(uint8_t motor_id);
HAL_StatusTypeDef MotionControl_EnableAll(void);
void MotionControl_GotoInitPosition(void);
void MotionControl_RecordInitPosition(void);
HAL_StatusTypeDef MotionControl_StopNow(void);

#endif
