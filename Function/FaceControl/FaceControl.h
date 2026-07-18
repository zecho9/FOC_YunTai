#ifndef __FACE_CONTROL_H
#define __FACE_CONTROL_H

#include "main.h"

void FaceControl_Init(void);
void FaceControl_Task(void);
void FaceControl_PushUart4Byte(uint8_t byte);
void FaceControl_PushUsart2Byte(uint8_t byte);
void FaceControl_SetTrackingEnabled(uint8_t enabled);
uint8_t FaceControl_IsTrackingEnabled(void);

#endif
