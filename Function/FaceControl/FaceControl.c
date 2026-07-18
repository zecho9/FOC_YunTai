#include "FaceControl.h"

#include "MotionControl.h"
#include "usart.h"

#include <stdio.h>

#define FACE_FRAME_MAX_LEN       96U
#define FACE_USART2_QUEUE_SIZE   128U
#define FACE_COORD_TIMEOUT_MS    800U
#define FACE_TRACK_REFRESH_MS    120U

static int16_t face_x = 0;
static int16_t face_y = 0;
static uint8_t face_coord_valid = 0U;
static uint8_t face_tracking_enabled = 0U;
static uint32_t face_uart4_rx_count = 0U;
static uint32_t face_last_coord_tick = 0U;

static char face_coord_frame[FACE_FRAME_MAX_LEN];
static uint8_t face_coord_len = 0U;
static uint8_t face_coord_receiving = 0U;

static uint8_t usart2_to_usart1_queue[FACE_USART2_QUEUE_SIZE];
static volatile uint16_t usart2_queue_head = 0U;
static volatile uint16_t usart2_queue_tail = 0U;

/**
  * @brief  将 USART2 收到的命令字节压入转发队列。
  * @param  byte USART2 收到的字节。
  * @retval 无。
  */
static void FaceControl_QueueUsart2Byte(uint8_t byte)
{
    uint16_t next_head = (uint16_t)((usart2_queue_head + 1U) % FACE_USART2_QUEUE_SIZE);

    if (next_head == usart2_queue_tail) {
        return;
    }

    usart2_to_usart1_queue[usart2_queue_head] = byte;
    usart2_queue_head = next_head;
}

/**
  * @brief  从 USART2 转发队列取出一个字节。
  * @param  byte 输出字节指针。
  * @retval 1 表示取到数据，0 表示队列为空。
  */
static uint8_t FaceControl_DequeueUsart2Byte(uint8_t *byte)
{
    if ((byte == NULL) || (usart2_queue_tail == usart2_queue_head)) {
        return 0U;
    }

    *byte = usart2_to_usart1_queue[usart2_queue_tail];
    usart2_queue_tail = (uint16_t)((usart2_queue_tail + 1U) % FACE_USART2_QUEUE_SIZE);
    return 1U;
}

/**
  * @brief  解析 @X:xx,Y:xx@ 坐标帧。
  * @param  frame 坐标帧字符串。
  * @retval 无。
  */
static void FaceControl_ParseCoordFrame(const char *frame)
{
    int x;
    int y;

    if (frame == NULL) {
        return;
    }

    if (sscanf(frame, "@X:%d,Y:%d@", &x, &y) == 2) {
        face_x = (int16_t)x;
        face_y = (int16_t)y;
        face_coord_valid = 1U;
        face_last_coord_tick = HAL_GetTick();
    }
}

/**
  * @brief  初始化人脸串口桥接和坐标显示模块。
  * @retval 无。
  */
void FaceControl_Init(void)
{
    face_x = 0;
    face_y = 0;
    face_coord_valid = 0U;
    face_tracking_enabled = 0U;
    face_uart4_rx_count = 0U;
    face_last_coord_tick = 0U;
    face_coord_len = 0U;
    face_coord_receiving = 0U;
    usart2_queue_head = 0U;
    usart2_queue_tail = 0U;
}

/**
  * @brief  人脸串口桥接和 LCD 显示周期任务。
  * @note   在主循环中调用，用于 USART2->UART4 转发、UART4->USART2 人脸信息转发和 LCD 刷新。
  * @retval 无。
  */
void FaceControl_Task(void)
{
    static uint32_t last_track_tick = 0U;
    uint8_t byte;
    uint8_t forward_count = 0U;
    uint32_t now = HAL_GetTick();

    while ((forward_count < 16U) && (FaceControl_DequeueUsart2Byte(&byte) != 0U)) {
        (void)HAL_UART_Transmit(&huart1, &byte, 1U, 5U);
        forward_count++;
    }

    if ((face_coord_valid != 0U) && ((now - face_last_coord_tick) > FACE_COORD_TIMEOUT_MS)) {
        face_coord_valid = 0U;
    }

    if ((face_tracking_enabled != 0U) &&
        (face_coord_valid != 0U) &&
        ((now - last_track_tick) >= FACE_TRACK_REFRESH_MS)) {
        last_track_tick = now;
        (void)MotionControl_TrackFaceOffset(face_x, face_y);
    }

}

/**
  * @brief  将 UART4 收到的 K230 单字节数据推入解析器。
  * @param  byte UART4 接收到的字节。
  * @retval 无。
  */
void FaceControl_PushUart4Byte(uint8_t byte)
{
    face_uart4_rx_count++;

    if ((byte == '@') && (face_coord_receiving == 0U)) {
        face_coord_receiving = 1U;
        face_coord_len = 0U;
        face_coord_frame[face_coord_len++] = (char)byte;
        face_coord_frame[face_coord_len] = '\0';
        return;
    }

    if (face_coord_receiving != 0U) {
        if (face_coord_len >= (FACE_FRAME_MAX_LEN - 1U)) {
            face_coord_receiving = 0U;
            face_coord_len = 0U;
            return;
        }

        face_coord_frame[face_coord_len++] = (char)byte;
        face_coord_frame[face_coord_len] = '\0';

        if (byte == '@' && face_coord_len > 1U) {
            FaceControl_ParseCoordFrame(face_coord_frame);
            face_coord_receiving = 0U;
            face_coord_len = 0U;
        }
    }

}

/**
  * @brief  将 USART2 收到的单字节命令推入 UART4 转发队列。
  * @param  byte USART2 接收到的字节。
  * @retval 无。
  */
void FaceControl_PushUsart2Byte(uint8_t byte)
{
    FaceControl_QueueUsart2Byte(byte);
}

void FaceControl_SetTrackingEnabled(uint8_t enabled)
{
    face_tracking_enabled = (enabled != 0U) ? 1U : 0U;
}

uint8_t FaceControl_IsTrackingEnabled(void)
{
    return face_tracking_enabled;
}
