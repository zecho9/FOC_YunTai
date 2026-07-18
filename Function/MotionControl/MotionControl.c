#include "MotionControl.h"

#include "FaceControl.h"
#include "KEY.h"
#include "lcd.h"
#include "lcd_init.h"
#include "PositionLoop.h"
#include "Usart_Data.h"
#include "usart.h"

#include <stdio.h>

#define MOTION_CONTROL_FACE_DEAD_ZONE             20
#define MOTION_CONTROL_FACE_X_STEP_DIVISOR        3
#define MOTION_CONTROL_FACE_Y_STEP_DIVISOR        4
#define MOTION_CONTROL_FACE_MIN_STEP_0P1DEG       5
#define MOTION_CONTROL_MOTOR2_FACE_MIN_0P1DEG    -900
#define MOTION_CONTROL_MOTOR2_FACE_MAX_0P1DEG     300
#define MOTION_CONTROL_POINT_COUNT                  5U
#define MOTION_CONTROL_SEQUENCE_POINT_COUNT         4U
#define MOTION_CONTROL_SEQUENCE_SPEED_RPM          20
#define MOTION_CONTROL_SEQUENCE_TOLERANCE_0P1DEG   20
#define MOTION_CONTROL_SEQUENCE_SETTLE_MS         300U
#define MOTION_CONTROL_SEQUENCE_MIN_MOVE_MS       1500U
#define MOTION_CONTROL_SEQUENCE_MAX_MOVE_MS      12000U
#define MOTION_CONTROL_SEQUENCE_EXTRA_MOVE_MS     1000U
#define MOTION_CONTROL_FEEDBACK_FRAME_HEAD          0x7AU
#define MOTION_CONTROL_FEEDBACK_FRAME_TAIL          0x7BU
#define MOTION_CONTROL_FEEDBACK_FRAME_LEN              9U

static PositionLoop_HandleTypeDef motion_pos_loop;
static uint8_t motion_motor_started[2] = {0U, 0U};
static int32_t motion_actual_position_0p1deg[2] = {0, 0};
static int32_t motion_init_position_0p1deg[2] = {
    MOTION_CONTROL_MOTOR1_POWERON_POS_0P1DEG,
    MOTION_CONTROL_MOTOR2_POWERON_POS_0P1DEG
};
static int32_t motion_recorded_points_0p1deg[MOTION_CONTROL_POINT_COUNT][2];
static uint8_t motion_recorded_point_count = 0U;
static uint8_t motion_recorded_points_dirty = 1U;
static uint8_t motion_sequence_active = 0U;
static uint8_t motion_sequence_target_index = 0U;
static uint32_t motion_sequence_arrival_tick = 0U;
static uint32_t motion_sequence_move_start_tick = 0U;
static uint32_t motion_sequence_move_timeout_ms = 0U;
static uint8_t motion_feedback_frame[MOTION_CONTROL_FEEDBACK_FRAME_LEN];
static uint8_t motion_feedback_len = 0;
static uint8_t motion_feedback_receiving = 0;

/**
  * @brief  将电机 ID 转换为位置环电机枚举。
  * @param  motor_id 电机 ID，目前支持 1 和 2。
  * @retval 位置环电机枚举，非法 ID 默认返回电机 1。
  */
static PositionLoop_Motor MotionControl_ToPositionMotor(uint8_t motor_id)
{
    return (motor_id == 2U) ? POSITION_LOOP_MOTOR_2 : POSITION_LOOP_MOTOR_1;
}

/**
  * @brief  获取电机启动状态数组下标。
  * @param  motor_id 电机 ID，目前支持 1 和 2。
  * @retval 数组下标，非法 ID 默认返回 0。
  */
static uint8_t MotionControl_ToMotorIndex(uint8_t motor_id)
{
    return (motor_id == 2U) ? 1U : 0U;
}

static int32_t MotionControl_Clamp(int32_t value, int32_t min_value, int32_t max_value)
{
    if (value < min_value) {
        return min_value;
    }

    if (value > max_value) {
        return max_value;
    }

    return value;
}

static int32_t MotionControl_FaceStepFromError(int16_t error, int16_t divisor)
{
    int32_t step;

    if ((error >= -MOTION_CONTROL_FACE_DEAD_ZONE) &&
        (error <= MOTION_CONTROL_FACE_DEAD_ZONE)) {
        return 0;
    }

    step = (int32_t)error / divisor;
    if (step == 0) {
        step = (error > 0) ? MOTION_CONTROL_FACE_MIN_STEP_0P1DEG :
                             -MOTION_CONTROL_FACE_MIN_STEP_0P1DEG;
    }

    return step;
}

/**
  * @brief  计算 F32C 电机反馈帧异或校验值。
  * @param  data 参与校验的数据缓冲区。
  * @param  len 参与校验的字节数。
  * @retval 异或校验值。
  */
static uint8_t MotionControl_Bcc(const uint8_t *data, uint8_t len)
{
    uint8_t sum = 0;

    for (uint8_t i = 0; i < len; i++) {
        sum ^= data[i];
    }

    return sum;
}

/**
  * @brief  解析一帧电机反馈数据并更新实际值缓存。
  * @note   类型 0x00 表示速度，类型 0x01 表示位置。
  * @param  frame 电机反馈帧。
  * @param  len 反馈帧长度。
  * @retval 无。
  */
static void MotionControl_ParseFeedbackFrame(const uint8_t *frame, uint8_t len)
{
    uint8_t motor_id;
    uint8_t data_type;
    uint8_t motor_index;
    int32_t value;

    if ((frame == NULL) || (len != MOTION_CONTROL_FEEDBACK_FRAME_LEN)) {
        return;
    }

    if ((frame[0] != MOTION_CONTROL_FEEDBACK_FRAME_HEAD) ||
        (frame[MOTION_CONTROL_FEEDBACK_FRAME_LEN - 1U] != MOTION_CONTROL_FEEDBACK_FRAME_TAIL)) {
        return;
    }

    if (frame[7] != MotionControl_Bcc(frame, 7U)) {
        return;
    }

    motor_id = frame[1];
    data_type = frame[2];
    if ((motor_id != 1U) && (motor_id != 2U)) {
        return;
    }

    motor_index = MotionControl_ToMotorIndex(motor_id);
    value = (int32_t)(((uint32_t)frame[3] << 24) |
                      ((uint32_t)frame[4] << 16) |
                      ((uint32_t)frame[5] << 8) |
                      ((uint32_t)frame[6]));

    if (data_type == 0x01U) {
        motion_actual_position_0p1deg[motor_index] = value;
    }
}

/**
  * @brief  请求电机反馈实际速度和实际位置。
  * @note   周期调用，避免 LCD 上的实际值长期不更新。
  * @retval 无。
  */
static void MotionControl_RequestFeedbackTask(void)
{
    static uint32_t last_request_tick = 0U;
    uint32_t now = HAL_GetTick();

    if ((now - last_request_tick) < 200U) {
        return;
    }
    last_request_tick = now;

    (void)PositionLoop_RequestFeedback(&motion_pos_loop);
}

/**
  * @brief  将 0.1 度单位的位置格式化为一位小数字符串。
  * @param  value_0p1deg 位置值，单位 0.1 度。
  * @param  out 输出字符串缓冲区。
  * @param  out_size 输出字符串缓冲区长度。
  * @retval 无。
  */
static void MotionControl_FormatPosition(int32_t value_0p1deg, char *out, uint16_t out_size)
{
    int32_t abs_value = value_0p1deg;
    const char *sign = "";

    if (value_0p1deg < 0) {
        sign = "-";
        abs_value = -value_0p1deg;
    }

    (void)snprintf(out, out_size, "%s%ld.%ld", sign, (long)(abs_value / 10), (long)(abs_value % 10));
}

/**
  * @brief  在 LCD 上显示电机实际速度和实际位置。
  * @retval 无。
  */
static void MotionControl_DisplayRecordedPoints(void)
{
    char line[32];
    char motor1_text[16];
    char motor2_text[16];

    LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);

    for (uint8_t i = 0U; i < MOTION_CONTROL_POINT_COUNT; i++) {
        if (i < motion_recorded_point_count) {
            MotionControl_FormatPosition(motion_recorded_points_0p1deg[i][0],
                                         motor1_text,
                                         sizeof(motor1_text));
            MotionControl_FormatPosition(motion_recorded_points_0p1deg[i][1],
                                         motor2_text,
                                         sizeof(motor2_text));
            (void)snprintf(line,
                           sizeof(line),
                           "F%u X:%s Y:%s",
                           (unsigned int)(i + 1U),
                           motor1_text,
                           motor2_text);
        } else {
            (void)snprintf(line,
                           sizeof(line),
                           "F%u X:-- Y:--",
                           (unsigned int)(i + 1U));
        }

        LCD_ShowString(0,
                       (u16)(i * 16U),
                       (const u8 *)line,
                       WHITE,
                       BLACK,
                       12,
                       0);
    }
}

static uint8_t MotionControl_RecordPoint(void)
{
    uint8_t point_index;

    if (motion_recorded_point_count >= MOTION_CONTROL_POINT_COUNT) {
        return 0U;
    }

    point_index = motion_recorded_point_count;
    motion_recorded_points_0p1deg[point_index][0] = motion_actual_position_0p1deg[0];
    motion_recorded_points_0p1deg[point_index][1] = motion_actual_position_0p1deg[1];
    motion_recorded_point_count++;
    motion_recorded_points_dirty = 1U;
    return 1U;
}

static uint8_t MotionControl_IsAtRecordedPoint(uint8_t point_index)
{
    int32_t motor1_error;
    int32_t motor2_error;

    if (point_index >= motion_recorded_point_count) {
        return 0U;
    }

    motor1_error = motion_actual_position_0p1deg[0] -
                   motion_recorded_points_0p1deg[point_index][0];
    motor2_error = motion_actual_position_0p1deg[1] -
                   motion_recorded_points_0p1deg[point_index][1];

    if (motor1_error < 0) {
        motor1_error = -motor1_error;
    }
    if (motor2_error < 0) {
        motor2_error = -motor2_error;
    }

    return ((motor1_error <= MOTION_CONTROL_SEQUENCE_TOLERANCE_0P1DEG) &&
            (motor2_error <= MOTION_CONTROL_SEQUENCE_TOLERANCE_0P1DEG)) ? 1U : 0U;
}

static HAL_StatusTypeDef MotionControl_CommandRecordedPoint(uint8_t point_index)
{
    HAL_StatusTypeDef status;

    if (point_index >= motion_recorded_point_count) {
        return HAL_ERROR;
    }

    PositionLoop_SetSpeed(&motion_pos_loop,
                          MOTION_CONTROL_SEQUENCE_SPEED_RPM,
                          MOTION_CONTROL_SEQUENCE_SPEED_RPM);
    PositionLoop_SetTarget(&motion_pos_loop,
                           motion_recorded_points_0p1deg[point_index][0],
                           motion_recorded_points_0p1deg[point_index][1]);

    if ((motion_motor_started[0] == 0U) || (motion_motor_started[1] == 0U)) {
        status = PositionLoop_StartFast(&motion_pos_loop);
        if (status == HAL_OK) {
            motion_motor_started[0] = 1U;
            motion_motor_started[1] = 1U;
        }
        return status;
    }

    status = PositionLoop_UpdateSpeed(&motion_pos_loop);
    if (status != HAL_OK) {
        return status;
    }

    return PositionLoop_Update(&motion_pos_loop);
}

static uint32_t MotionControl_CalculateSequenceMoveTimeout(uint8_t point_index)
{
    uint32_t motor1_delta;
    uint32_t motor2_delta;
    uint32_t max_delta;
    uint32_t ideal_move_ms;
    uint32_t timeout_ms;
    int32_t delta;

    delta = motion_recorded_points_0p1deg[point_index][0] -
            motion_actual_position_0p1deg[0];
    motor1_delta = (uint32_t)((delta < 0) ? -delta : delta);

    delta = motion_recorded_points_0p1deg[point_index][1] -
            motion_actual_position_0p1deg[1];
    motor2_delta = (uint32_t)((delta < 0) ? -delta : delta);

    max_delta = (motor1_delta > motor2_delta) ? motor1_delta : motor2_delta;

    /* 1 RPM = 60 units/s when the position unit is 0.1 degree. */
    ideal_move_ms = (max_delta * 1000U) /
                    ((uint32_t)MOTION_CONTROL_SEQUENCE_SPEED_RPM * 60U);
    timeout_ms = (ideal_move_ms * 2U) + MOTION_CONTROL_SEQUENCE_EXTRA_MOVE_MS;

    if (timeout_ms < MOTION_CONTROL_SEQUENCE_MIN_MOVE_MS) {
        timeout_ms = MOTION_CONTROL_SEQUENCE_MIN_MOVE_MS;
    } else if (timeout_ms > MOTION_CONTROL_SEQUENCE_MAX_MOVE_MS) {
        timeout_ms = MOTION_CONTROL_SEQUENCE_MAX_MOVE_MS;
    }

    return timeout_ms;
}

static HAL_StatusTypeDef MotionControl_BeginSequenceMove(uint8_t point_index)
{
    HAL_StatusTypeDef status;

    motion_sequence_move_timeout_ms = MotionControl_CalculateSequenceMoveTimeout(point_index);
    status = MotionControl_CommandRecordedPoint(point_index);
    if (status == HAL_OK) {
        motion_sequence_move_start_tick = HAL_GetTick();
        motion_sequence_arrival_tick = 0U;
    }

    return status;
}

static void MotionControl_StartPointSequence(void)
{
    if (motion_recorded_point_count < MOTION_CONTROL_SEQUENCE_POINT_COUNT) {
        return;
    }

    FaceControl_SetTrackingEnabled(0U);
    motion_sequence_active = 1U;
    motion_sequence_target_index = 0U;
    motion_sequence_arrival_tick = 0U;

    if (MotionControl_BeginSequenceMove(0U) != HAL_OK) {
        motion_sequence_active = 0U;
        (void)MotionControl_DisableAll();
    }
}

static void MotionControl_PointSequenceTask(void)
{
    uint32_t now;
    uint8_t should_advance = 0U;

    if (motion_sequence_active == 0U) {
        return;
    }

    now = HAL_GetTick();

    if (MotionControl_IsAtRecordedPoint(motion_sequence_target_index) != 0U) {
        if (motion_sequence_arrival_tick == 0U) {
            motion_sequence_arrival_tick = now;
        } else if ((now - motion_sequence_arrival_tick) >=
                   MOTION_CONTROL_SEQUENCE_SETTLE_MS) {
            should_advance = 1U;
        }
    } else {
        motion_sequence_arrival_tick = 0U;
    }

    if ((now - motion_sequence_move_start_tick) >= motion_sequence_move_timeout_ms) {
        should_advance = 1U;
    }

    if (should_advance == 0U) {
        return;
    }

    if ((motion_sequence_target_index + 1U) >= MOTION_CONTROL_SEQUENCE_POINT_COUNT) {
        motion_sequence_active = 0U;
        motion_sequence_arrival_tick = 0U;
        (void)MotionControl_DisableAll();
        return;
    }

    motion_sequence_target_index++;
    motion_sequence_arrival_tick = 0U;
    if (MotionControl_BeginSequenceMove(motion_sequence_target_index) != HAL_OK) {
        motion_sequence_active = 0U;
        (void)MotionControl_DisableAll();
    }
}

/**
  * @brief  执行一条串口位置环控制命令。
  * @note   命令格式：@1-50-900@，表示 1 号电机速度 50RPM，目标位置 90.0 度。
  * @param  cmd 已解析的串口命令。
  * @retval 无。
  */
static void MotionControl_ApplyCommand(const Usart_MotorCommand *cmd)
{
    PositionLoop_Motor motor;
    uint8_t motor_index;

    if ((cmd == NULL) || ((cmd->motor_id != 1U) && (cmd->motor_id != 2U))) {
        return;
    }

    motor = MotionControl_ToPositionMotor(cmd->motor_id);
    motor_index = MotionControl_ToMotorIndex(cmd->motor_id);

    PositionLoop_SetMotorSpeed(&motion_pos_loop, motor, cmd->speed_rpm);
    PositionLoop_SetMotorTarget(&motion_pos_loop, motor, cmd->position_0p1deg);

    if (motion_motor_started[motor_index] == 0U) {
        if (PositionLoop_StartMotor(&motion_pos_loop, motor) == HAL_OK) {
            motion_motor_started[motor_index] = 1U;
        }
    } else {
        (void)PositionLoop_UpdateMotor(&motion_pos_loop, motor);
    }
}

/**
  * @brief  获取按键事件名称，方便 USART1 调试输出。
  * @param  key 按键事件。
  * @retval 按键事件字符串。
  */
/**
  * @brief  处理 KEY1~KEY4 的运动控制功能。
  * @note   KEY1 失能，KEY2 使能，KEY3 回初始化位置，KEY4 按当前反馈位置立即停止。
  * @retval 无。
  */
static void MotionControl_HandleKeyTask(void)
{
    Key_Value key = Key_GetValue();

    switch (key) {
    case KEY1_SHORT:
    case KEY1_LONG:
        FaceControl_SetTrackingEnabled(0U);
        motion_sequence_active = 0U;
        motion_sequence_arrival_tick = 0U;
        (void)MotionControl_DisableAll();
        break;

    case KEY2_SHORT:
    case KEY2_LONG:
        if (motion_sequence_active == 0U) {
            (void)MotionControl_RecordPoint();
        }
        break;

    case KEY3_SHORT:
    case KEY3_LONG:
        MotionControl_StartPointSequence();
        break;

    default:
        break;
    }
}

/**
  * @brief  初始化运动控制模块。
  * @note   默认使用 1 号和 2 号电机，并进入多圈位置模式。
  * @retval 无。
  */
void MotionControl_Init(void)
{
    motion_motor_started[0] = 0U;
    motion_motor_started[1] = 0U;
    motion_recorded_point_count = 0U;
    motion_recorded_points_dirty = 1U;
    motion_sequence_active = 0U;
    motion_sequence_target_index = 0U;
    motion_sequence_arrival_tick = 0U;
    motion_sequence_move_start_tick = 0U;
    motion_sequence_move_timeout_ms = 0U;

    for (uint8_t i = 0U; i < MOTION_CONTROL_POINT_COUNT; i++) {
        motion_recorded_points_0p1deg[i][0] = 0;
        motion_recorded_points_0p1deg[i][1] = 0;
    }

    PositionLoop_Init(&motion_pos_loop, 1U, 2U, POSITION_LOOP_MODE_MULTI_T);
    (void)PositionLoop_StartDisabled(&motion_pos_loop);
}

/**
  * @brief  运动控制周期任务。
  * @note   在主循环中持续调用，用于解析 USART1 命令并控制对应电机。
  * @retval 无。
  */
void MotionControl_Task(void)
{
    Usart_MotorCommand cmd;

    MotionControl_HandleKeyTask();

    if (Usart_Data_TryParseMotorCommand(&cmd) != 0U) {
        motion_sequence_active = 0U;
        motion_sequence_arrival_tick = 0U;
        MotionControl_ApplyCommand(&cmd);
    }

    MotionControl_RequestFeedbackTask();
    MotionControl_PointSequenceTask();
}

/**
  * @brief  LCD 显示刷新任务。
  * @note   在主循环调用，内部按 300ms 周期刷新，显示电机实际速度和实际位置。
  * @retval 无。
  */
void MotionControl_DisplayTask(void)
{
    if (motion_recorded_points_dirty == 0U) {
        return;
    }
    motion_recorded_points_dirty = 0U;

    MotionControl_DisplayRecordedPoints();
}

/**
  * @brief  将 USART3 接收到的单字节推入电机反馈帧解析器。
  * @param  byte USART3 接收到的 1 字节数据。
  * @retval 无。
  */
void MotionControl_PushFeedbackByte(uint8_t byte)
{
    if (motion_feedback_receiving == 0U) {
        if (byte != MOTION_CONTROL_FEEDBACK_FRAME_HEAD) {
            return;
        }

        motion_feedback_receiving = 1U;
        motion_feedback_len = 0U;
    }

    motion_feedback_frame[motion_feedback_len++] = byte;
    if (motion_feedback_len < MOTION_CONTROL_FEEDBACK_FRAME_LEN) {
        return;
    }

    MotionControl_ParseFeedbackFrame(motion_feedback_frame, motion_feedback_len);
    motion_feedback_receiving = 0U;
    motion_feedback_len = 0U;
}

/**
  * @brief  失能两个电机。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef MotionControl_DisableAll(void)
{
    HAL_StatusTypeDef status;

    motion_sequence_active = 0U;
    motion_sequence_arrival_tick = 0U;
    motion_sequence_move_start_tick = 0U;
    motion_sequence_move_timeout_ms = 0U;
    status = PositionLoop_Disable(&motion_pos_loop);
    if (status == HAL_OK) {
        motion_motor_started[0] = 0U;
        motion_motor_started[1] = 0U;
    }

    return status;
}

/**
  * @brief  使能两个电机并重新进入当前位置环控制。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef MotionControl_EnableAll(void)
{
    HAL_StatusTypeDef status;

    status = PositionLoop_StartFast(&motion_pos_loop);
    if (status == HAL_OK) {
        motion_motor_started[0] = 1U;
        motion_motor_started[1] = 1U;
    }

    return status;
}

/**
  * @brief  让两个电机回到上电初始化位置。
  * @note   初始化位置由 MOTION_CONTROL_MOTORx_POWERON_POS_0P1DEG 宏设置。
  * @retval 无。
  */
void MotionControl_GotoInitPosition(void)
{
    PositionLoop_SetSpeed(&motion_pos_loop,
                          MOTION_CONTROL_POWERON_SPEED_RPM,
                          MOTION_CONTROL_POWERON_SPEED_RPM);
    PositionLoop_SetTarget(&motion_pos_loop,
                           motion_init_position_0p1deg[0],
                           motion_init_position_0p1deg[1]);

    if (PositionLoop_UpdateSpeed(&motion_pos_loop) != HAL_OK) {
        return;
    }

    if (PositionLoop_Update(&motion_pos_loop) == HAL_OK) {
        motion_motor_started[0] = 1U;
        motion_motor_started[1] = 1U;
    }
}

/**
  * @brief  将最近一次反馈的实际位置记录为新的初始化位置。
  * @note   当前实现保存到 RAM，断电后恢复为 MotionControl.h 中的默认宏。
  * @retval 无。
  */
void MotionControl_RecordInitPosition(void)
{
    motion_init_position_0p1deg[0] = motion_actual_position_0p1deg[0];
    motion_init_position_0p1deg[1] = motion_actual_position_0p1deg[1];
}

/**
  * @brief  立即停止当前动作。
  * @note   将目标位置改为最近一次反馈的实际位置，并把运行速度设为 0。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef MotionControl_StopNow(void)
{
    HAL_StatusTypeDef status;

    PositionLoop_SetSpeed(&motion_pos_loop, 0, 0);
    PositionLoop_SetTarget(&motion_pos_loop,
                           motion_actual_position_0p1deg[0],
                           motion_actual_position_0p1deg[1]);

    status = PositionLoop_UpdateSpeed(&motion_pos_loop);
    if (status != HAL_OK) {
        return status;
    }

    status = PositionLoop_Update(&motion_pos_loop);
    if (status == HAL_OK) {
        motion_motor_started[0] = 1U;
        motion_motor_started[1] = 1U;
    }

    return status;
}

/**
  * @brief  失能指定电机。
  * @param  motor_id 电机 ID，目前支持 1 和 2。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef MotionControl_DisableMotor(uint8_t motor_id)
{
    HAL_StatusTypeDef status;
    PositionLoop_Motor motor;
    uint8_t motor_index;

    if ((motor_id != 1U) && (motor_id != 2U)) {
        return HAL_ERROR;
    }

    motor = MotionControl_ToPositionMotor(motor_id);
    motor_index = MotionControl_ToMotorIndex(motor_id);

    status = PositionLoop_DisableMotor(&motion_pos_loop, motor);
    if (status == HAL_OK) {
        motion_motor_started[motor_index] = 0U;
    }

    return status;
}

HAL_StatusTypeDef MotionControl_TrackFaceOffset(int16_t face_x, int16_t face_y)
{
    int32_t motor1_step;
    int32_t motor2_step;
    int32_t motor2_target;
    HAL_StatusTypeDef status;

    motor1_step = MotionControl_FaceStepFromError(face_x, MOTION_CONTROL_FACE_X_STEP_DIVISOR);
    motor2_step = MotionControl_FaceStepFromError(face_y, MOTION_CONTROL_FACE_Y_STEP_DIVISOR);

    if ((motor1_step == 0) && (motor2_step == 0)) {
        return HAL_OK;
    }

    motor2_target = MotionControl_Clamp(motion_pos_loop.motor2_target_position + motor2_step,
                                        MOTION_CONTROL_MOTOR2_FACE_MIN_0P1DEG,
                                        MOTION_CONTROL_MOTOR2_FACE_MAX_0P1DEG);

    if ((motion_motor_started[0] == 0U) || (motion_motor_started[1] == 0U)) {
        PositionLoop_SetSpeed(&motion_pos_loop,
                              MOTION_CONTROL_FACE_TRACK_SPEED_RPM,
                              MOTION_CONTROL_FACE_TRACK_SPEED_RPM);
        PositionLoop_SetTarget(&motion_pos_loop,
                               motion_pos_loop.motor1_target_position + motor1_step,
                               motor2_target);
        status = PositionLoop_StartFast(&motion_pos_loop);
    } else {
        if (motor1_step != 0) {
            PositionLoop_SetMotorSpeed(&motion_pos_loop,
                                       POSITION_LOOP_MOTOR_1,
                                       MOTION_CONTROL_FACE_YAW_SPEED_RPM);
            PositionLoop_SetMotorTarget(&motion_pos_loop,
                                        POSITION_LOOP_MOTOR_1,
                                        motion_pos_loop.motor1_target_position + motor1_step);
            status = PositionLoop_UpdateMotorSpeed(&motion_pos_loop, POSITION_LOOP_MOTOR_1);
            if (status != HAL_OK) {
                return status;
            }
            HAL_Delay(5);
            status = PositionLoop_UpdateMotor(&motion_pos_loop, POSITION_LOOP_MOTOR_1);
            if (status != HAL_OK) {
                return status;
            }
            HAL_Delay(5);
        }

        if (motor2_step != 0) {
            PositionLoop_SetMotorSpeed(&motion_pos_loop,
                                       POSITION_LOOP_MOTOR_2,
                                       MOTION_CONTROL_FACE_TRACK_SPEED_RPM);
            PositionLoop_SetMotorTarget(&motion_pos_loop,
                                        POSITION_LOOP_MOTOR_2,
                                        motor2_target);
            status = PositionLoop_UpdateMotorSpeed(&motion_pos_loop, POSITION_LOOP_MOTOR_2);
            if (status != HAL_OK) {
                return status;
            }
            HAL_Delay(5);
            status = PositionLoop_UpdateMotor(&motion_pos_loop, POSITION_LOOP_MOTOR_2);
        }
    }

    if (status == HAL_OK) {
        motion_motor_started[0] = 1U;
        motion_motor_started[1] = 1U;
    }

    return status;
}
