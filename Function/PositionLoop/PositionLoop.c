#include "PositionLoop.h"
#include "usart.h"

#define F32C_FRAME_HEAD 0x7AU
#define F32C_FRAME_TAIL 0x7BU

#define F32C_CMD_MODE      0x00U
#define F32C_CMD_SPEED     0x01U
#define F32C_CMD_POSITION  0x02U
#define F32C_CMD_ENABLE    0x06U
#define F32C_CMD_DISABLE   0x05U
#define F32C_CMD_FEEDBACK  0x0EU

#define F32C_FEEDBACK_SPEED    0x00U
#define F32C_FEEDBACK_POSITION 0x01U

/**
  * @brief  计算 F32C 电机 TTL 协议异或校验值。
  * @param  data 参与校验的数据缓冲区。
  * @param  len 参与校验的字节数。
  * @retval 异或校验值。
  */
static uint8_t PositionLoop_Bcc(const uint8_t *data, uint8_t len)
{
    uint8_t sum = 0;

    for (uint8_t i = 0; i < len; i++) {
        sum ^= data[i];
    }

    return sum;
}

/**
  * @brief  通过 USART3 发送一帧电机控制数据。
  * @param  data 待发送数据缓冲区。
  * @param  len 待发送字节数。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_Send(const uint8_t *data, uint16_t len)
{
    uint32_t start_tick;
    HAL_StatusTypeDef status;

    status = UART3_Send_DMA(data, len);
    if (status != HAL_OK) {
        return status;
    }

    start_tick = HAL_GetTick();
    while (huart3.gState != HAL_UART_STATE_READY) {
        if ((HAL_GetTick() - start_tick) > POSITION_LOOP_DEFAULT_TIMEOUT_MS) {
            (void)HAL_UART_AbortTransmit(&huart3);
            return HAL_TIMEOUT;
        }
    }

    return HAL_OK;
}

/**
  * @brief  发送单个电机使能命令。
  * @param  motor_id 电机 ID。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_SendEnable(uint8_t motor_id)
{
    uint8_t frame[5] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_ENABLE, 0x00U, F32C_FRAME_TAIL};

    frame[3] = PositionLoop_Bcc(frame, 3);
    return PositionLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  发送单个电机失能命令。
  * @param  motor_id 电机 ID。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_SendDisable(uint8_t motor_id)
{
    uint8_t frame[5] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_DISABLE, 0x00U, F32C_FRAME_TAIL};

    frame[3] = PositionLoop_Bcc(frame, 3);
    return PositionLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  设置单个电机的位置控制模式。
  * @param  motor_id 电机 ID。
  * @param  mode 位置环控制模式。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_SendMode(uint8_t motor_id, PositionLoop_Mode mode)
{
    uint8_t frame[7] = {
        F32C_FRAME_HEAD,
        motor_id,
        F32C_CMD_MODE,
        (uint8_t)((uint16_t)mode >> 8),
        (uint8_t)mode,
        0x00U,
        F32C_FRAME_TAIL
    };

    frame[5] = PositionLoop_Bcc(frame, 5);
    return PositionLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  发送单个电机位置环运行速度。
  * @param  motor_id 电机 ID。
  * @param  speed_rpm 速度，单位 RPM。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_SendSpeed(uint8_t motor_id, int16_t speed_rpm)
{
    uint8_t frame[7] = {
        F32C_FRAME_HEAD,
        motor_id,
        F32C_CMD_SPEED,
        (uint8_t)((uint16_t)speed_rpm >> 8),
        (uint8_t)speed_rpm,
        0x00U,
        F32C_FRAME_TAIL
    };

    frame[5] = PositionLoop_Bcc(frame, 5);
    return PositionLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  发送单个电机目标位置。
  * @param  motor_id 电机 ID。
  * @param  target_position 目标位置，单位为 0.1 度。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_SendTarget(uint8_t motor_id, int32_t target_position)
{
    uint8_t frame[9] = {
        F32C_FRAME_HEAD,
        motor_id,
        F32C_CMD_POSITION,
        (uint8_t)((uint32_t)target_position >> 24),
        (uint8_t)((uint32_t)target_position >> 16),
        (uint8_t)((uint32_t)target_position >> 8),
        (uint8_t)target_position,
        0x00U,
        F32C_FRAME_TAIL
    };

    frame[7] = PositionLoop_Bcc(frame, 7);
    return PositionLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  请求单个电机反馈当前位置。
  * @param  motor_id 电机 ID。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_SendFeedback(uint8_t motor_id)
{
    uint8_t frame[6] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_FEEDBACK, F32C_FEEDBACK_POSITION, 0x00U, F32C_FRAME_TAIL};

    frame[4] = PositionLoop_Bcc(frame, 4);
    return PositionLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  请求单个电机反馈当前速度。
  * @param  motor_id 电机 ID。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef PositionLoop_SendSpeedFeedback(uint8_t motor_id)
{
    uint8_t frame[6] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_FEEDBACK, F32C_FEEDBACK_SPEED, 0x00U, F32C_FRAME_TAIL};

    frame[4] = PositionLoop_Bcc(frame, 4);
    return PositionLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  根据电机选择枚举获取实际电机 ID。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval 电机 ID，返回 0 表示参数无效。
  */
static uint8_t PositionLoop_GetMotorId(const PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    if (loop == NULL) {
        return 0U;
    }

    if (motor == POSITION_LOOP_MOTOR_1) {
        return loop->motor1_id;
    }

    if (motor == POSITION_LOOP_MOTOR_2) {
        return loop->motor2_id;
    }

    return 0U;
}

/**
  * @brief  获取指定电机的缓存速度。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval 速度，单位 RPM。
  */
static int16_t PositionLoop_GetMotorSpeed(const PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    if (motor == POSITION_LOOP_MOTOR_1) {
        return loop->motor1_speed_rpm;
    }

    return loop->motor2_speed_rpm;
}

/**
  * @brief  获取指定电机的缓存目标位置。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval 目标位置，单位为 0.1 度。
  */
static int32_t PositionLoop_GetMotorTarget(const PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    if (motor == POSITION_LOOP_MOTOR_1) {
        return loop->motor1_target_position;
    }

    return loop->motor2_target_position;
}

/**
  * @brief  初始化位置环句柄。
  * @param  loop 位置环句柄。
  * @param  motor1_id 电机 1 的实际 ID。
  * @param  motor2_id 电机 2 的实际 ID。
  * @param  mode 位置环控制模式。
  * @retval 无。
  */
void PositionLoop_Init(PositionLoop_HandleTypeDef *loop, uint8_t motor1_id, uint8_t motor2_id, PositionLoop_Mode mode)
{
    if (loop == NULL) {
        return;
    }

    loop->motor1_id = motor1_id;
    loop->motor2_id = motor2_id;
    loop->mode = mode;
    loop->motor1_speed_rpm = 50;
    loop->motor2_speed_rpm = 50;
    loop->motor1_target_position = 0;
    loop->motor2_target_position = 0;
}

/**
  * @brief  同时设置两个电机的位置环运行速度。
  * @param  loop 位置环句柄。
  * @param  motor1_rpm 电机 1 速度，单位 RPM。
  * @param  motor2_rpm 电机 2 速度，单位 RPM。
  * @retval 无。
  */
void PositionLoop_SetSpeed(PositionLoop_HandleTypeDef *loop, int16_t motor1_rpm, int16_t motor2_rpm)
{
    if (loop == NULL) {
        return;
    }

    loop->motor1_speed_rpm = motor1_rpm;
    loop->motor2_speed_rpm = motor2_rpm;
}

/**
  * @brief  设置单个电机的位置环运行速度。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @param  speed_rpm 速度，单位 RPM。
  * @retval 无。
  */
void PositionLoop_SetMotorSpeed(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor, int16_t speed_rpm)
{
    if (loop == NULL) {
        return;
    }

    if (motor == POSITION_LOOP_MOTOR_1) {
        loop->motor1_speed_rpm = speed_rpm;
    } else if (motor == POSITION_LOOP_MOTOR_2) {
        loop->motor2_speed_rpm = speed_rpm;
    }
}

/**
  * @brief  同时设置两个电机的目标位置。
  * @param  loop 位置环句柄。
  * @param  motor1_position 电机 1 目标位置，单位为 0.1 度。
  * @param  motor2_position 电机 2 目标位置，单位为 0.1 度。
  * @retval 无。
  */
void PositionLoop_SetTarget(PositionLoop_HandleTypeDef *loop, int32_t motor1_position, int32_t motor2_position)
{
    if (loop == NULL) {
        return;
    }

    loop->motor1_target_position = motor1_position;
    loop->motor2_target_position = motor2_position;
}

/**
  * @brief  设置单个电机的目标位置。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @param  target_position 目标位置，单位为 0.1 度。
  * @retval 无。
  */
void PositionLoop_SetMotorTarget(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor, int32_t target_position)
{
    if (loop == NULL) {
        return;
    }

    if (motor == POSITION_LOOP_MOTOR_1) {
        loop->motor1_target_position = target_position;
    } else if (motor == POSITION_LOOP_MOTOR_2) {
        loop->motor2_target_position = target_position;
    }
}

/**
  * @brief  同时启动两个电机的位置环控制。
  * @param  loop 位置环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_Start(PositionLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    (void)PositionLoop_Send((const uint8_t *)"\x00", 1);
    HAL_Delay(1500);

    status = PositionLoop_SendEnable(loop->motor1_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendEnable(loop->motor2_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendMode(loop->motor1_id, loop->mode);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendMode(loop->motor2_id, loop->mode);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendSpeed(loop->motor1_id, loop->motor1_speed_rpm);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    status = PositionLoop_SendSpeed(loop->motor2_id, loop->motor2_speed_rpm);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return PositionLoop_Update(loop);
}

/**
  * @brief  启动单个电机的位置环控制。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
/**
  * @brief  快速启动两个电机的位置环控制，不执行 1500ms 唤醒等待。
  * @param  loop 位置环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_StartFast(PositionLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = PositionLoop_SendEnable(loop->motor1_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendEnable(loop->motor2_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendMode(loop->motor1_id, loop->mode);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendMode(loop->motor2_id, loop->mode);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendSpeed(loop->motor1_id, loop->motor1_speed_rpm);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    status = PositionLoop_SendSpeed(loop->motor2_id, loop->motor2_speed_rpm);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return PositionLoop_Update(loop);
}

HAL_StatusTypeDef PositionLoop_StartDisabled(PositionLoop_HandleTypeDef *loop)
{
    if (loop == NULL) {
        return HAL_ERROR;
    }

    (void)PositionLoop_Send((const uint8_t *)"\x00", 1U);
    HAL_Delay(1500U);
    return PositionLoop_Disable(loop);
}

HAL_StatusTypeDef PositionLoop_StartMotor(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    HAL_StatusTypeDef status;
    uint8_t motor_id = PositionLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    (void)PositionLoop_Send((const uint8_t *)"\x00", 1);
    HAL_Delay(1500);

    status = PositionLoop_SendEnable(motor_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendMode(motor_id, loop->mode);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = PositionLoop_SendSpeed(motor_id, PositionLoop_GetMotorSpeed(loop, motor));
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return PositionLoop_UpdateMotor(loop, motor);
}

/**
  * @brief  同时失能两个电机。
  * @param  loop 位置环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_Disable(PositionLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = PositionLoop_SendDisable(loop->motor1_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    return PositionLoop_SendDisable(loop->motor2_id);
}

/**
  * @brief  失能单个电机。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_DisableMotor(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    uint8_t motor_id = PositionLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return PositionLoop_SendDisable(motor_id);
}

/**
  * @brief  同时更新两个电机的目标位置。
  * @param  loop 位置环句柄。
  * @retval HAL 状态。
  */
/**
  * @brief  立即更新两个电机的位置环运行速度。
  * @param  loop 位置环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_UpdateSpeed(PositionLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = PositionLoop_SendSpeed(loop->motor1_id, loop->motor1_speed_rpm);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return PositionLoop_SendSpeed(loop->motor2_id, loop->motor2_speed_rpm);
}

/**
  * @brief  立即更新单个电机的位置环运行速度。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_UpdateMotorSpeed(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    uint8_t motor_id = PositionLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return PositionLoop_SendSpeed(motor_id, PositionLoop_GetMotorSpeed(loop, motor));
}

HAL_StatusTypeDef PositionLoop_Update(PositionLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = PositionLoop_SendTarget(loop->motor1_id, loop->motor1_target_position);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return PositionLoop_SendTarget(loop->motor2_id, loop->motor2_target_position);
}

/**
  * @brief  更新单个电机的目标位置。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_UpdateMotor(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    uint8_t motor_id = PositionLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return PositionLoop_SendTarget(motor_id, PositionLoop_GetMotorTarget(loop, motor));
}

/**
  * @brief  同时请求两个电机反馈当前位置。
  * @param  loop 位置环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_RequestFeedback(PositionLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = PositionLoop_SendFeedback(loop->motor1_id);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return PositionLoop_SendFeedback(loop->motor2_id);
}

/**
  * @brief  请求单个电机反馈当前位置。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_RequestMotorFeedback(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    uint8_t motor_id = PositionLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return PositionLoop_SendFeedback(motor_id);
}

/**
  * @brief  同时请求两个电机反馈当前速度。
  * @param  loop 位置环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_RequestSpeedFeedback(PositionLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = PositionLoop_SendSpeedFeedback(loop->motor1_id);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return PositionLoop_SendSpeedFeedback(loop->motor2_id);
}

/**
  * @brief  请求单个电机反馈当前速度。
  * @param  loop 位置环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef PositionLoop_RequestMotorSpeedFeedback(PositionLoop_HandleTypeDef *loop, PositionLoop_Motor motor)
{
    uint8_t motor_id = PositionLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return PositionLoop_SendSpeedFeedback(motor_id);
}
