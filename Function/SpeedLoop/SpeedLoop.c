#include "SpeedLoop.h"
#include "usart.h"

#define F32C_FRAME_HEAD 0x7AU
#define F32C_FRAME_TAIL 0x7BU

#define F32C_CMD_MODE      0x00U
#define F32C_CMD_SPEED     0x01U
#define F32C_CMD_ENABLE    0x06U
#define F32C_CMD_DISABLE   0x05U
#define F32C_CMD_FEEDBACK  0x0EU

#define F32C_MODE_SPEED    0x00U
#define F32C_FEEDBACK_SPEED 0x00U

/**
  * @brief  计算 F32C 电机 TTL 协议异或校验值。
  * @param  data 参与校验的数据缓冲区。
  * @param  len 参与校验的字节数。
  * @retval 异或校验值。
  */
static uint8_t SpeedLoop_Bcc(const uint8_t *data, uint8_t len)
{
    uint8_t sum = 0;

    for (uint8_t i = 0; i < len; i++) {
        sum ^= data[i];
    }

    return sum;
}

/**
  * @brief  通过 USART3 发送一帧速度环控制数据。
  * @param  data 待发送数据缓冲区。
  * @param  len 待发送字节数。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef SpeedLoop_Send(const uint8_t *data, uint16_t len)
{
    uint32_t start_tick;
    HAL_StatusTypeDef status;

    status = UART3_Send_DMA(data, len);
    if (status != HAL_OK) {
        return status;
    }

    start_tick = HAL_GetTick();
    while (huart3.gState != HAL_UART_STATE_READY) {
        if ((HAL_GetTick() - start_tick) > SPEED_LOOP_DEFAULT_TIMEOUT_MS) {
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
static HAL_StatusTypeDef SpeedLoop_SendEnable(uint8_t motor_id)
{
    uint8_t frame[5] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_ENABLE, 0x00U, F32C_FRAME_TAIL};

    frame[3] = SpeedLoop_Bcc(frame, 3);
    return SpeedLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  发送单个电机失能命令。
  * @param  motor_id 电机 ID。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef SpeedLoop_SendDisable(uint8_t motor_id)
{
    uint8_t frame[5] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_DISABLE, 0x00U, F32C_FRAME_TAIL};

    frame[3] = SpeedLoop_Bcc(frame, 3);
    return SpeedLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  设置单个电机为速度模式。
  * @param  motor_id 电机 ID。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef SpeedLoop_SendMode(uint8_t motor_id)
{
    uint8_t frame[7] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_MODE, 0x00U, F32C_MODE_SPEED, 0x00U, F32C_FRAME_TAIL};

    frame[5] = SpeedLoop_Bcc(frame, 5);
    return SpeedLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  发送单个电机速度命令。
  * @param  motor_id 电机 ID。
  * @param  speed_rpm 目标速度，单位 RPM。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef SpeedLoop_SendSpeed(uint8_t motor_id, int16_t speed_rpm)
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

    frame[5] = SpeedLoop_Bcc(frame, 5);
    return SpeedLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  请求单个电机反馈实时速度。
  * @param  motor_id 电机 ID。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef SpeedLoop_SendFeedback(uint8_t motor_id)
{
    uint8_t frame[6] = {F32C_FRAME_HEAD, motor_id, F32C_CMD_FEEDBACK, F32C_FEEDBACK_SPEED, 0x00U, F32C_FRAME_TAIL};

    frame[4] = SpeedLoop_Bcc(frame, 4);
    return SpeedLoop_Send(frame, sizeof(frame));
}

/**
  * @brief  透传 HAL 状态，保留为后续统一错误处理入口。
  * @param  status HAL 状态。
  * @retval HAL 状态。
  */
static HAL_StatusTypeDef SpeedLoop_Check(HAL_StatusTypeDef status)
{
    return status;
}

/**
  * @brief  根据电机选择枚举获取实际电机 ID。
  * @param  loop 速度环句柄。
  * @param  motor 电机选择。
  * @retval 电机 ID，返回 0 表示参数无效。
  */
static uint8_t SpeedLoop_GetMotorId(const SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor)
{
    if (loop == NULL) {
        return 0U;
    }

    if (motor == SPEED_LOOP_MOTOR_1) {
        return loop->motor1_id;
    }

    if (motor == SPEED_LOOP_MOTOR_2) {
        return loop->motor2_id;
    }

    return 0U;
}

/**
  * @brief  获取指定电机的缓存速度。
  * @param  loop 速度环句柄。
  * @param  motor 电机选择。
  * @retval 速度，单位 RPM。
  */
static int16_t SpeedLoop_GetMotorSpeed(const SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor)
{
    if (motor == SPEED_LOOP_MOTOR_1) {
        return loop->motor1_speed_rpm;
    }

    return loop->motor2_speed_rpm;
}

/**
  * @brief  初始化速度环句柄。
  * @param  loop 速度环句柄。
  * @param  motor1_id 电机 1 的实际 ID。
  * @param  motor2_id 电机 2 的实际 ID。
  * @retval 无。
  */
void SpeedLoop_Init(SpeedLoop_HandleTypeDef *loop, uint8_t motor1_id, uint8_t motor2_id)
{
    if (loop == NULL) {
        return;
    }

    loop->motor1_id = motor1_id;
    loop->motor2_id = motor2_id;
    loop->motor1_speed_rpm = 0;
    loop->motor2_speed_rpm = 0;
}

/**
  * @brief  同时设置两个电机的速度。
  * @param  loop 速度环句柄。
  * @param  motor1_rpm 电机 1 速度，单位 RPM。
  * @param  motor2_rpm 电机 2 速度，单位 RPM。
  * @retval 无。
  */
void SpeedLoop_SetSpeed(SpeedLoop_HandleTypeDef *loop, int16_t motor1_rpm, int16_t motor2_rpm)
{
    if (loop == NULL) {
        return;
    }

    loop->motor1_speed_rpm = motor1_rpm;
    loop->motor2_speed_rpm = motor2_rpm;
}

/**
  * @brief  设置单个电机的速度。
  * @param  loop 速度环句柄。
  * @param  motor 电机选择。
  * @param  speed_rpm 速度，单位 RPM。
  * @retval 无。
  */
void SpeedLoop_SetMotorSpeed(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor, int16_t speed_rpm)
{
    if (loop == NULL) {
        return;
    }

    if (motor == SPEED_LOOP_MOTOR_1) {
        loop->motor1_speed_rpm = speed_rpm;
    } else if (motor == SPEED_LOOP_MOTOR_2) {
        loop->motor2_speed_rpm = speed_rpm;
    }
}

/**
  * @brief  同时启动两个电机的速度环控制。
  * @param  loop 速度环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_Start(SpeedLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    (void)SpeedLoop_Send((const uint8_t *)"\x00", 1);
    HAL_Delay(1500);

    status = SpeedLoop_Check(SpeedLoop_SendEnable(loop->motor1_id));
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = SpeedLoop_Check(SpeedLoop_SendEnable(loop->motor2_id));
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = SpeedLoop_Check(SpeedLoop_SendMode(loop->motor1_id));
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = SpeedLoop_Check(SpeedLoop_SendMode(loop->motor2_id));
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    return SpeedLoop_Update(loop);
}

/**
  * @brief  启动单个电机的速度环控制。
  * @param  loop 速度环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_StartMotor(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor)
{
    HAL_StatusTypeDef status;
    uint8_t motor_id = SpeedLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    (void)SpeedLoop_Send((const uint8_t *)"\x00", 1);
    HAL_Delay(1500);

    status = SpeedLoop_SendEnable(motor_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    status = SpeedLoop_SendMode(motor_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    return SpeedLoop_UpdateMotor(loop, motor);
}

/**
  * @brief  同时失能两个电机。
  * @param  loop 速度环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_Disable(SpeedLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = SpeedLoop_SendDisable(loop->motor1_id);
    if (status != HAL_OK) return status;
    HAL_Delay(1);

    return SpeedLoop_SendDisable(loop->motor2_id);
}

/**
  * @brief  失能单个电机。
  * @param  loop 速度环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_DisableMotor(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor)
{
    uint8_t motor_id = SpeedLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return SpeedLoop_SendDisable(motor_id);
}

/**
  * @brief  同时更新两个电机的速度。
  * @param  loop 速度环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_Update(SpeedLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = SpeedLoop_SendSpeed(loop->motor1_id, loop->motor1_speed_rpm);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return SpeedLoop_SendSpeed(loop->motor2_id, loop->motor2_speed_rpm);
}

/**
  * @brief  更新单个电机的速度。
  * @param  loop 速度环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_UpdateMotor(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor)
{
    uint8_t motor_id = SpeedLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return SpeedLoop_SendSpeed(motor_id, SpeedLoop_GetMotorSpeed(loop, motor));
}

/**
  * @brief  同时请求两个电机反馈实时速度。
  * @param  loop 速度环句柄。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_RequestFeedback(SpeedLoop_HandleTypeDef *loop)
{
    HAL_StatusTypeDef status;

    if (loop == NULL) {
        return HAL_ERROR;
    }

    status = SpeedLoop_SendFeedback(loop->motor1_id);
    if (status != HAL_OK) return status;
    HAL_Delay(10);

    return SpeedLoop_SendFeedback(loop->motor2_id);
}

/**
  * @brief  请求单个电机反馈实时速度。
  * @param  loop 速度环句柄。
  * @param  motor 电机选择。
  * @retval HAL 状态。
  */
HAL_StatusTypeDef SpeedLoop_RequestMotorFeedback(SpeedLoop_HandleTypeDef *loop, SpeedLoop_Motor motor)
{
    uint8_t motor_id = SpeedLoop_GetMotorId(loop, motor);

    if (motor_id == 0U) {
        return HAL_ERROR;
    }

    return SpeedLoop_SendFeedback(motor_id);
}
