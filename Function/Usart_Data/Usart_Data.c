#include "Usart_Data.h"

#include <stdlib.h>
#include <string.h>

static uint8_t usart_frame[64];
static uint16_t usart_frame_len = 0;
static volatile uint8_t usart_frame_ready = 0;
static uint8_t usart_in_frame = 0;

/**
  * @brief  从字符串片段中解析有符号整数。
  * @param  start 片段起始地址。
  * @param  end 片段结束地址，指向最后一个字符之后。
  * @param  out 解析出的整数输出地址。
  * @retval 1 表示解析成功，0 表示解析失败。
  */
static uint8_t Usart_Data_ParseInt32(const uint8_t *start, const uint8_t *end, int32_t *out)
{
    char temp[16];
    size_t seg_len;
    char *parse_end = NULL;
    long value;

    if ((start == NULL) || (end == NULL) || (out == NULL) || (end <= start)) {
        return 0U;
    }

    seg_len = (size_t)(end - start);
    if (seg_len >= sizeof(temp)) {
        return 0U;
    }

    (void)memcpy(temp, start, seg_len);
    temp[seg_len] = '\0';

    value = strtol(temp, &parse_end, 10);
    if ((parse_end == NULL) || (*parse_end != '\0')) {
        return 0U;
    }

    *out = (int32_t)value;
    return 1U;
}

/**
  * @brief  解析一帧电机控制命令。
  * @note   支持格式：@1-50-900@，表示 1 号电机速度 50RPM，目标位置 90.0 度。
  * @param  buf 去掉首尾 @ 后的帧内容，例如 "1-50-90"。
  * @param  len 帧内容长度。
  * @param  cmd 解析结果输出。
  * @retval 1 表示解析成功，0 表示解析失败。
  */
static uint8_t Usart_Data_ParseMotorCommand(const uint8_t *buf, uint16_t len, Usart_MotorCommand *cmd)
{
    const uint8_t *p;
    const uint8_t *end;
    int32_t motor_id;
    int32_t speed;
    int32_t position;

    if ((buf == NULL) || (cmd == NULL) || (len == 0U)) {
        return 0U;
    }

    p = buf;
    end = buf + len;

    if (!Usart_Data_ParseInt32(p, end, &motor_id)) {
        const uint8_t *sep = memchr(p, '-', (size_t)(end - p));
        if (sep == NULL) {
            return 0U;
        }
        if (!Usart_Data_ParseInt32(p, sep, &motor_id)) {
            return 0U;
        }
        p = sep + 1U;
    } else {
        return 0U;
    }

    {
        char *parse_end = NULL;
        long value;
        char temp[24];
        size_t remain_len = (size_t)(end - p);

        if (remain_len >= sizeof(temp)) {
            return 0U;
        }

        (void)memcpy(temp, p, remain_len);
        temp[remain_len] = '\0';

        value = strtol(temp, &parse_end, 10);
        if ((parse_end == NULL) || (*parse_end != '-')) {
            return 0U;
        }
        speed = (int32_t)value;

        value = strtol(parse_end + 1, &parse_end, 10);
        if ((parse_end == NULL) || (*parse_end != '\0')) {
            return 0U;
        }
        position = (int32_t)value;
    }

    if ((motor_id != 1) && (motor_id != 2)) {
        return 0U;
    }

    if ((speed < -32768) || (speed > 32767)) {
        return 0U;
    }

    cmd->motor_id = (uint8_t)motor_id;
    cmd->speed_rpm = (int16_t)speed;
    cmd->position_0p1deg = position;
    return 1U;
}

/**
  * @brief  将 USART1 接收到的单字节推入命令帧状态机。
  * @note   帧头和帧尾都使用 @，回车换行会被自动忽略。
  * @param  byte 接收到的 1 字节数据。
  * @retval 无。
  */
void Usart_Data_PushByte(uint8_t byte)
{
    if ((byte == '\r') || (byte == '\n')) {
        return;
    }

    if (byte == '@') {
        if (usart_in_frame == 0U) {
            usart_in_frame = 1U;
            usart_frame_len = 0U;
            usart_frame_ready = 0U;
        } else {
            usart_in_frame = 0U;
            usart_frame_ready = (usart_frame_len > 0U) ? 1U : 0U;
        }
        return;
    }

    if (usart_in_frame == 0U) {
        return;
    }

    if (usart_frame_len < sizeof(usart_frame)) {
        usart_frame[usart_frame_len++] = byte;
    } else {
        usart_in_frame = 0U;
        usart_frame_len = 0U;
        usart_frame_ready = 0U;
    }
}

/**
  * @brief  尝试取出并解析一条电机位置环控制命令。
  * @param  cmd 解析后的命令输出。
  * @retval 1 表示获得有效命令，0 表示暂无命令或命令格式错误。
  */
uint8_t Usart_Data_TryParseMotorCommand(Usart_MotorCommand *cmd)
{
    uint8_t local_frame[64];
    uint16_t local_len;
    uint8_t ok;

    if ((cmd == NULL) || (usart_frame_ready == 0U)) {
        return 0U;
    }

    __disable_irq();
    local_len = usart_frame_len;
    if (local_len > sizeof(local_frame)) {
        local_len = sizeof(local_frame);
    }
    (void)memcpy(local_frame, usart_frame, local_len);
    usart_frame_ready = 0U;
    usart_frame_len = 0U;
    usart_in_frame = 0U;
    __enable_irq();

    ok = Usart_Data_ParseMotorCommand(local_frame, local_len, cmd);
    return ok;
}
