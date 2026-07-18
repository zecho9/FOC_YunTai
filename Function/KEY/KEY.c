#include "key.h"
#include "gpio.h"

#define KEY_ACTIVE_COUNT 3U

// 按键状态枚举
typedef enum {
    KEY_STATE_IDLE = 0,      // 空闲状态
    KEY_STATE_PRESS_DETECT,  // 按下检测
    KEY_STATE_PRESSED,       // 已按下
    KEY_STATE_RELEASE        // 释放检测
} Key_State;

// 按键信息结构体
typedef struct {
    Key_State state;         // 当前状态
    uint32_t press_time;     // 按下时间戳
    uint32_t debounce_time;  // 消抖时间戳
    uint8_t key_id;          // 按键ID
    uint8_t is_valid;        // 按键是否有效
} Key_Info;



// 按键对象数组
static Key_Info keys[4];


// 按键事件队列
static Key_Value key_event = KEY_NONE;

// 按键GPIO映射
static GPIO_TypeDef* key_ports[] = {
    KEY1_GPIO_Port,  // KEY1 - PB
    KEY2_GPIO_Port,  // KEY2 - PB  
    KEY3_GPIO_Port,  // KEY3 - PB
    KEY4_GPIO_Port   // KEY4 - PC
};

static uint16_t key_pins[] = {
    KEY1_Pin,  // KEY1
    KEY2_Pin,  // KEY2
    KEY3_Pin,  // KEY3
    KEY4_Pin   // KEY4
};

#define KEY_PRESSED_LEVEL  GPIO_PIN_RESET
#define KEY_RELEASE_LEVEL  GPIO_PIN_SET

/**
  * @brief  按键初始化
  */
void Key_Init(void)
{
    for(uint8_t i = 0U; i < KEY_ACTIVE_COUNT; i++) {
        keys[i].state = KEY_STATE_IDLE;
        keys[i].press_time = 0;
        keys[i].debounce_time = 0;
        keys[i].key_id = i;
        keys[i].is_valid = 0;
    }
    key_event = KEY_NONE;
}

/**
  * @brief  读取按键物理状态
  */
static uint8_t Key_ReadPhysicalState(uint8_t key_index)
{
    // 读取GPIO状态，假设按键按下为低电平
    return HAL_GPIO_ReadPin(key_ports[key_index], key_pins[key_index]);
}

/**
  * @brief  设置按键事件
  */
static void Key_SetEvent(Key_Value event)
{
    key_event = event;
}

/**
  * @brief  按键扫描状态机
  */
void Key_Scan(void)
{
    static uint32_t last_scan_time = 0;
    uint32_t current_time = HAL_GetTick();
    
    // 定时扫描
    if(current_time - last_scan_time < KEY_SCAN_INTERVAL) {
        return;
    }
    last_scan_time = current_time;
    
    for(uint8_t i = 0U; i < KEY_ACTIVE_COUNT; i++) {
        uint8_t current_state = Key_ReadPhysicalState(i);
        
        switch(keys[i].state) {
            case KEY_STATE_IDLE:
                // 检测到按键按下（低电平）
                if(current_state == KEY_PRESSED_LEVEL) {
                    keys[i].state = KEY_STATE_PRESS_DETECT;
                    keys[i].debounce_time = current_time;
                }
                break;
                
            case KEY_STATE_PRESS_DETECT:
                // 消抖时间到，确认按键按下
                if(current_time - keys[i].debounce_time >= KEY_SHORT_PRESS_TIME) {
                    if(current_state == KEY_PRESSED_LEVEL) {
                        // 按键确实按下
                        keys[i].state = KEY_STATE_PRESSED;
                        keys[i].press_time = current_time;
                        keys[i].is_valid = 1;
                    } else {
                        // 抖动，回到空闲状态
                        keys[i].state = KEY_STATE_IDLE;
                    }
                }
                break;
                
            case KEY_STATE_PRESSED:
                // 按键仍然按下
                if(current_state == KEY_PRESSED_LEVEL) {
                    // 检测长按
                    if(keys[i].is_valid && (current_time - keys[i].press_time >= KEY_LONG_PRESS_TIME)) {
                        // 触发长按事件
                        Key_SetEvent((Key_Value)(i * 2 + 2)); // KEYx_LONG
                        keys[i].is_valid = 0; // 长按只触发一次
                    }
                } else {
                    // 按键释放
                    keys[i].state = KEY_STATE_RELEASE;
                    keys[i].debounce_time = current_time;
                }
                break;
                
            case KEY_STATE_RELEASE:
                // 释放消抖
                if(current_time - keys[i].debounce_time >= KEY_SHORT_PRESS_TIME) {
                    if(current_state == KEY_RELEASE_LEVEL) {
                        // 确认释放，触发短按事件（如果没有触发过长按）
                        if(keys[i].is_valid) {
                            Key_SetEvent((Key_Value)(i * 2 + 1)); // KEYx_SHORT
                        }
                        // 回到空闲状态
                        keys[i].state = KEY_STATE_IDLE;
                        keys[i].is_valid = 0;
                    } else {
                        // 仍然是按下状态，回到PRESSED状态
                        keys[i].state = KEY_STATE_PRESSED;
                    }
                }
                break;
        }
    }
}

/**
  * @brief  获取按键值
  */
Key_Value Key_GetValue(void)
{
    Key_Value event = key_event;
    key_event = KEY_NONE; // 清除事件
    return event;
}


