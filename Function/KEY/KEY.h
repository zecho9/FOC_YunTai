#ifndef __KEY_H
#define __KEY_H

#include "main.h"

// 按键定义
typedef enum {
    KEY_NONE = 0,   // 无按键
    KEY1_SHORT,     // KEY1短按
    KEY1_LONG,      // KEY1长按  
    KEY2_SHORT,     // KEY2短按
    KEY2_LONG,      // KEY2长按
    KEY3_SHORT,     // KEY3短按
    KEY3_LONG,      // KEY3长按
    KEY4_SHORT,     // KEY4短按
    KEY4_LONG       // KEY4长按
} Key_Value;

// 按键配置
#define KEY_SHORT_PRESS_TIME  20      // 短按消抖时间 (ms)
#define KEY_LONG_PRESS_TIME   1000    // 长按时间 (ms)
#define KEY_SCAN_INTERVAL     10      // 按键扫描间隔 (ms)

// 函数声明
void Key_Init(void);
Key_Value Key_GetValue(void);
void Key_Scan(void);

#endif


