#ifndef __LCD_INIT_H
#define __LCD_INIT_H

#include "main.h"  // 修改为包含main.h
#include "stm32g4xx_hal.h"

#define USE_HORIZONTAL 3  //设置横屏或者竖屏显示 0或1为竖屏 2或3为横屏


#if USE_HORIZONTAL==0||USE_HORIZONTAL==1
#define LCD_W 80
#define LCD_H 160
#else
#define LCD_W 160
#define LCD_H 80
#endif

//-----------------LCD端口定义---------------- 
// 根据main.h中的定义修改引脚

#define LCD_SCLK_Clr() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET)  // SCLK使用SHCP引脚
#define LCD_SCLK_Set() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET)

#define LCD_MOSI_Clr() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET)    // MOSI使用DS引脚
#define LCD_MOSI_Set() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET)

#define LCD_RES_Clr()  HAL_GPIO_WritePin(GPIOA, LCD_REST_Pin, GPIO_PIN_RESET)  // RESET
#define LCD_RES_Set()  HAL_GPIO_WritePin(GPIOA, LCD_REST_Pin, GPIO_PIN_SET)

#define LCD_DC_Clr()   HAL_GPIO_WritePin(GPIOA, LCD_RS_Pin, GPIO_PIN_RESET)    // DC/RS
#define LCD_DC_Set()   HAL_GPIO_WritePin(GPIOA, LCD_RS_Pin, GPIO_PIN_SET)
 		     
#define LCD_CS_Clr()   HAL_GPIO_WritePin(GPIOA, LCD_CS_Pin, GPIO_PIN_RESET)    // CS
#define LCD_CS_Set()   HAL_GPIO_WritePin(GPIOA, LCD_CS_Pin, GPIO_PIN_SET)

#define LCD_BLK_Clr()  HAL_GPIO_WritePin(GPIOA, LEDA_Pin, GPIO_PIN_RESET)      // 背光
#define LCD_BLK_Set()  HAL_GPIO_WritePin(GPIOA, LEDA_Pin, GPIO_PIN_SET)

#define LCD_COLOR_SWAP_BYTES 0

void LCD_GPIO_Init(void);//初始化GPIO
void LCD_Writ_Bus(uint8_t dat);//模拟SPI时序
void LCD_WR_DATA8(uint8_t dat);//写入一个字节
void LCD_WR_DATA(uint16_t dat);//写入两个字节
void LCD_WR_COLOR(uint16_t color);//写入RGB565颜色数据
void LCD_WR_REG(uint8_t dat);//写入一个指令
void LCD_Address_Set(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2);//设置坐标函数
void LCD_Init(void);//LCD初始化

#endif

