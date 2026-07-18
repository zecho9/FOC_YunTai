#include "usb_cdc_app.h"

#include "lcd.h"
#include "lcd_init.h"
#include "stm32g4xx_hal.h"

#include <stdio.h>
#include <string.h>

static uint8_t periodic_tx_buffer[64];
static uint8_t echo_tx_buffer[256];
static uint32_t last_tick_ms = 0U;
static uint32_t counter = 0U;
static uint32_t echo_pending_len = 0U;

#define USB_LCD_FONT_SIZE 16U
#define USB_LCD_CHAR_W (USB_LCD_FONT_SIZE / 2U)
#define USB_LCD_MAX_COLS (LCD_W / USB_LCD_CHAR_W)
#define USB_LCD_MAX_ROWS (LCD_H / USB_LCD_FONT_SIZE)

static char lcd_rx_buffer[USB_LCD_MAX_COLS * USB_LCD_MAX_ROWS + 1U];
static volatile uint8_t lcd_rx_pending = 0U;

static void USB_LCD_ShowWrapped(const char *text)
{
  uint16_t row = 0U;
  const char *p = text;

  LCD_Fill(0, 0, LCD_W, LCD_H, WHITE);

  while ((*p != '\0') && (row < USB_LCD_MAX_ROWS))
  {
    char line[USB_LCD_MAX_COLS + 1U];
    uint16_t len = 0U;

    while ((len < USB_LCD_MAX_COLS) && (p[len] != '\0'))
    {
      if ((p[len] == '\r') || (p[len] == '\n'))
      {
        break;
      }
      line[len] = p[len];
      len++;
    }

    line[len] = '\0';
    LCD_ShowString(0, (u16)(row * USB_LCD_FONT_SIZE), (const u8 *)line,
                   BLACK, WHITE, USB_LCD_FONT_SIZE, 0);

    p += len;
    while ((*p == '\r') || (*p == '\n'))
    {
      p++;
    }

    row++;
  }
}

void USB_CDC_App_Init(void)
{
  last_tick_ms = HAL_GetTick();
  counter = 0U;
  lcd_rx_buffer[0] = '\0';
  lcd_rx_pending = 0U;
}

void USB_CDC_App_Task(void)
{
  if (lcd_rx_pending != 0U)
  {
    lcd_rx_pending = 0U;
    USB_LCD_ShowWrapped(lcd_rx_buffer);
  }

  if (echo_pending_len > 0U)
  {
    if (CDC_Transmit_FS(echo_tx_buffer, (uint16_t)echo_pending_len) == USBD_OK)
    {
      echo_pending_len = 0U;
    }
  }

  if ((HAL_GetTick() - last_tick_ms) >= 1000U)
  {
    int len = snprintf((char *)periodic_tx_buffer, sizeof(periodic_tx_buffer),
                       "USB CDC %lu\r\n", (unsigned long)counter++);

    last_tick_ms += 1000U;

    if (len > 0)
    {
      (void)CDC_Transmit_FS(periodic_tx_buffer, (uint16_t)len);
    }
  }
}

void USB_CDC_App_OnReceive(const uint8_t *data, uint32_t length)
{
  uint32_t copy_len = length;
  uint32_t i = 0U;
  uint32_t out = 0U;

  if (copy_len > sizeof(echo_tx_buffer))
  {
    copy_len = sizeof(echo_tx_buffer);
  }

  if (copy_len > 0U)
  {
    memcpy(echo_tx_buffer, data, copy_len);
    echo_pending_len = copy_len;
  }

  if (copy_len > 0U)
  {
    for (i = 0U; (i < copy_len) && (out < (sizeof(lcd_rx_buffer) - 1U)); i++)
    {
      uint8_t ch = data[i];
      if ((ch == '\r') || (ch == '\n'))
      {
        break;
      }
      if (ch < 0x20U || ch > 0x7EU)
      {
        ch = (uint8_t)'.';
      }
      lcd_rx_buffer[out++] = (char)ch;
    }
    lcd_rx_buffer[out] = '\0';
    lcd_rx_pending = 1U;
  }
}
