#ifndef USB_CDC_APP_H
#define USB_CDC_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void USB_CDC_App_Init(void);
void USB_CDC_App_Task(void);
void USB_CDC_App_OnReceive(const uint8_t *data, uint32_t length);

#ifdef __cplusplus
}
#endif

#endif /* USB_CDC_APP_H */
