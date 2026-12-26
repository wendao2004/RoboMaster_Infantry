#ifndef __USB_H
#define __USB_H

#include <stdint.h>

extern uint8_t USB_ReceiveBuff[];

void USB_Init(void);
void USB_Send(uint8_t *Data, uint32_t Len);
void USB_Receive(uint8_t Data, uint32_t Index);
void vofa_send_float(float *data, uint8_t count);
void vofa_send_int(int *data, uint8_t count);
void vofa_send_str(const char *str);

#endif
