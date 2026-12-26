#include "usbd_cdc_core.h"
#include "usbd_usr.h"
#include "usb_conf.h"
#include "usbd_desc.h"
#include "usbd_cdc_vcp.h"
#include "USB.h"
#include <stdio.h>
#include <string.h>

__ALIGN_BEGIN USB_OTG_CORE_HANDLE USB_OTG_dev __ALIGN_END;

uint8_t USB_ReceiveBuff[20];
static char vofa_txbuf[600];

void USB_Init(void)
{
	USBD_Init(&USB_OTG_dev, USB_OTG_FS_CORE_ID, &USR_desc, &USBD_CDC_cb, &USR_cb);
}

void USB_Send(uint8_t *Data, uint32_t Len)
{
	VCP_fops.pIf_DataTx(Data, Len);
}

void USB_Receive(uint8_t Data, uint32_t Index)
{
	USB_ReceiveBuff[Index] = Data;
}

/* VOFA+ FireWater协议: 逗号分隔的float值 + 换行符 */
void vofa_send_float(float *data, uint8_t count)
{
	int pos = 0;
	for(uint8_t i = 0; i < count; i++)
	{
		if(i > 0) vofa_txbuf[pos++] = ',';
		pos += sprintf(&vofa_txbuf[pos], "%.2f", data[i]);
	}
	vofa_txbuf[pos++] = '\n';
	USB_Send((uint8_t *)vofa_txbuf, pos);
}

/* VOFA+ FireWater协议: 整数版本 */
void vofa_send_int(int *data, uint8_t count)
{
	int pos = 0;
	for(uint8_t i = 0; i < count; i++)
	{
		if(i > 0) vofa_txbuf[pos++] = ',';
		pos += sprintf(&vofa_txbuf[pos], "%d", data[i]);
	}
	vofa_txbuf[pos++] = '\n';
	USB_Send((uint8_t *)vofa_txbuf, pos);
}

void vofa_send_str(const char *str)
{
	USB_Send((uint8_t *)str, strlen(str));
}

/* USB OTG FS 中断处理函数 - C板micro USB口 */
extern uint32_t USBD_OTG_ISR_Handler(USB_OTG_CORE_HANDLE *pdev);
void OTG_FS_IRQHandler(void)
{
	USBD_OTG_ISR_Handler(&USB_OTG_dev);
}
