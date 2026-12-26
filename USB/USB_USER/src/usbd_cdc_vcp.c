/**
  * @file  usbd_cdc_vcp.c
  * @brief CDC Virtual COM Port - pure USB (no physical UART bridge)
  */
#include "usbd_cdc_vcp.h"
#include "USB.h"

typedef struct {
  uint32_t bitrate;
  uint8_t  format;
  uint8_t  paritytype;
  uint8_t  datatype;
} LINE_CODING;

static LINE_CODING linecoding = {
  115200, 0x00, 0x00, 0x08
};

extern uint8_t  APP_Rx_Buffer[];
extern uint32_t APP_Rx_ptr_in;

static uint16_t VCP_Init(void);
static uint16_t VCP_DeInit(void);
static uint16_t VCP_Ctrl(uint32_t Cmd, uint8_t *Buf, uint32_t Len);
static uint16_t VCP_DataTx(uint8_t *Buf, uint32_t Len);
static uint16_t VCP_DataRx(uint8_t *Buf, uint32_t Len);

CDC_IF_Prop_TypeDef VCP_fops = {
  VCP_Init,
  VCP_DeInit,
  VCP_Ctrl,
  VCP_DataTx,
  VCP_DataRx
};

static uint16_t VCP_Init(void)    { return USBD_OK; }
static uint16_t VCP_DeInit(void)  { return USBD_OK; }

static uint16_t VCP_Ctrl(uint32_t Cmd, uint8_t *Buf, uint32_t Len)
{
  switch (Cmd)
  {
  case SET_LINE_CODING:
    linecoding.bitrate    = (uint32_t)(Buf[0] | (Buf[1] << 8) | (Buf[2] << 16) | (Buf[3] << 24));
    linecoding.format     = Buf[4];
    linecoding.paritytype = Buf[5];
    linecoding.datatype   = Buf[6];
    break;
  case GET_LINE_CODING:
    Buf[0] = (uint8_t)(linecoding.bitrate);
    Buf[1] = (uint8_t)(linecoding.bitrate >> 8);
    Buf[2] = (uint8_t)(linecoding.bitrate >> 16);
    Buf[3] = (uint8_t)(linecoding.bitrate >> 24);
    Buf[4] = linecoding.format;
    Buf[5] = linecoding.paritytype;
    Buf[6] = linecoding.datatype;
    break;
  default:
    break;
  }
  return USBD_OK;
}

static uint16_t VCP_DataTx(uint8_t *Buf, uint32_t Len)
{
  for (uint32_t i = 0; i < Len; i++)
  {
    APP_Rx_Buffer[APP_Rx_ptr_in++] = Buf[i];
    if (APP_Rx_ptr_in == APP_RX_DATA_SIZE)
      APP_Rx_ptr_in = 0;
  }
  return USBD_OK;
}

static uint16_t VCP_DataRx(uint8_t *Buf, uint32_t Len)
{
  for (uint32_t i = 0; i < Len; i++)
  {
    USB_Receive(*(Buf + i), i);
  }
  return USBD_OK;
}
