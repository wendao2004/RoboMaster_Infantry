/**
 * @file Dbus_DR16.h
 * @brief DR16遥控器DBUS协议头文件
 * @note  定义遥控器数据结构和相关函数声明
 */

#ifndef _DBUS_DR16_H_
#define _DBUS_DR16_H_

#include "sys.h"

#define DBUS_DATA_LEN 18
#define DBUS_DMA_STREAM DMA1_Stream2

/**
 * @brief 遥控器数据结构体
 * @note  存储DR16遥控器的所有通道和按键数据
 */
typedef struct __attribute__((packed))
{
    short int rc_ch0;
    short int rc_ch1;
    short int rc_ch2;
    short int rc_ch3;
    u8 rc_s1;
    u8 rc_s2;
    u16 rc_wheel;

    short int mouse_x;
    short int mouse_y;
    short int mouse_z;
    u8 mouse_press_l;
    u8 mouse_press_r;

    u16 key_v;

} RC_Ctl_t;

extern short int Rc0;
extern short int Rc1;
extern short int Rc2;
extern short int Rc3;
extern u8 FrictionSW;
extern u16 ShootSW;
extern u8 RotateSW;
extern u8 DialSW_Active;
extern u16 Return180_Delay;
extern u8 Return180_Flag;
extern float Return180_Angle;

extern unsigned char Level_set;

extern u8 Dbus_buf[2][DBUS_DATA_LEN];
extern u16 RC_OffLine;
extern RC_Ctl_t RC_CtrlData;

void Dbus_DR16_Init(void);
void usart3_init(u32 pclk2, u32 bound);
void uart4_init(u32 pclk2, u32 bound);
void Dbus_DMA_Config(DMA_Stream_TypeDef *DMA_Streamx, u8 chx, u32 par, u32 mar0, u32 mar1, u16 ndtr);
u8 RemoteDataProcess(u8 *pData);
void Dbus_DR16_Resync(void);

extern u16 Dbus_BadFrameCnt;	/* 被判为错位/非法而丢弃的DBUS帧计数 */
extern u16 Dbus_ResyncCnt;		/* 长阻塞后重新对齐DBUS接收的次数 */
extern u16 Dbus_GoodFrameCnt;	/* 通过检查的合法帧计数 */
extern u8  Dbus_LastBad[18];	/* 最近一帧被丢弃的原始数据(调试用) */

void Control_Transform(void);

#endif
