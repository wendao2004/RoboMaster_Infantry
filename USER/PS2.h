/***************************************************************************************************
 * 文件名称: PS2.h
 * 功能描述: PS2遥控器驱动接口
 ***************************************************************************************************/

#ifndef __PS2_H__
#define __PS2_H__

#include "sys.h"
#include "delay.h"

#define PSB_SELECT      1
#define PSB_L3          2
#define PSB_R3          3
#define PSB_START       4
#define PSB_PAD_UP      5
#define PSB_PAD_RIGHT   6
#define PSB_PAD_DOWN    7
#define PSB_PAD_LEFT    8
#define PSB_L2          9
#define PSB_R2          10
#define PSB_L1          11
#define PSB_R1          12
#define PSB_TRIANGLE    13
#define PSB_CIRCLE      14
#define PSB_CROSS       15
#define PSB_SQUARE      16

#define PSS_LX          7
#define PSS_LY          8
#define PSS_RX          5
#define PSS_RY          6

void PS2_Init(void);
void PS2_ReadData(void);
void PS2_Poll(void);
void PS2_ClearData(void);
u8 PS2_AnologData(u8 index);
u8 PS2_ButtonPressed(u8 button_id);
u8 PS2_ButtonHeld(u8 button_id);

extern u8 PS2_Data[9];
extern u16 PS2_ButtonMask;
extern u16 PS2_PressFlag;
extern u8 PS2_Online;

#endif
