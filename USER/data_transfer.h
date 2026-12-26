#ifndef _DATA_TRANSFER_H_
#define _DATA_TRANSFER_H_
#include "sys.h"
#include "control.h"
#include "led.h"
#include "usart.h"
#include "delay.h"

#define DATA_TRANSFER_USE_USART



//extern int LeftKnob,RightKnob;	//左右轮旋转脉冲计数

extern unsigned char Send_Attitude;//发送姿态数据标记变量
extern unsigned char Send_Senser;	//发送传感器数据标记变量
extern unsigned char Send_RCData;	//发送遥控数据标记变量
extern unsigned char Send_PID1;		//发送PID数据标记变量
extern unsigned int time_tick;				//Time计数器
extern unsigned char Control_Flag;	
extern unsigned char data_to_send[32];

void Data_Send_Attitude(void);	
void Data_Send_PID1(void);
void Send_Data(void);

#define GYRO_OFFSET_FLASHADR	0
#define ACC_OFFSET_FLASHADR		20
#define PID_FLASHADR					40
#define SAFEANGLE_FLASHADR		60
#define LANGUAGE_FLASHADR			80
#define VOLTWARN_FLASHADR			90

void DMAUART_Send_Config(DMA_Stream_TypeDef *DMA_Streamx,u8 chx,u32 par,u32 mar,u16 ndtr);
void DMAUART_Enable(DMA_Stream_TypeDef *DMA_Streamx,u16 ndtr);
void Flash_Save_GyroOffset(void);
void Flash_Read_GyroOffset(void);
void Flash_Save_AccOffset(void);
void Flash_Read_AccOffset(void);
void Flash_Save_PID(void);//写入PID值
void Flash_Read_PID(void);//读取Flash里的的PID值
void Flash_Save_SafeAngle(void);//写入安全角度值
void Flash_Read_SafeAngle(void);//读取安全角度值
void Flash_Save_Language(void);//写入语言
void Flash_Read_Language(void);//读取语言

void Flash_Save_VoltWarn(void);//写入低电压报警值
void Flash_Read_VoltWarn(void);//读取低电压报警值

void Flash_Save_Delay(void);
#endif
