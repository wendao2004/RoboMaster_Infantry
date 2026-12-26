

#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H
#include "dma.h"

#define UART_RECV_LEN			16		//DMA缓存区大小
#define BLUE_CMD_LEN			8			//蓝牙APP遥控数据包大小
	  
		
extern unsigned char BlueCK;				 					//蓝牙信号检测
extern unsigned char Blue_dat[UART_RECV_LEN];	//串口3接收缓存
extern short int Blue_RC[4];									//解析的遥控数值


void BlueTooth_Receive(void);

#endif	   


/*************************************END************************************/
