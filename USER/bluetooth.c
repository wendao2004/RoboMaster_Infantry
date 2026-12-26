
#include "sys.h"
#include "delay.h"   
#include "key.h"
#include "timer.h"
#include "usart.h"	
#include "led.h" 
#include "DJI_CAN_Motor.h"
#include "Control.h"
#include "dma.h"
#include "usart.h"	  
#include "bluetooth.h"	

unsigned char BlueCK=0;									//蓝牙信号检测
unsigned char Blue_dat[UART_RECV_LEN];	//串口3接收缓存
short int Blue_RC[4];										//解析的遥控数值


void BlueTooth_Receive(void)
{
	unsigned short int startx,nx;
	unsigned char CMD_Buf[BLUE_CMD_LEN];
	
	for(startx=0;startx<UART_RECV_LEN-1;startx++)//搜索帧头
	{
		if( (Blue_dat[startx]==0xAA )&& (Blue_dat[startx+1]==0xAA))	//找到帧头
		{
			
			BlueCK=51;//DMA_Count0=startx;
			Blue_dat[startx]=0;Blue_dat[startx+1]=0;//清除帧头
			break; //找到有效帧
		}
	}
	if(BlueCK!=51)
	{	
		if(BlueCK>0) BlueCK--;
		else 
		{
			Blue_RC[2]=0;Blue_RC[1]=0;Blue_RC[0]=0;
		}
		return;
	}
//////////////////////////////////////////////////
	BlueCK=50;
	for(nx=0;startx<UART_RECV_LEN && nx<BLUE_CMD_LEN;startx++)
	{
		CMD_Buf[nx++]=Blue_dat[startx];
	}
	for(startx=0;nx<BLUE_CMD_LEN;nx++)
	{
		CMD_Buf[nx]=Blue_dat[startx++];
	}
//////////////////////////////////////////////////////////////	
	/*if(CMD_Buf[2]&0x80)	//为负数
		Blue_RC[2]=0-(256-CMD_Buf[2]);
	else	
		Blue_RC[2]=CMD_Buf[2];
	
	if(CMD_Buf[4]&0x80)	//为负数
		Blue_RC[1]=0-(256-CMD_Buf[4]);
	else
		Blue_RC[1]=CMD_Buf[4];

	if(CMD_Buf[5]&0x80)	//为负数
		Blue_RC[0]=0-(256-CMD_Buf[5]);
	else
		Blue_RC[0]=CMD_Buf[5];
	*/
	
	if(CMD_Buf[2]&0x80)	//为负数
		Blue_RC[0]=0-(256-CMD_Buf[2]);
	else	
		Blue_RC[0]=CMD_Buf[2];

	if(CMD_Buf[3]&0x80)	//为负数
		Blue_RC[1]=0-(256-CMD_Buf[3]);
	else	
		Blue_RC[1]=CMD_Buf[3];

	if(CMD_Buf[4]&0x80)	//为负数
		Blue_RC[2]=0-(256-CMD_Buf[4]);
	else	
		Blue_RC[2]=CMD_Buf[4];	
	
	if(CMD_Buf[5]&0x80)	//为负数
		Blue_RC[3]=0-(256-CMD_Buf[5]);
	else	
		Blue_RC[3]=CMD_Buf[5];	
}



