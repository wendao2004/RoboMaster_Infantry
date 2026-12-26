#include "data_transfer.h"
#include "dma.h"
#include "stmflash.h"
#include "control.h"
#include "BMI088.h"
#include "DJI_CAN_Motor.h"
#include "Dbus_DR16.h"

unsigned char data_to_send[32];

unsigned char Send_Attitude=0;//发送姿态数据标记变量
unsigned char Send_Senser=0;	//发送传感器数据标记变量
unsigned char Send_RCData=0;	//发送遥控数据标记变量
unsigned char Send_PID1=0;		//发送PID数据标记变量
unsigned int time_tick=0;			//Time计数器
unsigned char Control_Flag=0;	
//unsigned char Blue_dat[UART_RECV_LEN];		//串口3接收缓存


//DMAx的各通道配置
//这里的传输形式是固定的,这点要根据不同的情况来修改
//从存储器->外设模式/8位数据宽度/存储器增量模式
//DMA_Streamx:DMA数据流,DMA1_Stream0~7/DMA2_Stream0~7
//chx:DMA通道选择,范围:0~7
//par:外设地址
//mar:存储器地址
//ndtr:数据传输量  
void DMAUART_Send_Config(DMA_Stream_TypeDef *DMA_Streamx,u8 chx,u32 par,u32 mar,u16 ndtr)
{ 
	DMA_TypeDef *DMAx;
	u8 streamx;
	if((u32)DMA_Streamx>(u32)DMA2)//得到当前stream是属于DMA2还是DMA1
	{
		DMAx=DMA2;
		RCC->AHB1ENR|=1<<22;//DMA2时钟使能 
	}else 
	{
		DMAx=DMA1; 
 		RCC->AHB1ENR|=1<<21;//DMA1时钟使能 
	}
	while(DMA_Streamx->CR&0X01);//等待DMA可配置 
	streamx=(((u32)DMA_Streamx-(u32)DMAx)-0X10)/0X18;		//得到stream通道号
 	if(streamx>=6)DMAx->HIFCR|=0X3D<<(6*(streamx-6)+16);	//清空之前该stream上的所有中断标志
	else if(streamx>=4)DMAx->HIFCR|=0X3D<<6*(streamx-4);    //清空之前该stream上的所有中断标志
	else if(streamx>=2)DMAx->LIFCR|=0X3D<<(6*(streamx-2)+16);//清空之前该stream上的所有中断标志
	else DMAx->LIFCR|=0X3D<<6*streamx;						//清空之前该stream上的所有中断标志
	
	DMA_Streamx->PAR=par;		//DMA外设地址
	DMA_Streamx->M0AR=mar;	//DMA 存储器0地址
	DMA_Streamx->NDTR=ndtr;	//传输数量
	DMA_Streamx->CR=0;			//先全部复位CR寄存器值 
	
	DMA_Streamx->CR|=1<<6;		//存储器到外设模式
	DMA_Streamx->CR|=0<<8;		//非循环模式(即使用普通模式)
	DMA_Streamx->CR|=0<<9;		//外设非增量模式
	DMA_Streamx->CR|=1<<10;		//存储器增量模式
	DMA_Streamx->CR|=0<<11;		//外设数据长度:8位
	DMA_Streamx->CR|=0<<13;		//存储器数据长度:8位
	DMA_Streamx->CR|=1<<16;		//中等优先级
	DMA_Streamx->CR|=0<<21;		//外设突发单次传输
	DMA_Streamx->CR|=0<<23;		//存储器突发单次传输
	DMA_Streamx->CR|=(u32)chx<<25;//通道选择
	//DMA_Streamx->FCR=0X21;	//FIFO控制寄存器
} 
//开启一次DMA传输
//DMA_Streamx:DMA数据流,DMA1_Stream0~7/DMA2_Stream0~7 
//ndtr:数据传输量  
void DMAUART_Enable(DMA_Stream_TypeDef *DMA_Streamx,u16 ndtr)
{
	DMA_Streamx->CR&=~(1<<0); 	//关闭DMA传输 
	while(DMA_Streamx->CR&0X1);	//确保DMA可以被设置  
	DMA_Streamx->NDTR=ndtr;		//DMA 存储器0地址 
	DMA_Streamx->CR|=1<<0;		//开启DMA传输
}

extern short int CarYawNowAngle;
/////////////////////////////////////////////////////////////////////////////////////////////
void Data_Send_Attitude(void)
{
//	u8 sum;
	u8 point;	 
	s16 angle;	
	point=0;
//	data_to_send[point++] = 0xAA;data_to_send[point++] = 0xAA;data_to_send[point++] = 0x01;data_to_send[point++] = 0;
	
//	angle = (s16)(Pitch*100);	data_to_send[point++] = angle>>8;	data_to_send[point++] = angle&0xFF;
//	angle = (s16)(0*100);	data_to_send[point++] = angle>>8;	data_to_send[point++] = angle&0xFF;
//	angle = (s16)(0*100);	data_to_send[point++] = angle>>8;	data_to_send[point++] = angle&0xFF;
	
	/*angle = GyroMode_Ctrl_Output;data_to_send[point++] = angle>>8;	data_to_send[point++] = angle&0xFF;//
	angle = GyroMode_Ctrl_Set;data_to_send[point++] = angle>>8;	data_to_send[point++] = angle&0xFF;
	angle = RC_CtrlData.mouse_z;data_to_send[point++] = angle>>8;	data_to_send[point++] = angle&0xFF;
	
	if(ARMED == 1)	data_to_send[point++]= 0xA1;	//解锁
	else				data_to_send[point++]= 0xA0;//锁定
	data_to_send[point++]= 0xA0;
	data_to_send[3] = point-4;//数据长度
	sum=0;
	for(angle=0;angle<point;angle++)//校验和
		sum += data_to_send[angle];
	data_to_send[point++] = sum;//发送校验和*/
	/*
	if(RC_CtrlData.key_v&0x8000)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x4000)	data_to_send[point++]='1';else data_to_send[point++]='0';	
	if(RC_CtrlData.key_v&0x2000)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x1000)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x0800)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x0400)	data_to_send[point++]='1';else data_to_send[point++]='0';	
	if(RC_CtrlData.key_v&0x0200)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x0100)	data_to_send[point++]='1';else data_to_send[point++]='0';	
	if(RC_CtrlData.key_v&0x0080)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x0040)	data_to_send[point++]='1';else data_to_send[point++]='0';	
	if(RC_CtrlData.key_v&0x0020)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x0010)	data_to_send[point++]='1';else data_to_send[point++]='0';		
	if(RC_CtrlData.key_v&0x0008)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x0004)	data_to_send[point++]='1';else data_to_send[point++]='0';	
	if(RC_CtrlData.key_v&0x0002)	data_to_send[point++]='1';else data_to_send[point++]='0';
	if(RC_CtrlData.key_v&0x0001)	data_to_send[point++]='1';else data_to_send[point++]='0';		
	data_to_send[point++]='\r'; data_to_send[point++]='\n';	
	*/
	angle=CarYawNowAngle;
	if(angle<0)
	{
		angle=0-angle;
		data_to_send[point++]='-';
	}
	data_to_send[point++]=(angle/10000%10)+48;
	data_to_send[point++]=(angle/1000%10)+48;
	data_to_send[point++]=(angle/100%10)+48;
	data_to_send[point++]=(angle/10%10)+48;
	data_to_send[point++]=(angle%10)+48;
	data_to_send[point++]=0x0D;	data_to_send[point++]=0x0A;
	while(1)
	{
		if(DMA2->HISR&(1<<27))	//等待DMA2_Steam7传输完成
		{DMA2->HIFCR|=1<<27;	break; }//清除DMA2_Steam7传输完成标志
	}
	USART1->CR3=1<<7;           //使能串口1的DMA发送       
	DMAUART_Enable(DMA2_Stream7,point);//开始一次DMA传输！	 
//	for(angle=0;angle<point;angle++)//校验和
//		Usart1_SendChar(data_to_send[angle]);
}
/*
void Data_Send_PID1(void)
{
	u8 sum,point;
	u16 temp;
	point=0;
	data_to_send[point++]=0xAA;data_to_send[point++]=0xAA;data_to_send[point++]=0x10;data_to_send[point++]=0;	
	temp = PID_ROL.Pdat; 	data_to_send[point++]=temp>>8; 	data_to_send[point++]=temp&0xFF;
	temp = PID_ROL.Idat;	data_to_send[point++]=temp>>8; 	data_to_send[point++]=temp&0xFF;
	temp = PID_ROL.Ddat;	data_to_send[point++]=temp>>8;	data_to_send[point++]=temp&0xFF;
	
	temp = PID_PIT.Pdat;	data_to_send[point++]=temp>>8;	data_to_send[point++]=temp&0xFF;
	temp = PID_PIT.Idat;	data_to_send[point++]=temp>>8;	data_to_send[point++]=temp&0xFF;
	temp = PID_PIT.Ddat;	data_to_send[point++]=temp>>8;	data_to_send[point++]=temp&0xFF;
	
	temp = PID_YAW.Pdat;	data_to_send[point++]=temp>>8;	data_to_send[point++]=temp&0xFF;
	temp = PID_YAW.Idat;	data_to_send[point++]=temp>>8;	data_to_send[point++]=temp&0xFF;
	temp = PID_YAW.Ddat;	data_to_send[point++]=temp>>8;	data_to_send[point++]=temp&0xFF;
	data_to_send[3] = point-4;//数据长度
	sum=0;
	for(temp=0;temp<point;temp++)//校验和
		sum += data_to_send[temp];
	data_to_send[point++] = sum;//发送校验和

	for(temp=0;temp<point;temp++)//校验和
		USART3_SendData(data_to_send[temp]);
}

void Send_Data(void)
{
	if(Send_PID1)
	{
		Send_PID1 = 0; 	
		Data_Send_PID1();	//发送PID
		Send_Attitude = 0;	
	}
	else if(Send_Attitude)
	{
		Send_Attitude = 0;
		Data_Send_Attitude();	//发送姿态
	}
}


////写入GYRO_OFFSET值
////20~24 PID
void Flash_Save_GyroOffset(void)
{
	u8 point1=0;
	unsigned char GyroOffset_data[20];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + GYRO_OFFSET_FLASHADR, (u32*)GyroOffset_data, 20);

// 	GyroOffset_data[point1++] = (u8)((Gyro_offset[0]>>24)&0xFF);	
//	GyroOffset_data[point1++] = (u8)((Gyro_offset[0]>>16)&0xFF);	
//	GyroOffset_data[point1++] = (u8)((Gyro_offset[0]>>8)&0xFF);	
//	GyroOffset_data[point1++] = (u8)(Gyro_offset[0]&0xFF);

//  GyroOffset_data[point1++] = (u8)((Gyro_offset[1]>>24)&0xFFFF);
//	GyroOffset_data[point1++] = (u8)((Gyro_offset[1]>>16)&0xFFFF);
//	GyroOffset_data[point1++] = (u8)((Gyro_offset[1]>>8)&0xFFFF);
//	GyroOffset_data[point1++] = (u8)(Gyro_offset[1]&0xFFFF);

// 	GyroOffset_data[point1++] = (u8)((Gyro_offset[2]>>24)&0xFFFF);
//	GyroOffset_data[point1++] = (u8)((Gyro_offset[2]>>16)&0xFFFF);
//	GyroOffset_data[point1++] = (u8)((Gyro_offset[2]>>8)&0xFFFF);
//	GyroOffset_data[point1++] = (u8)(Gyro_offset[2]&0xFFFF);

	//写入Flash数据
	STMFLASH_Write(FLASH_SAVE_ADDR + GYRO_OFFSET_FLASHADR,(u32*)GyroOffset_data,20);
}

//读出GYRO_OFFSET值
//20~24 PID
void Flash_Read_GyroOffset(void)
{
	u8 point2=0;
	unsigned char GyroOffset_readdata[20];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + GYRO_OFFSET_FLASHADR,(u32*)GyroOffset_readdata,20);
	
//	Gyro_offset[0]=(long)GyroOffset_readdata[point2++];
//	Gyro_offset[0]=(Gyro_offset[0]<<8 )| (long)GyroOffset_readdata[point2++];
//	Gyro_offset[0]=(Gyro_offset[0]<<8 )| (long)GyroOffset_readdata[point2++];
//	Gyro_offset[0]=(Gyro_offset[0]<<8 )| (long)GyroOffset_readdata[point2++];
//	
//	Gyro_offset[1]=(long)GyroOffset_readdata[point2++];
//	Gyro_offset[1]=(Gyro_offset[1]<<8 )| (long)GyroOffset_readdata[point2++];
//	Gyro_offset[1]=(Gyro_offset[1]<<8 )| (long)GyroOffset_readdata[point2++];
//	Gyro_offset[1]=(Gyro_offset[1]<<8 )| (long)GyroOffset_readdata[point2++];
//	
//	Gyro_offset[2]=(long)GyroOffset_readdata[point2++];
//	Gyro_offset[2]=(Gyro_offset[2]<<8 )| (long)GyroOffset_readdata[point2++];
//	Gyro_offset[2]=(Gyro_offset[2]<<8 )| (long)GyroOffset_readdata[point2++];
//	Gyro_offset[2]=(Gyro_offset[2]<<8 )| (long)GyroOffset_readdata[point2++];
}
//////////////////////////////////////////////////////////////////////////////////////////////////////
////写入ACC_OFFSET值
////24~28 PID
void Flash_Save_AccOffset(void)//保存数据
{
	u8 point3=0;
	unsigned char AccOffset_data[10];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + ACC_OFFSET_FLASHADR, (u32*)AccOffset_data,20);

//	AccOffset_data[point3++] = (u8)((Accel_offset[0]>>24)&0xFFFF);	
//	AccOffset_data[point3++] = (u8)((Accel_offset[0]>>16)&0xFFFF);
//	AccOffset_data[point3++] = (u8)((Accel_offset[0]>>8)&0xFFFF);
//	AccOffset_data[point3++] = (u8)(Accel_offset[0]&0xFFFF);

//	AccOffset_data[point3++] = (u8)((Accel_offset[1]>>24)&0xFFFF);	
//	AccOffset_data[point3++] = (u8)((Accel_offset[1]>>16)&0xFFFF);
//	AccOffset_data[point3++] = (u8)((Accel_offset[1]>>8)&0xFFFF);
//	AccOffset_data[point3++] = (u8)(Accel_offset[1]&0xFFFF);

//	AccOffset_data[point3++] = (u8)((Accel_offset[2]>>24)&0xFFFF);	
//	AccOffset_data[point3++] = (u8)((Accel_offset[2]>>16)&0xFFFF);
//	AccOffset_data[point3++] = (u8)((Accel_offset[2]>>8)&0xFFFF);
//	AccOffset_data[point3++] = (u8)(Accel_offset[2]&0xFFFF);

	//写入Flash数据
	STMFLASH_Write(FLASH_SAVE_ADDR + ACC_OFFSET_FLASHADR,(u32*)AccOffset_data,20);
}
//读出ACC_OFFSET值
//24~28 PID
void Flash_Read_AccOffset(void)//保存数据
{
	u8 point4=0;
	unsigned char AccOffset_readdata[20];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + ACC_OFFSET_FLASHADR, (u32*)AccOffset_readdata,20);

//	Accel_offset[0]=(int)AccOffset_readdata[point4++];
//	Accel_offset[0]=(Accel_offset[0]<<8 )| (int)AccOffset_readdata[point4++];
//	Accel_offset[0]=(Accel_offset[0]<<8 )| (int)AccOffset_readdata[point4++];
//	Accel_offset[0]=(Accel_offset[0]<<8 )| (int)AccOffset_readdata[point4++];
//		
//	Accel_offset[1]=(int)AccOffset_readdata[point4++];
//	Accel_offset[1]=(Accel_offset[1]<<8 )| (int)AccOffset_readdata[point4++];
//	Accel_offset[1]=(Accel_offset[1]<<8 )| (int)AccOffset_readdata[point4++];
//	Accel_offset[1]=(Accel_offset[1]<<8 )| (int)AccOffset_readdata[point4++];
//	
//	Accel_offset[2]=(int)AccOffset_readdata[point4++];
//	Accel_offset[2]=(Accel_offset[2]<<8 )| (int)AccOffset_readdata[point4++];
//	Accel_offset[2]=(Accel_offset[2]<<8 )| (int)AccOffset_readdata[point4++];
//	Accel_offset[2]=(Accel_offset[2]<<8 )| (int)AccOffset_readdata[point4++];
}
//////////////////////////////////////////////////////////////////////////////////////
//写入PID值
void Flash_Save_PID(void)
{
	u8 point5=0;
	unsigned short int PIDflash_data[10];	
	
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + PID_FLASHADR ,(u32*)PIDflash_data,10);
	
//	PIDflash_data[point5++] = (s16)(PID_ROL.Pdat);
//	PIDflash_data[point5++] = (s16)(PID_ROL.Idat);
//	PIDflash_data[point5++] = (s16)(PID_ROL.Ddat);
//	
//	PIDflash_data[point5++] = (s16)(PID_PIT.Pdat);
//	PIDflash_data[point5++] = (s16)(PID_PIT.Idat);
//	PIDflash_data[point5++] = (s16)(PID_PIT.Ddat);
//	
//	PIDflash_data[point5++] = (s16)(PID_YAW.Pdat);
//	PIDflash_data[point5++] = (s16)(PID_YAW.Idat);
//	PIDflash_data[point5++] = (s16)(PID_YAW.Ddat);
	
	//写入Flash数据
	STMFLASH_Write(FLASH_SAVE_ADDR + PID_FLASHADR ,(u32*)PIDflash_data,10);

}

//读取Flash里的的PID值
void Flash_Read_PID(void)
{
	u8 point6=0;
	unsigned short int PIDflash_readdata[10];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + PID_FLASHADR ,(u32*)PIDflash_readdata,10);
	
	//读出当前PID值
//	PID_ROL.Pdat = (float)PIDflash_readdata[point6++];
//	PID_ROL.Idat = (float)PIDflash_readdata[point6++];
//	PID_ROL.Ddat = (float)PIDflash_readdata[point6++];
//	
//	PID_PIT.Pdat = (float)PIDflash_readdata[point6++];
//	PID_PIT.Idat = (float)PIDflash_readdata[point6++];
//	PID_PIT.Ddat = (float)PIDflash_readdata[point6++];
//	
//	PID_YAW.Pdat = (float)PIDflash_readdata[point6++];
//	PID_YAW.Idat = (float)PIDflash_readdata[point6++];
//	PID_YAW.Ddat = (float)PIDflash_readdata[point6++];
}

//写入安全角度值
void Flash_Save_SafeAngle(void)
{
	u8 point7=0;
	unsigned short int SafeAngle_data[10];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + SAFEANGLE_FLASHADR ,(u32*)SafeAngle_data,10);
	
//	SafeAngle_data[point7++] =Front_SafeAngle;	
//	SafeAngle_data[point7++] =Back_SafeAngle;
//	SafeAngle_data[point7++] =Machine_BalanceAngle;
	
	//写入Flash数据
	STMFLASH_Write(FLASH_SAVE_ADDR + SAFEANGLE_FLASHADR ,(u32*)SafeAngle_data,10);	
}

//读取Flash里的的PID值
void Flash_Read_SafeAngle(void)
{
	u8 point8=0;
	unsigned short int SafeAngle_readdata[10];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + SAFEANGLE_FLASHADR ,(u32*)SafeAngle_readdata,10);
	
//	Front_SafeAngle=SafeAngle_readdata[point8++];
//	Back_SafeAngle=SafeAngle_readdata[point8++];
//	Machine_BalanceAngle=SafeAngle_readdata[point8++];
}




void Flash_Save_VoltWarn(void)//写入低电压报警值
{
	u8 point11=0;
	unsigned short int VoltWarn_data[10];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + VOLTWARN_FLASHADR ,(u32*)VoltWarn_data,10);
	
//	VoltWarn_data[point11++] =VoltLowWarn;	
	//写入Flash数据
	STMFLASH_Write(FLASH_SAVE_ADDR + VOLTWARN_FLASHADR ,(u32*)VoltWarn_data,10);	
}
void Flash_Read_VoltWarn(void)//读取低电压报警值
{
	u8 point12=0;
	unsigned short int VoltWarn_readdata[10];
	//读出Flash数据
	STMFLASH_Read(FLASH_SAVE_ADDR + VOLTWARN_FLASHADR ,(u32*)VoltWarn_readdata,10);
	
//	VoltLowWarn=VoltWarn_readdata[point12++];
//	if(VoltLowWarn>120 || VoltLowWarn<65) VoltLowWarn=70;
}*/
void Flash_Save_Delay(void)
{
	EXTI->IMR&=~(1<<3);//  关闭启line BITx上的中断
	delay_ms(900);
	EXTI->IMR|=1<<3;//  开启line BITx上的中断
}

