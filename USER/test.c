#include "sys.h"
#include "delay.h"   
#include "key.h"
#include "timer.h"
#include "usart.h"	
#include "led.h" 
#include "DJI_CAN_Motor.h"
#include "DM_Motor.h"
#include "PWM_Motor.h"
#include "Control.h"
#include "dma.h"
#include "bluetooth.h"
#include "beep.h"
#include "Dbus_DR16.h"
#include "stmflash.h"
#include "Data_Transfer.h"
#include "BMI088.h"
#include "USB.h"
#include <stdio.h>

static u16 vofa_divider = 0;
static char logbuf[1024];

int main(void)
{   
	Stm32_Clock_Init(336,12,2,7);//???????,168Mhz 
	delay_init(168);						//????????  
	uart_init(84,460800);
	DMAUART_Send_Config(DMA2_Stream7,4,(u32)&USART1->DR,(u32)data_to_send,32);//DMA2,STEAM7,CH4,?????????1,??????SendBuff,?????:SEND_BUF_SIZE.
	USART1->CR3=1<<7;           //??????1??DMA????       
	DMAUART_Enable(DMA2_Stream7,16);//??????DMA????
	Dbus_DR16_Init();
	LED_Init();
	BEEP_Init();
	PID_Init();	
	CAN1_Motor_Init();
	CAN2_Motor_Init();
	PWM1_Motor_Init();
	PWM2_Motor_Init();
	USB_Init();
	RC_CtrlData.rc_ch0=0;
	RC_CtrlData.rc_ch1=0;
	RC_CtrlData.rc_ch2=0;
	RC_CtrlData.rc_ch3=0;
	LED_R=LED_ON;delay_ms(500);LED_R=LED_OFF;
	LED_B=LED_ON;delay_ms(500);LED_B=LED_OFF;
	BMI088_initial();
	delay_ms(100);
	DM2325_Init();
	delay_ms(10);
	TIM3_Int_Init(999,83);//1ms
	ARMED=1;
	BEEP_state=BEEP_SHORT2FLASH;BEEP_timetick=1;

	while(1)
	{	
		if(Tim3_Flag==1)
		{
			if(Return180_Delay>0)Return180_Delay--;		
			
			Tim3_Flag=0;
			Car_Control();	//???????
			Shoot_Control();//???????
			cloud_Control();//???????
			DM_Probe_Step();
			LED_Control();	//LED???????
			BEEP_Control();	//??????????
			
			vofa_divider++;
			if(vofa_divider >= 500)
			{
				int len;
				vofa_divider = 0;
				{
					u8 si;
					len = sprintf(logbuf,
						"[Online] RC:%d YAW:%d PIT:%d Bo:%d F1:%d F2:%d Di:%d/%d/%d/%d\r\n"
					"[RC] ch0:%d ch1:%d ch2:%d ch3:%d s1:%d s2:%d FricSW:%d ShootSW:%d wheel:%d\r\n"
					"[Fric] set1:%d now1:%d set2:%d now2:%d\r\n"
					"[Shoot] set:%d now:%d pid:%d cur:%d jam:%d\r\n"
					"[Dial] st:%d ol:%d v:%.1f set:%.1f out:%.2f scan:%d tx:%d/%d\r\n"
					"[PITCH] out:%d set:%d act:%d\r\n"
					"[YAW] out:%d ctr:%d ang:%d spd:%d\r\n"
					"[EVT] lock:%d save:%d badrc:%d resync:%d\r\n"
					"[DBUS] good:%d bad:%d raw:%02X%02X%02X%02X%02X%02X%02X%02X..%02X%02X\r\n"
					"[CH] set:%d/%d/%d/%d now:%d/%d/%d/%d out:%d/%d/%d/%d\r\n"
					"[CAN2] cnt:%d TEC:%d",
						(int)RC_OffLine,
						(int)CAN_CloudMotor_OffLine[0],
						(int)CAN_CloudMotor_OffLine[1],
						(int)CAN_ShootMotor_OffLine[0],
						(int)CAN_FricMotor_OffLine[0],
						(int)CAN_FricMotor_OffLine[1],
						(int)CAN_CarMotor_OffLine[0],
						(int)CAN_CarMotor_OffLine[1],
						(int)CAN_CarMotor_OffLine[2],
						(int)CAN_CarMotor_OffLine[3],
						(int)RC_CtrlData.rc_ch0,
						(int)RC_CtrlData.rc_ch1,
						(int)RC_CtrlData.rc_ch2,
						(int)RC_CtrlData.rc_ch3,
						(int)RC_CtrlData.rc_s1,
						(int)RC_CtrlData.rc_s2,
						(int)FrictionSW,
						(int)ShootSW, (int)RC_CtrlData.rc_wheel,
						(int)FricMotorSetSpeed[0],
						(int)FricMotorNowSpeed[0],
						(int)FricMotorSetSpeed[1],
						(int)FricMotorNowSpeed[1],
					(int)ShootMotorSetSpeed[0],
					(int)ShootMotorNowSpeed[0],
					(int)PID_ShootMotor[0].OUT,
					(int)ShootMotorNowCurrent[0],
					(int)jam_state,
					(int)DM2325_Dial.Status, (int)DM2325_Dial.OffLine,
					DM2325_Dial.Speed, Dial_SetSpeed, Dial_PID_output, (int)DM_Scan_Cur,
					(int)DM_TxOkCnt, (int)DM_TxErrCnt,
					(int)PID_CloudMotor[1].OUT,
						(int)cloud_Pitch_Set,
						(int)(-(Roll-Pitch_Zero)*100.0f),
						(int)PID_CloudMotor[0].OUT,
						(int)Sync_Center,
						(int)CloudMotorNowAngle[0],
						(int)CloudMotorNowSpeed[0],
						(int)Sync_Lock_Cnt,
						(int)Sync_Save_Cnt,
						(int)Dbus_BadFrameCnt,
						(int)Dbus_ResyncCnt,
						(int)Dbus_GoodFrameCnt, (int)Dbus_BadFrameCnt,
						(int)Dbus_LastBad[0], (int)Dbus_LastBad[1], (int)Dbus_LastBad[2], (int)Dbus_LastBad[3],
						(int)Dbus_LastBad[4], (int)Dbus_LastBad[5], (int)Dbus_LastBad[6], (int)Dbus_LastBad[7],
						(int)Dbus_LastBad[16], (int)Dbus_LastBad[17],

						(int)CarMotorSetSpeed[0], (int)CarMotorSetSpeed[1], (int)CarMotorSetSpeed[2], (int)CarMotorSetSpeed[3],
						(int)CarMotorNowSpeed[0], (int)CarMotorNowSpeed[1], (int)CarMotorNowSpeed[2], (int)CarMotorNowSpeed[3],
						(int)PID_CarMotor[0].OUT, (int)PID_CarMotor[1].OUT, (int)PID_CarMotor[2].OUT, (int)PID_CarMotor[3].OUT,
						(int)CAN2_ScanCount,
						(int)((CAN2->ESR>>16)&0xFF));
					for(si=0; si<CAN2_ScanCount && si<CAN2_SCAN_MAX; si++)
						len += sprintf(logbuf+len, " 0x%03X", CAN2_ScanIDs[si]);
					len += sprintf(logbuf+len, "\r\n[CAN1] cnt:%d IDs:", (int)CAN1_ScanCount);
					for(si=0; si<CAN1_ScanCount && si<CAN1_SCAN_MAX; si++)
						len += sprintf(logbuf+len, " 0x%03X", CAN1_ScanIDs[si]);
					len += sprintf(logbuf+len, "\r\n---\r\n");
					USB_Send((uint8_t*)logbuf, len);
				}
			}
			
//			Tim3_stick++;

//			switch(Tim3_stick)
//			{
//				case 1:	
//					Car_Control();	//???????
//					break;
//				case 2:
//					Shoot_Control();//???????
//					cloud_Control();//???????
//					LED_Control();	//LED???????
//					BEEP_Control();	//??????????
//					SendStick++;
//					if(SendStick==10)//?????????10*4ms???
//					{
//						Data_Send_Attitude();//????????
//						SendStick=0;
//					}
//					Tim3_stick=0;
//					break;
//				default:Tim3_stick=0;break;
//			}
		}
	}
}


