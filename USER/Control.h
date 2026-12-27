
#ifndef __CONTROL_H
#define __CONTROL_H	 
#include "sys.h"
#include "delay.h"   
#include "key.h"
#include "timer.h"
#include "usart.h"	
#include "led.h" 
#include "can.h"


//????PID
typedef struct
{
	float Pdat;
	float pout;
	
	float Idat;
	float IMAX;
	float iout;
	
	float Ddat;
	float dout;
	
	float OUT;
	
	int error;
	int Last_error;	
}PID;


typedef struct
{
	int Pdat;
	int pout;
	
	int Idat;
	int IMAX;
	int iout;
	
	int Ddat;
	int dout;
	
	int OUT;
	
	int error;
	int Last_error;	
}PID_int;

extern float cloud_gyro;

extern PID PID_Motor[5];
extern u8 ARMED;
extern u8 SendStick;
extern u8 Tim3_stick;
//extern u8 Cloud_ctrl_stick;
extern u8 Tim3_Flag;

extern short int GyroMode_Ctrl_Output;
extern short int GyroMode_Ctrl_Set;	

extern PID_int PID_ShootMotor[3];		//??????PID
extern PID_int PID_CloudMotor[3];		//???????PID
extern PID_int PID_CarMotor[4];			//???????PID
extern PID_int PID_Follow;						//??????????PID
extern PID_int PID_FricMotor[2];
extern short int FricSpeedLevel_Tab[3];
extern int cloud_Pitch_Set;
extern u8  jam_state;

extern float Dial_SetSpeed;
extern float Dial_PID_output;
extern float Dial_PID_error;

extern u8 DialSW_Active;
extern u8 Car_RunMode;

/* Gyro rate PID state for Mode 4 (field-oriented chassis spin) */
extern float GyroRate_PID_OUT;
extern float GyroRate_PID_iout;
extern float GyroRate_PID_last_error;

void Shoot_Control(void);
void Move_Transfrom(short int ForwardMoveSet,short int RigntMoveSet,short int TurnRigntSet);
void Car_Control(void);
void cloud_Control(void);
float Get_MxMi(float num,float max,float min);
void PID_Init(void);
extern short int Sync_Center;
extern u16 Sync_Lock_Cnt;
extern u16 Sync_Save_Cnt;
extern float Pitch_Zero;
#endif


/*************************************END************************************/

