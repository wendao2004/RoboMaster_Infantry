#include "sys.h"
#include "stdlib.h"
#include "delay.h"
#include "key.h"
#include "timer.h"
#include "usart.h"
#include "led.h"
#include "can.h"
#include "Control.h"
#include "DJI_CAN_Motor.h"
#include "DM_Motor.h"
#include "bluetooth.h"
#include "beep.h"
#include "Dbus_DR16.h"
#include "Data_transfer.h"
#include "BMI088.h"
#include "math.h"
#include "stmflash.h"

#define PI 	3.1415f

PID_int PID_ShootMotor[3];
PID_int PID_CloudMotor[3];
PID_int PID_CarMotor[4];
PID_int PID_Follow;
PID_int PID_FricMotor[2];

u8 ARMED=0;

unsigned char nmr=0;

short int RC_Last=0;
unsigned char Contorl_stick=0;
u8 string[10];
u8 SendStick=0;
u8 Tim3_stick=0;
u8 Tim3_Flag=0;

/* Chassis anchor angle constants (gimbal encoder ticks, 0-8191) */
#define CAR_TAIL_ANGLE	2508
#define CAR_RIGHT_ANGLE	460
#define CAR_HEAH_ANGLE	6604

/* Chassis yaw offset: corrects mechanical encoder mounting misalignment.
 * Positive = shift perceived heading right (clockwise).
 * 8192 ticks = 360°, ~22.8 ticks per degree.
 * Tune this value: if chassis runs left of stick direction, increase it.
 */
#define CHASSIS_YAW_OFFSET  1024

#define YAW_ANGLE_MIN		0
#define YAW_ANGLE_MAX		8191
#define FOLLOW_SPEED_MAX	3000

/* Pitch 右摇杆线性力度控制 + 堵转保护 */
#define PITCH_OUT_LIMIT    2700
#define PITCH_FORCE_SCALE  100
#define PITCH_HOLD_KP      2
#define PITCH_HOLD_LIMIT   1500
#define PITCH_HOLD_DEAD    10
#define PITCH_OUT_RAMP     80
#define PITCH_STALL_MS     800
#define PITCH_STALL_DIFF   15
#define PITCH_STALL_MIN    300
short int Sync_Center = CAR_HEAH_ANGLE;	/* 第二挡位云台相对底盘锁定中心(0-8191), 拨轮上推>1200锁定当前角度 */

/* 第二挡位锁定中心掉电保存: 存放在扇区3(0x0800C000, 16KB, 固件未占用) */
#define SYNC_CENTER_FLASH_ADDR  0x0800C000UL
#define SYNC_CENTER_MAGIC       0x5A5A0000UL
extern u8 STMFLASH_EraseSector(u32 sector);

static void Sync_Center_Load(void)
{
    u32 w = STMFLASH_ReadWord(SYNC_CENTER_FLASH_ADDR);
    if ((w & 0xFFFF0000UL) == SYNC_CENTER_MAGIC)
        Sync_Center = (short int)(w & 0xFFFF);
}

static void Sync_Center_Save(short int val)
{
    u32 w = SYNC_CENTER_MAGIC | ((u32)val & 0xFFFF);
    STMFLASH_Unlock();
    FLASH->ACR &= ~(1u<<10);
    STMFLASH_EraseSector(3);
    STMFLASH_WriteWord(SYNC_CENTER_FLASH_ADDR, w);
    FLASH->ACR |= (1u<<10);
    STMFLASH_Lock();
}

/* ====== Mode 4: Gyro Disengage Constants ======
 * GYRO_RAD_TO_MOTOR: BMI088_gyro[2] rad/s -> motor speed units
 * Theoretical: GyroModeLevel_Tab=2000 -> ~1rev/s(2*PI rad/s)
 *   2000/(2*PI) = 318.3 motor_units / rad/s
 * NOTE: Tunable after field testing.
 */
#define GYRO_RAD_TO_MOTOR       318.3f
#define GYRO_RATE_KP             2.0f
#define GYRO_RATE_KI             0.1f
#define GYRO_RATE_KD             5.0f
#define MOVE_SPEED_SCALE         3

short int GyroMode_Ctrl_Set=0;
short int GyroMode_Ctrl_Output=0;

short int Follow_Angle=CAR_HEAH_ANGLE;

short int CarYawNowAngle=0;

short int head_Angletemp=0;
short int tail_Angletemp=0;

short int GyroModeLevel_Tab[3]={2000,2000,2000};

short int FricSpeedLevel_Tab[3]={5000,6000,7000};

short int ShootSpeedLevel_Tab[3]={-200,-200,-200};

/* DM2325 Dial Motor Control Variables */
float Dial_SetSpeed = 0;
float Dial_PID_P = 0.03f;
float Dial_PID_I = 0.002f;
float Dial_PID_D = 0.005f;
float Dial_PID_iout = 0;
float Dial_PID_error = 0;
float Dial_PID_last_error = 0;
float Dial_PID_output = 0;

float DialSpeedLevel_Tab[3] = {50.0f, 80.0f, 100.0f};

u16 DM2325_ReEnable_Cnt = 0;

/* Mode 4: Gyro Rate PID State Variables */
float GyroRate_PID_OUT = 0.0f;
float GyroRate_PID_iout = 0.0f;
float GyroRate_PID_last_error = 0.0f;

int Car_PowLevel_Tab[3]={13650,17065,20480};

/* TIM3 ISR: 1ms period, sensor update + offline countdown */
void TIM3_IRQHandler(void)
{
	if(TIM3->SR&0X0001)
	{
		BMI088_Callback();
		Tim3_Flag=1;
		/* RC offline countdown */
		if(RC_OffLine>0)RC_OffLine--;
		else{}
		/* Chassis motor offline countdown */
		if(CAN_CarMotor_OffLine[0]>0)CAN_CarMotor_OffLine[0]--;
		else{}
		if(CAN_CarMotor_OffLine[1]>0)CAN_CarMotor_OffLine[1]--;
		else{}
		if(CAN_CarMotor_OffLine[2]>0)CAN_CarMotor_OffLine[2]--;
		else{}
		if(CAN_CarMotor_OffLine[3]>0)CAN_CarMotor_OffLine[3]--;
		else{}
		/* Cloud motor offline countdown */
		if(CAN_CloudMotor_OffLine[0]>0)CAN_CloudMotor_OffLine[0]--;
		else {}
		/* Shoot motor offline countdown */
		if(CAN_ShootMotor_OffLine[0]>0)CAN_ShootMotor_OffLine[0]--;
		else {}
		/* Friction motor offline countdown (CAN2) */
		if(CAN_FricMotor_OffLine[0]>0)CAN_FricMotor_OffLine[0]--;
		if(CAN_FricMotor_OffLine[1]>0)CAN_FricMotor_OffLine[1]--;
		/* DM2325 dial motor offline countdown */
		if(DM2325_Dial.OffLine>0)DM2325_Dial.OffLine--;
	}
	TIM3->SR&=~(1<<0);
}

u16 Shoot_Online_Delay=0;

#define JAM_CURRENT_THRESHOLD  8000
#define JAM_DETECT_CNT         50
#define JAM_REVERSE_TIME       200
#define JAM_RESUME_TIME        100

u8  jam_state = 0;
u16 jam_counter = 0;
u16 jam_timer = 0;

void Shoot_Control(void)
{
	int i;
	short int cur_abs;
	if(RC_OffLine==0)
	{
		Set_CAN2_Motor(0x200,0,0,0,0);
		PID_FricMotor[0].iout=0;PID_FricMotor[0].OUT=0;
		PID_FricMotor[1].iout=0;PID_FricMotor[1].OUT=0;
		PID_ShootMotor[0].iout=0;PID_ShootMotor[0].OUT=0;
		FricMotorSetSpeed[0]=0;FricMotorSetSpeed[1]=0;
		ShootMotorSetSpeed[0]=0;
		jam_state=0;jam_counter=0;jam_timer=0;
		Shoot_Online_Delay=1000;
		return;
	}
	if(Shoot_Online_Delay>0)
	{
		Shoot_Online_Delay--;
		Set_CAN2_Motor(0x200,0,0,0,0);
		PID_FricMotor[0].iout=0;PID_FricMotor[0].OUT=0;
		PID_FricMotor[1].iout=0;PID_FricMotor[1].OUT=0;
		PID_ShootMotor[0].iout=0;PID_ShootMotor[0].OUT=0;
		return;
	}

	/* Friction wheel CAN2 control (ID1 counter-rotate, ID2 normal) */
	switch(FrictionSW)
	{
		case 1:
			FricMotorSetSpeed[0]=0;
			FricMotorSetSpeed[1]=0;
			break;
		case 2:
			FricMotorSetSpeed[0]=-FricSpeedLevel_Tab[Level_set];
			FricMotorSetSpeed[1]= FricSpeedLevel_Tab[Level_set];
			break;
	}
	for(i=0;i<2;i++)
	{
		PID_FricMotor[i].error=FricMotorSetSpeed[i]-FricMotorNowSpeed[i];
		PID_FricMotor[i].pout=PID_FricMotor[i].Pdat*PID_FricMotor[i].error;
		PID_FricMotor[i].iout+=PID_FricMotor[i].Idat*PID_FricMotor[i].error;
		PID_FricMotor[i].iout=Get_MxMi(PID_FricMotor[i].iout,5000,-5000);
		PID_FricMotor[i].dout=PID_FricMotor[i].Ddat*(PID_FricMotor[i].error-PID_FricMotor[i].Last_error);
		PID_FricMotor[i].Last_error=PID_FricMotor[i].error;
		PID_FricMotor[i].OUT=PID_FricMotor[i].pout+PID_FricMotor[i].iout+PID_FricMotor[i].dout;
		if(PID_FricMotor[i].OUT<-16000) PID_FricMotor[i].OUT=-16000;
		if(PID_FricMotor[i].OUT>16000)  PID_FricMotor[i].OUT=16000;
	}
	Set_CAN2_Motor(0x200,PID_FricMotor[0].OUT,PID_FricMotor[1].OUT,0,0);

	/* Shooter motor CAN1 control (ID7) + jam detection and reverse */
	if(ShootSW>=1200 && FrictionSW!=1)
	{
		cur_abs = ShootMotorNowCurrent[0];
		if(cur_abs<0) cur_abs = -cur_abs;

		switch(jam_state)
		{
		case 0: /* Normal shooting */
			ShootMotorSetSpeed[0]=ShootSpeedLevel_Tab[Level_set];
			if(cur_abs > JAM_CURRENT_THRESHOLD)
			{
				jam_counter++;
				if(jam_counter >= JAM_DETECT_CNT)
				{
					jam_state = 1;
					jam_timer = JAM_REVERSE_TIME;
					jam_counter = 0;
					PID_ShootMotor[0].iout = 0;
				}
			}
			else
			{
				jam_counter = 0;
			}
			break;

		case 1: /* Reverse to clear jam */
			ShootMotorSetSpeed[0] = -ShootSpeedLevel_Tab[Level_set];
			if(jam_timer > 0)
				jam_timer--;
			else
			{
				jam_state = 2;
				jam_timer = JAM_RESUME_TIME;
				PID_ShootMotor[0].iout = 0;
			}
			break;

		case 2: /* Pause then resume */
			ShootMotorSetSpeed[0] = 0;
			PID_ShootMotor[0].iout = 0;
			if(jam_timer > 0)
				jam_timer--;
			else
			{
				jam_state = 0;
				jam_counter = 0;
			}
			break;

		default:
			jam_state = 0;
			break;
		}
	}
	else
	{
		ShootMotorSetSpeed[0]=0;
		PID_ShootMotor[0].iout=0;
		PID_ShootMotor[0].OUT=0;
		jam_state=0;jam_counter=0;jam_timer=0;
	}

	PID_ShootMotor[0].error=ShootMotorSetSpeed[0]-ShootMotorNowSpeed[0];
	PID_ShootMotor[0].pout=PID_ShootMotor[0].Pdat*PID_ShootMotor[0].error;
	PID_ShootMotor[0].iout+=PID_ShootMotor[0].Idat*PID_ShootMotor[0].error;
	PID_ShootMotor[0].iout=Get_MxMi(PID_ShootMotor[0].iout,1000,-1000);
	PID_ShootMotor[0].dout=PID_ShootMotor[0].Ddat*(PID_ShootMotor[0].error-PID_ShootMotor[0].Last_error);
	PID_ShootMotor[0].Last_error=PID_ShootMotor[0].error;
	PID_ShootMotor[0].OUT=PID_ShootMotor[0].pout+PID_ShootMotor[0].iout+PID_ShootMotor[0].dout;
	if(PID_ShootMotor[0].OUT<-16000)	PID_ShootMotor[0].OUT=-16000;
	if(PID_ShootMotor[0].OUT>16000)		PID_ShootMotor[0].OUT=16000;

	/* === DM2325 Dial Motor Speed Control === */
	if(RC_OffLine==0)
	{
		DM2325_SetTorque(0);
		Dial_PID_iout = 0;
		Dial_PID_output = 0;
	}
	else
	{
		/* Priority 1: Dial wheel controls magazine (S1=2 + wheel down) */
		if(DialSW_Active && FrictionSW == 2)
		{
			/* Map wheel position (0~400) to dial speed: lower=faster */
			float ratio = (400.0f - (float)ShootSW) / 400.0f;
			if(ratio < 0.0f) ratio = 0.0f;
			if(ratio > 1.0f) ratio = 1.0f;
			Dial_SetSpeed = ratio * DialSpeedLevel_Tab[Level_set];
		}
		/* Priority 2: Normal shoot mode (PC left click or S1=2 auto) */
		else if(ShootSW>=1200 && FrictionSW!=1)
			Dial_SetSpeed = DialSpeedLevel_Tab[Level_set];
		else
			Dial_SetSpeed = 0;

		if(DM2325_Dial.Status != 1)
		{
			DM2325_ReEnable_Cnt++;
			if(DM2325_ReEnable_Cnt >= 200)
			{
				DM2325_ReEnable_Cnt = 0;
				DM2325_Enable();
			}
			DM2325_SetTorque(0);
		}
		else
		{
			DM2325_ReEnable_Cnt = 0;

			float pout, dout;
			Dial_PID_error = Dial_SetSpeed - DM2325_Dial.Speed;
			pout = Dial_PID_P * Dial_PID_error;
			Dial_PID_iout += Dial_PID_I * Dial_PID_error;
			if(Dial_PID_iout > 3.0f) Dial_PID_iout = 3.0f;
			if(Dial_PID_iout < -3.0f) Dial_PID_iout = -3.0f;
			dout = Dial_PID_D * (Dial_PID_error - Dial_PID_last_error);
			Dial_PID_last_error = Dial_PID_error;
			Dial_PID_output = pout + Dial_PID_iout + dout;

			if(Dial_PID_output > DM2325_TMAX) Dial_PID_output = DM2325_TMAX;
			if(Dial_PID_output < DM2325_TMIN) Dial_PID_output = DM2325_TMIN;

			DM2325_SetTorque(Dial_PID_output);
		}
	}
}

/* Standard mecanum wheel kinematics decomposition */
void Move_Transfrom(short int ForwardMoveSet,short int RigntMoveSet,short int TurnRigntSet)
{
	CarMotorSetSpeed[2] = -ForwardMoveSet +  RigntMoveSet + TurnRigntSet;	 CarMotorSetSpeed[0] = ForwardMoveSet - RigntMoveSet + TurnRigntSet;
	CarMotorSetSpeed[3] = -ForwardMoveSet - RigntMoveSet + TurnRigntSet;	 CarMotorSetSpeed[1] = ForwardMoveSet + RigntMoveSet + TurnRigntSet;
}

/* Shortest-path angle difference in encoder ticks [0, 8191] */
short int Included_Angle(short int Anglex)
{
		if(  	CarYawNowAngle-Anglex 	<	 YAW_ANGLE_MAX/2	)
			if( 	 CarYawNowAngle-Anglex 	>	 -YAW_ANGLE_MAX/2 )
				return Anglex-CarYawNowAngle;
		return Anglex+YAW_ANGLE_MAX-CarYawNowAngle;
}

u8 Car_RunMode=0;
u8 Follow_Stick=0;
u8 Car_OnLine_Delay=0;

int Pow_Temp;
int CHPow_Temp[4]={0,0,0,0};

/**
 * @brief Chassis control function with full state machine
 * @note  Car_RunMode states:
 *        0 = Normal follow-gimbal (RotateSW=1)
 *        1 = Gyro ramp-up (RotateSW=2 first entry)
 *        2 = Wait for gyro ramp settle
 *        3 = PID follow-angle (RotateSW=3)
 *        4 = Gyro disengage with field-oriented kinematics (RotateSW=4, NEW)
 */
/* ===== 第二挡位: 右摇杆左右(ch0) -> 底盘转向 ===== */
#define SYNC_TURN_SCALE  40
#define SYNC_TURN_DIR    -1     /* 方向反了就改成 +1 */
#define SYNC_TURN_MAX    1500

short int Sync_Control(void)
{
	short int out;
	/* 第二挡位拨轮处于极端位置(校准/掉头操作)时, 禁止底盘转向输出 */
	if(RC_CtrlData.rc_wheel>1200 || (RC_CtrlData.rc_wheel<400 && RC_CtrlData.rc_wheel!=0))
		return 0;
	out=(short int)(Rc0*SYNC_TURN_SCALE);
	out=(short int)(out*SYNC_TURN_DIR);
	if(out>SYNC_TURN_MAX) out=SYNC_TURN_MAX;
	if(out<-SYNC_TURN_MAX) out=-SYNC_TURN_MAX;
	return out;
}

void Car_Control(void)
{
	/* ===== Compute chassis yaw from gimbal encoder =====
	 * Direct encoder read + tunable offset for mechanical alignment.
	 * GM6020 encoder range 0-8191 maps directly to chassis yaw.
	 * CHASSIS_YAW_OFFSET corrects encoder mounting misalignment:
	 *   positive = shift heading right (clockwise).
	 */
	CarYawNowAngle = CloudMotorNowAngle[0] + CHASSIS_YAW_OFFSET;
	if (CarYawNowAngle < 0)
		CarYawNowAngle += 8192;
	if (CarYawNowAngle >= YAW_ANGLE_MAX)
		CarYawNowAngle -= YAW_ANGLE_MAX;

	/* ===== Offline check ===== */
	if((CAN_CarMotor_OffLine[0]==0 && CAN_CarMotor_OffLine[1]==0
		&& CAN_CarMotor_OffLine[2]==0  && CAN_CarMotor_OffLine[3]==0)
		|| (RC_OffLine==0))
	{
		Set_CAN1_Motor(0x200,0,0,0,0);
		Car_OnLine_Delay=100;
		/* Reset gyro rate PID on disconnect */
		GyroRate_PID_iout = 0;
		GyroRate_PID_OUT = 0;
		GyroRate_PID_last_error = 0;
		return;
	}

	/* ===== Reconnection delay ===== */
	if(Car_OnLine_Delay>0)
	{
		Car_OnLine_Delay--;
		Set_CAN1_Motor(0x200,0,0,0,0);
		PID_CarMotor[0].iout=0;      PID_CarMotor[1].iout=0;      PID_CarMotor[2].iout=0;      PID_CarMotor[3].iout=0;
		PID_CarMotor[0].OUT=0;       PID_CarMotor[1].OUT=0;       PID_CarMotor[2].OUT=0;       PID_CarMotor[3].OUT=0;
		PID_CarMotor[0].error=0;     PID_CarMotor[1].error=0;     PID_CarMotor[2].error=0;     PID_CarMotor[3].error=0;
		PID_CarMotor[0].Last_error=0;PID_CarMotor[1].Last_error=0;PID_CarMotor[2].Last_error=0;PID_CarMotor[3].Last_error=0;
		return;
	}

	/* ===== 挡位对应底盘运动 ===== */
	if (RotateSW == 3)
	{
		/* 第二挡位: 左摇杆前后 + 右摇杆左右转底盘(云台相对底盘由位置环锁定)
		 * 拨轮极端位置时底盘完全不出力, 防止校准时车疯转 */
		if(RC_CtrlData.rc_wheel>1200 || (RC_CtrlData.rc_wheel<400 && RC_CtrlData.rc_wheel!=0))
			Move_Transfrom(0, 0, 0);
		else
			Move_Transfrom((short int)(Rc3 * MOVE_SPEED_SCALE), 0, Sync_Control());
	}
	else
	{
		/* 第一/第三挡位: 恢复旧代码控制效果 - 左摇杆前后(ch3)+旋转(ch2), 保留转头(180°)功能 */
		Move_Transfrom((short int)(Rc3 * MOVE_SPEED_SCALE), 0, (short int)(Rc2 * MOVE_SPEED_SCALE));
	}

	/* ===== Per-Motor PID Speed Loop ===== */
	for(nmr=0;nmr<4;nmr++)
	{
		PID_CarMotor[nmr].error=CarMotorSetSpeed[nmr]-CarMotorNowSpeed[nmr];
		PID_CarMotor[nmr].error=PID_CarMotor[nmr].error/10;
		PID_CarMotor[nmr].pout = PID_CarMotor[nmr].Pdat * PID_CarMotor[nmr].error;
		PID_CarMotor[nmr].iout += PID_CarMotor[nmr].Idat * PID_CarMotor[nmr].error;
		PID_CarMotor[nmr].iout = Get_MxMi(PID_CarMotor[nmr].iout,1000,-1000);
		PID_CarMotor[nmr].dout = PID_CarMotor[nmr].Ddat*(PID_CarMotor[nmr].error-PID_CarMotor[nmr].Last_error);
		PID_CarMotor[nmr].Last_error=PID_CarMotor[nmr].error;
		PID_CarMotor[nmr].OUT += PID_CarMotor[nmr].pout + PID_CarMotor[nmr].iout +PID_CarMotor[nmr].dout;
	}

	/* ===== 摇杆回中且四轮接近停转时清除累加式PID残留输出, 消除静止抖动 ===== */
	{
		u8 all_zero=1;
		int max_now=0;
		for(nmr=0;nmr<4;nmr++)
		{
			if(CarMotorSetSpeed[nmr]>5 || CarMotorSetSpeed[nmr]<-5) all_zero=0;
			if(CarMotorNowSpeed[nmr]>max_now) max_now=CarMotorNowSpeed[nmr];
			if(CarMotorNowSpeed[nmr]<-max_now) max_now=-CarMotorNowSpeed[nmr];
		}
		if(all_zero && max_now<15)
		{
			for(nmr=0;nmr<4;nmr++)
			{
				PID_CarMotor[nmr].OUT=0;
				PID_CarMotor[nmr].iout=0;
				PID_CarMotor[nmr].error=0;
				PID_CarMotor[nmr].Last_error=0;
			}
		}
	}

	/* ===== Power Limiting ===== */
	CHPow_Temp[0]=PID_CarMotor[0].OUT;
	CHPow_Temp[1]=PID_CarMotor[1].OUT;
	CHPow_Temp[2]=PID_CarMotor[2].OUT;
	CHPow_Temp[3]=PID_CarMotor[3].OUT;

	Pow_Temp=0;
	if(PID_CarMotor[0].OUT<0)		Pow_Temp-=CHPow_Temp[0];
	else							Pow_Temp+=CHPow_Temp[0];
	if(PID_CarMotor[1].OUT<0)		Pow_Temp-=CHPow_Temp[1];
	else							Pow_Temp+=CHPow_Temp[1];
	if(PID_CarMotor[2].OUT<0)		Pow_Temp-=CHPow_Temp[2];
	else							Pow_Temp+=CHPow_Temp[2];
	if(PID_CarMotor[3].OUT<0)		Pow_Temp-=CHPow_Temp[3];
	else							Pow_Temp+=CHPow_Temp[3];

	if(Pow_Temp>Car_PowLevel_Tab[Level_set])
	{
		CHPow_Temp[0]=CHPow_Temp[0]*Car_PowLevel_Tab[Level_set]/Pow_Temp;
		CHPow_Temp[1]=CHPow_Temp[1]*Car_PowLevel_Tab[Level_set]/Pow_Temp;
		CHPow_Temp[2]=CHPow_Temp[2]*Car_PowLevel_Tab[Level_set]/Pow_Temp;
		CHPow_Temp[3]=CHPow_Temp[3]*Car_PowLevel_Tab[Level_set]/Pow_Temp;
		if(CHPow_Temp[0]>32767)		CHPow_Temp[0]=32767;
		if(CHPow_Temp[0]<-32767)	CHPow_Temp[0]=-32767;
		if(CHPow_Temp[1]>32767)		CHPow_Temp[1]=32767;
		if(CHPow_Temp[1]<-32767)	CHPow_Temp[1]=-32767;
		if(CHPow_Temp[2]>32767)		CHPow_Temp[2]=32767;
		if(CHPow_Temp[2]<-32767)	CHPow_Temp[2]=-32767;
		if(CHPow_Temp[3]>32767)		CHPow_Temp[3]=32767;
		if(CHPow_Temp[3]<-32767)	CHPow_Temp[3]=-32767;
		PID_CarMotor[0].OUT=CHPow_Temp[0];
		PID_CarMotor[1].OUT=CHPow_Temp[1];
		PID_CarMotor[2].OUT=CHPow_Temp[2];
		PID_CarMotor[3].OUT=CHPow_Temp[3];
	}

	Set_CAN1_Motor(0x200,PID_CarMotor[0].OUT, PID_CarMotor[1].OUT, PID_CarMotor[2].OUT, PID_CarMotor[3].OUT);
}

int cloud_Pitch_Set=0;
u8 cloud_Online_Delay=0;

/* Shortest-path angle difference in degrees [-180, 180] for BMI088 Yaw */
float Included_BMI088Angle(float BMI088Anglex)
{
		if(  	Yaw-BMI088Anglex 	<	 179.5f	)
			if( 	 Yaw-BMI088Anglex 	>	 -179.5f )
				return Yaw-BMI088Anglex;
		return 359.0f+Yaw-BMI088Anglex;
}

short int Rc0_Temp=0;
unsigned char Return180_Stick=0;
unsigned char Return180_TimeOut=0;

/* 上电水平零点标定(固定开发板: 以上电静止时的Roll均值作为水平) */
float Pitch_Zero = 0.0f;
static u32 pitch_cal_ms = 0;
static float pitch_cal_sum = 0.0f;
static u16 pitch_cal_n = 0;
static u8 pitch_cal_done = 0;

void cloud_Control(void)
{
	/* 上电后2.0~2.5s 取Roll均值作为水平零点; 期间Pitch输出强制0 */
	if(pitch_cal_done==0)
	{
		pitch_cal_ms++;
		if(pitch_cal_ms>=2000 && pitch_cal_ms<=2500)
		{
			pitch_cal_sum+=Roll;
			pitch_cal_n++;
		}
		if(pitch_cal_ms>2500)
		{
			if(pitch_cal_n>0) Pitch_Zero=pitch_cal_sum/(float)pitch_cal_n;
			pitch_cal_done=1;
			cloud_Pitch_Set=0;
		}
	}

	if(RC_OffLine==0)
	{
		Set_CAN1_CloudMotor(0x1FF,0,0,0,0);
		Set_CAN2_CloudMotor(0x1FF,0,0,0,0);
		cloud_Online_Delay=100;
		return;
	}
	if(cloud_Online_Delay>0)
	{
		cloud_Online_Delay--;
		PID_CloudMotor[0].iout=0;				PID_CloudMotor[1].iout=0;
		PID_CloudMotor[0].OUT=0;				PID_CloudMotor[1].OUT=0;
		PID_CloudMotor[0].error=0;			PID_CloudMotor[1].error=0;
		PID_CloudMotor[0].Last_error=0;	PID_CloudMotor[1].Last_error=0;
		Set_CAN1_CloudMotor(0x1FF,0,0,PID_ShootMotor[0].OUT,0);
		Set_CAN2_CloudMotor(0x1FF,0,0,0,0);
		return;
	}

	/* PITCH (CAN2 GM6020): 右摇杆上下线性力度控制 + 松杆保持 + IMU角度堵转(限位)保护 */
	if(pitch_cal_done)
	{
		static float pitch_f=0.0f;
		static u8 pitch_f_init=0;
		static short int pitch_last_out=0;
		static short int hold_target=0;
		static u8 hold_valid=0;
		static u16 pitch_sat_ms=0;
		static short int pitch_sat_act=0;
		static u8 pitch_stalled=0;
		short int act_now, out_cmd, diff_act;

		if(pitch_f_init==0){pitch_f=Roll;pitch_f_init=1;}
		else pitch_f += 0.05f*(Roll-pitch_f);
		act_now=(short int)(-(pitch_f-Pitch_Zero)*100.0f);

		if(Rc1>1 || Rc1<-1)
		{
			/* 力度控制: 摇杆偏移线性映射为电流 */
			hold_valid=0;
			if(pitch_stalled)
			{
				/* 堵转后需先松杆才能再次操作 */
				out_cmd=0;
				pitch_sat_ms=0;
			}
			else
			{
				out_cmd=(short int)(Rc1*PITCH_FORCE_SCALE);
				if(out_cmd>PITCH_OUT_LIMIT) out_cmd=PITCH_OUT_LIMIT;
				if(out_cmd<-PITCH_OUT_LIMIT) out_cmd=-PITCH_OUT_LIMIT;
				/* 堵转检测: 出力期间800ms角度变化<0.15° → 认为卡到限位 */
				if(out_cmd>PITCH_STALL_MIN || out_cmd<-PITCH_STALL_MIN)
				{
					if(pitch_sat_ms==0) pitch_sat_act=act_now;
					pitch_sat_ms++;
					if(pitch_sat_ms>=PITCH_STALL_MS)
					{
						diff_act=(short int)(act_now-pitch_sat_act);
						if(diff_act<0) diff_act=-diff_act;
						if(diff_act<PITCH_STALL_DIFF)
						{
							pitch_stalled=1;   /* 到达限位: 停止出力并锁定, 松杆解锁 */
							out_cmd=0;
						}
						pitch_sat_act=act_now;
						pitch_sat_ms=0;
					}
				}
				else
				{
					pitch_sat_ms=0;
				}
			}
		}
		else
		{
			/* 松杆: 解除限位锁, 以松杆时角度为目标做软保持, 避免云台自行下落 */
			pitch_stalled=0;
			pitch_sat_ms=0;
			if(hold_valid==0){ hold_target=act_now; hold_valid=1; }
			diff_act=(short int)(hold_target-act_now);
			if(diff_act>PITCH_HOLD_DEAD || diff_act<-PITCH_HOLD_DEAD)
			{
				out_cmd=(short int)(diff_act*PITCH_HOLD_KP);
				if(out_cmd>PITCH_HOLD_LIMIT) out_cmd=PITCH_HOLD_LIMIT;
				if(out_cmd<-PITCH_HOLD_LIMIT) out_cmd=-PITCH_HOLD_LIMIT;
			}
			else out_cmd=0;
		}

		/* 输出斜坡限幅 */
		if(out_cmd>pitch_last_out+PITCH_OUT_RAMP) out_cmd=pitch_last_out+PITCH_OUT_RAMP;
		if(out_cmd<pitch_last_out-PITCH_OUT_RAMP) out_cmd=pitch_last_out-PITCH_OUT_RAMP;
		pitch_last_out=out_cmd;
		PID_CloudMotor[1].OUT=out_cmd;
		cloud_Pitch_Set=out_cmd;   /* 日志set显示实际输出指令(电流) */
		Set_CAN2_CloudMotor(0x1FF,out_cmd,out_cmd,out_cmd,out_cmd);
	}
	else
	{
		cloud_Pitch_Set=0;
		PID_CloudMotor[1].iout=0;
		PID_CloudMotor[1].OUT=0;
		PID_CloudMotor[1].error=0;
		PID_CloudMotor[1].Last_error=0;
		Set_CAN2_CloudMotor(0x1FF,0,0,0,0);
	}

	/* YAW PID (CAN1 GM6020 ID1) */
	{
		static u8 sync_inited=0;
		if (RotateSW == 3)
		{
			/* 第二挡位: 云台相对底盘角度锁定(GM6020编码器位置环) */
			static u8 sync_lock_prev=0;
			static short int sync_target=0;
			static float sync_iout=0.0f;
			short int err_y, e_y, out_y;
			float pout_y;

			/* 拨轮上推 >1200 一次: 锁定当前编码器角度为新的回正/保持中心 */
			if (RC_CtrlData.rc_wheel > 1200)
			{
				if (!sync_lock_prev)
				{
					Sync_Center = (short int)CloudMotorNowAngle[0];
					/* 写Flash会阻塞CPU数百ms(中断暂停): 先把底盘电流清0, 避免冻结期间车继续转 */
					Set_CAN1_Motor(0x200,0,0,0,0);
					Set_CAN2_Motor(0x200,0,0,0,0);
					delay_ms(2);
					Sync_Center_Save(Sync_Center); /* 掉电保存新的中心角度 */
					sync_target = Sync_Center;
					sync_iout = 0.0f;
				}
				sync_lock_prev = 1;
			}
			else
			{
				sync_lock_prev = 0;
			}
			if (sync_inited == 0)
			{
				sync_target = Sync_Center;
				sync_iout = 0.0f;
				sync_inited = 1;
				PID_CloudMotor[0].OUT = 0;
			}
			err_y = (short int)CloudMotorNowAngle[0] - sync_target;
			if (err_y > 4096) err_y -= 8192;
			else if (err_y < -4096) err_y += 8192;
			e_y = -err_y;
			if (e_y > -3 && e_y < 3) e_y = 0;
			pout_y = 30.0f * (float)e_y;
			sync_iout += 0.05f * (float)e_y;
			if (sync_iout > 4000.0f) sync_iout = 4000.0f;
			if (sync_iout < -4000.0f) sync_iout = -4000.0f;
			out_y = (short int)(pout_y + sync_iout);
			if (out_y > 8000) out_y = 8000;
			if (out_y < -8000) out_y = -8000;
			PID_CloudMotor[0].error = e_y;
			PID_CloudMotor[0].OUT = out_y;
			Set_CAN1_CloudMotor(0x1FF, PID_CloudMotor[0].OUT, 0, PID_ShootMotor[0].OUT, 0);
		}
		else
		{
			sync_inited = 0;
	/* YAW PID (CAN1 GM6020 ID1) */
	if(Return180_Flag==1)
	{
		Return180_Stick++;
		if(Return180_Stick==4)
		{
			PID_CloudMotor[2].error=(int)(Included_BMI088Angle(Return180_Angle));
			PID_CloudMotor[2].pout = (PID_CloudMotor[2].Pdat * PID_CloudMotor[2].error);
			PID_CloudMotor[2].iout += PID_CloudMotor[2].Idat * PID_CloudMotor[2].error;
			if(PID_CloudMotor[2].iout>50)PID_CloudMotor[2].iout=50;
			if(PID_CloudMotor[2].iout<-50)PID_CloudMotor[2].iout=-50;
			PID_CloudMotor[2].dout = PID_CloudMotor[2].Ddat*(PID_CloudMotor[2].error-PID_CloudMotor[2].Last_error);
			PID_CloudMotor[2].Last_error=PID_CloudMotor[2].error;
			PID_CloudMotor[2].OUT = PID_CloudMotor[2].pout + PID_CloudMotor[2].iout/1000 +PID_CloudMotor[2].dout;
			if(PID_CloudMotor[2].OUT<-5000)	PID_CloudMotor[2].OUT=-5000;
			if(PID_CloudMotor[2].OUT>5000)	PID_CloudMotor[2].OUT=5000;
			Rc0_Temp=(-PID_CloudMotor[2].OUT/10);
			Return180_Stick=0;
			if(Rc0_Temp==0)
			{
				Return180_TimeOut++;
				if(Return180_TimeOut==3)
				{
					Return180_TimeOut=0;
					Return180_Flag=0;
				}
			}
		}
	}
	else
	{
		Rc0_Temp=Rc0;
	}
	PID_CloudMotor[0].error=Rc0_Temp-(int)(BMI088_gyro[2]*10.0f);
	PID_CloudMotor[0].pout = PID_CloudMotor[0].Pdat * PID_CloudMotor[0].error;
	PID_CloudMotor[0].iout += PID_CloudMotor[0].Idat * PID_CloudMotor[0].error;
	if(PID_CloudMotor[0].iout>10000)PID_CloudMotor[0].iout=10000;
	if(PID_CloudMotor[0].iout<-10000)PID_CloudMotor[0].iout=-10000;
	PID_CloudMotor[0].dout = PID_CloudMotor[0].Ddat*(PID_CloudMotor[0].error-PID_CloudMotor[0].Last_error);
	PID_CloudMotor[0].Last_error=PID_CloudMotor[0].error;
	PID_CloudMotor[0].OUT += PID_CloudMotor[0].pout + PID_CloudMotor[0].iout/1000 +PID_CloudMotor[0].dout;
	if(PID_CloudMotor[0].OUT<-20000)PID_CloudMotor[0].OUT=-20000;
	if(PID_CloudMotor[0].OUT>20000)PID_CloudMotor[0].OUT=20000;
	Set_CAN1_CloudMotor(0x1FF,PID_CloudMotor[0].OUT,0,PID_ShootMotor[0].OUT,0);
		}
	}
}

void PID_Init(void)
{
	Sync_Center_Load(); /* 读取上次锁定的云台中心角度 */
	/* Chassis motor PID (M3508, speed loop) */
	PID_CarMotor[0].Pdat=4;	PID_CarMotor[0].Idat=0.0f;	PID_CarMotor[0].Ddat=36;
	PID_CarMotor[1].Pdat=4;	PID_CarMotor[1].Idat=0.0f;	PID_CarMotor[1].Ddat=36;
	PID_CarMotor[2].Pdat=4;	PID_CarMotor[2].Idat=0.0f;	PID_CarMotor[2].Ddat=36;
	PID_CarMotor[3].Pdat=4;	PID_CarMotor[3].Idat=0.0f;	PID_CarMotor[3].Ddat=36;
	PID_CarMotor[0].iout=0;
	PID_CarMotor[1].iout=0;
	PID_CarMotor[2].iout=0;
	PID_CarMotor[3].iout=0;

	PID_CarMotor[0].OUT=0;
	PID_CarMotor[1].OUT=0;
	PID_CarMotor[2].OUT=0;
	PID_CarMotor[3].OUT=0;

	PID_CarMotor[0].error=0;
	PID_CarMotor[1].error=0;
	PID_CarMotor[2].error=0;
	PID_CarMotor[3].error=0;

	PID_CarMotor[0].Last_error=0;
	PID_CarMotor[1].Last_error=0;
	PID_CarMotor[2].Last_error=0;
	PID_CarMotor[3].Last_error=0;

	/* Shoot motor PID (M3508, speed loop) */
	PID_ShootMotor[0].Pdat=10;	PID_ShootMotor[0].Idat=1;	PID_ShootMotor[0].Ddat=5;
	PID_ShootMotor[0].iout=0;
	PID_ShootMotor[0].OUT=0;
	PID_ShootMotor[0].error=0;
	PID_ShootMotor[0].Last_error=0;

	/* Friction motor PID (CAN2, speed loop) */
	PID_FricMotor[0].Pdat=8;	PID_FricMotor[0].Idat=1;	PID_FricMotor[0].Ddat=2;
	PID_FricMotor[0].iout=0;	PID_FricMotor[0].OUT=0;
	PID_FricMotor[0].error=0;	PID_FricMotor[0].Last_error=0;
	PID_FricMotor[1].Pdat=8;	PID_FricMotor[1].Idat=1;	PID_FricMotor[1].Ddat=2;
	PID_FricMotor[1].iout=0;	PID_FricMotor[1].OUT=0;
	PID_FricMotor[1].error=0;	PID_FricMotor[1].Last_error=0;

	/* Cloud motor PID (GM6020) */
	PID_CloudMotor[0].Pdat=15;	PID_CloudMotor[0].Idat=0;	PID_CloudMotor[0].Ddat=800;
	PID_CloudMotor[0].iout=0;
	PID_CloudMotor[0].OUT=0;
	PID_CloudMotor[0].error=0;
	PID_CloudMotor[0].Last_error=0;

	PID_CloudMotor[1].Pdat=2;	PID_CloudMotor[1].Idat=0;	PID_CloudMotor[1].Ddat=0;
	PID_CloudMotor[1].iout=0;
	PID_CloudMotor[1].OUT=0;
	PID_CloudMotor[1].error=0;
	PID_CloudMotor[1].Last_error=0;

	PID_CloudMotor[2].Pdat=16;	PID_CloudMotor[2].Idat=0;	PID_CloudMotor[2].Ddat=80;
	PID_CloudMotor[2].iout=0;
	PID_CloudMotor[2].OUT=0;
	PID_CloudMotor[2].error=0;
	PID_CloudMotor[2].Last_error=0;

	/* Chassis follow PID */
	PID_Follow.Pdat=4;	PID_Follow.Idat=0;	PID_Follow.Ddat=3;
	PID_Follow.iout=0;
	PID_Follow.OUT=0;
	PID_Follow.OUT=0;
	PID_Follow.OUT=0;

	/* Mode 4: Gyro rate PID state reset */
	GyroRate_PID_OUT = 0.0f;
	GyroRate_PID_iout = 0.0f;
	GyroRate_PID_last_error = 0.0f;
}

float Get_MxMi(float num,float max,float min)
{
	if(num>max)
		return max;
	else if(num<min)
		return min;
	else
		return num;
}

/*************************************END************************************/
