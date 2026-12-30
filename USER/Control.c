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

/* Pitch 右摇杆线性力度控制 + 堵转保护(恢复 6d0de8f 稳定可瞄准版本)
 * GM6020 0x1FF 帧为电压指令(-25000~+25000 ≈ -24V~+24V):
 * 220×Rc1 限幅 6000(≈5.8V)，松杆软保持松杆瞬间角度，堵转锁支持反向推杆立即解锁。 */
#define PITCH_OUT_LIMIT    6000
#define PITCH_FORCE_SCALE  220
#define PITCH_HOLD_KP      2
#define PITCH_HOLD_LIMIT   2800
#define PITCH_HOLD_DEAD    10
#define PITCH_OUT_RAMP     150
#define PITCH_STALL_MS     800
#define PITCH_STALL_DIFF   15
#define PITCH_STALL_MIN    660
short int Sync_Center = CAR_HEAH_ANGLE;	/* 第二挡位云台相对底盘锁定中心(0-8191), 第一挡位拨轮上推>1200→切二挡锁定 */
float Pitch_Zero = 0.0f;	/* Pitch 水平/默认零点(°), 同一次校准动作同时标定, 也存Flash */
#define SYNC_CENTER_SAVE_DIFF  16	/* 锁定中心变化>=16 ticks(约0.7°)才写Flash */
#define PITCH_ZERO_SAVE_DIFF   0.2f	/* Pitch零点变化>=0.2°也触发写Flash */
u16 Sync_Lock_Cnt = 0;	/* 校准锁定触发次数 */
u16 Sync_Save_Cnt = 0;	/* 实际擦写Flash保存次数 */

/* 云台两项校准参数的掉电保存: 存放在扇区3(0x0800C000, 16KB, 固件未占用)
 *   word0 @0x0800C000: magic 0x5A5A | Sync_Center(0..8191)
 *   word1 @0x0800C004: magic 0x5A5B | Pitch_Zero(0.01° 有符号) */
#define SYNC_CENTER_FLASH_ADDR  0x0800C000UL
#define SYNC_CENTER_MAGIC       0x5A5A0000UL
#define PITCH_ZERO_FLASH_ADDR   0x0800C004UL
#define PITCH_ZERO_MAGIC        0x5A5B0000UL
extern u8 STMFLASH_EraseSector(u32 sector);

static u8 pitch_zero_saved_valid = 0;	/* Flash里存有有效的Pitch_Zero(上电不再用采样值覆盖) */

static void Sync_Center_Load(void)
{
    u32 w = STMFLASH_ReadWord(SYNC_CENTER_FLASH_ADDR);
    if ((w & 0xFFFF0000UL) == SYNC_CENTER_MAGIC && (w & 0xFFFFUL) <= 8191UL)
        Sync_Center = (short int)(w & 0xFFFF);
}

static void Pitch_Zero_Load(void)
{
    u32 w = STMFLASH_ReadWord(PITCH_ZERO_FLASH_ADDR);
    if ((w & 0xFFFF0000UL) == PITCH_ZERO_MAGIC)
    {
        short int v = (short int)(w & 0xFFFF);
        if (v > -9000 && v < 9000)	/* ±90°内才有效 */
        {
            Pitch_Zero = (float)v / 100.0f;
            pitch_zero_saved_valid = 1;
        }
    }
}

/* 一次擦写同时保存 Sync_Center 与 Pitch_Zero(当前全局值), 返回0成功 */
static u8 Sync_Center_Save(short int val)
{
    u32 w = SYNC_CENTER_MAGIC | ((u32)val & 0xFFFF);
    short int pz = (short int)(Pitch_Zero * 100.0f);
    u32 w2 = PITCH_ZERO_MAGIC | ((u32)pz & 0xFFFF);
    u8 res;
    STMFLASH_Unlock();
    FLASH->ACR &= ~(1u<<10);
    res = STMFLASH_EraseSector(3);
    if (res == 0)
        res = STMFLASH_WriteWord(SYNC_CENTER_FLASH_ADDR, w);
    if (res == 0)
        res = STMFLASH_WriteWord(PITCH_ZERO_FLASH_ADDR, w2);
    FLASH->ACR |= (1u<<10);
    STMFLASH_Lock();
    return res;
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

/* ===== 底盘线性油门 =====
 * 摇杆(±CAR_STICK_FULL)乘以 MOVE_SPEED_SCALE 线性映射到轮速目标 rpm。
 * CAR_SPEED_FULL_RPM=3300 远大于 M3508 24V 空载极速(~470rpm输出轴)，所以摇杆前段即能
 * 给足扭矩/顶到极速(同原来的 Rc*3 手感; 想要更猛可把 MOVE_SPEED_SCALE 调大，目标会由 C620 电压封顶)。
 * CAR_SPEED_FULL_RPM=600 时手感太"肉"(半杆才 300rpm 目标、拐弯无力)，故按 5 倍行程映射。
 * 注意赛规：极速/加速要遵守当赛季裁判系统的底盘功率上限与缓冲能量，切忌为提速关闭/放大
 * 下面的功率限制(见 Car_PowLevel_Tab)；超过功率上限会被判罚甚至断电。 */
#define CAR_STICK_FULL       660     /* 摇杆满行程(±，ch2/ch3原始通道范围) */
#define MOVE_SPEED_SCALE     5       /* 原为3，现改5：满行程目标 = 660*5 = 3300 rpm */
#define CAR_SPEED_FULL_RPM   (CAR_STICK_FULL * MOVE_SPEED_SCALE)
#define CAR_SPEED_CMD_LIMIT  16384   /* 目标转速限幅(C620/反馈量程) */

static short int Car_Throttle_Map(short int stick)
{
	long v = (long)stick * CAR_SPEED_FULL_RPM;
	if (v >= 0)
		v = (v + CAR_STICK_FULL / 2) / CAR_STICK_FULL;   /* 四舍五入 */
	else
		v = (v - CAR_STICK_FULL / 2) / CAR_STICK_FULL;
	if (v > CAR_SPEED_CMD_LIMIT) v = CAR_SPEED_CMD_LIMIT;
	if (v < -CAR_SPEED_CMD_LIMIT) v = -CAR_SPEED_CMD_LIMIT;
	return (short int)v;
}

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

/* 退弹: S2(右拨杆)拨到下位(值2)时拨盘反转, 速度rad/s(负=反转); 任意挡位生效, 可在【参数】里调 */
#define DIAL_RETRACT_SPEED   (-50.0f)

/* 拨盘控制/反馈帧发送间隔(ms): CAN1已接近满负载, 默认5ms(200Hz), 见Shoot_Control */
#define DM_SEND_DIV 5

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
		if(CAN_CloudMotor_OffLine[1]>0)CAN_CloudMotor_OffLine[1]--;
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
	/* DM2325拨盘已单独改接到CAN1(与4×底盘M3508 + Yaw GM6020共享1Mbps总线)。
	 * CAN1已有约7帧/ms(4底盘反馈+Yaw反馈+2帧控制), 若再以1kHz发拨盘控制帧(并返回0x20反馈)
	 * 会超过总线带宽, 导致底盘/Yaw帧延迟或丢失; 因此拨盘按每DM_SEND_DIV ms发一帧(默认200Hz),
	 * PID仍按1ms更新, 只是降低发送频率。如需满速率可把DM_SEND_DIV改为1。 */
	{
		static u8 dm_send_div = 0;
		u8 dm_send_now;
		dm_send_div++;
		if(dm_send_div >= DM_SEND_DIV)
		{
			dm_send_div = 0;
			dm_send_now = 1;
		}
		else
		{
			dm_send_now = 0;
		}
		if(RC_OffLine==0)
		{
			if(dm_send_now) DM2325_SetTorque(0);
			Dial_PID_iout = 0;
			Dial_PID_output = 0;
		}
		else
		{
			/* Priority 0: S2(右拨杆)拨到下位(值2) → 拨盘反转退弹(任意挡位生效, 摩擦轮状态不变) */
			{
				static u8 retract_prev = 0;
				u8 retract_now = (RC_CtrlData.rc_s2 == 2) ? 1 : 0;
				if(retract_now && !retract_prev)
				{
					/* 进入退弹: 清PID积分与上次误差, 反转起步干净 */
					Dial_PID_iout = 0.0f;
					Dial_PID_last_error = 0.0f;
				}
				retract_prev = retract_now;
				if(retract_now)
				{
					Dial_SetSpeed = DIAL_RETRACT_SPEED;
				}
				/* Priority 1: Dial wheel controls magazine (S1=2 + wheel down) */
				else if(DialSW_Active && FrictionSW == 2)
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
			}

			if(DM2325_Dial.Status != 1)
			{
				DM2325_ReEnable_Cnt++;
				if(DM2325_ReEnable_Cnt >= 200)
				{
					if(dm_send_now)
					{
						DM2325_ReEnable_Cnt = 0;
						DM2325_ClearError();	/* 离线/故障时先清错再使能 */
						DM2325_Enable();
					}
				}
				if(dm_send_now) DM2325_SetTorque(0);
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

				if(dm_send_now) DM2325_SetTorque(Dial_PID_output);
			}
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
/* ===== 第二挡位: 右摇杆左右(ch0) -> 底盘转向 =====
 * 注意: Rc0 = rc_ch0/24 已经除过24, 不能直接喂给满行程±660的线性油门映射(会小24倍导致拐不动弯);
 * 这里直接用原始通道值 RC_CtrlData.rc_ch0(±660)。
 * 转向单独用 SYNC_TURN_FULL_RPM: 之前用 MOVE_SPEED_SCALE(5) 时满杆差速目标高达3300rpm,
 * 底盘甩得太猛, 云台锁定环跟不上会"摆头"; 回到约原始手感(原 Rc0*40≈1100rpm)并略加大。 */
#define SYNC_TURN_DIR    -1     /* 方向反了就改成 +1 */
#define SYNC_TURN_FULL_RPM  1500	/* 右摇杆满行程差速目标(rpm) */

/* 第二挡位云台↔底盘锁定位置环(PD+I):
 * 之前只有 P+I 没有阻尼, 调硬后是欠阻尼系统, 底盘急转急停时云台会来回摆头/晃动;
 * 现加入 GM6020 相对角速度反馈做阻尼(KD_RPM, 每个rpm反馈扣除的输出), 并解决大误差时
 * (short)溢出问题(改 float 限幅后再转 short)。参数可按手感调:
 *   KP 60~100 越大越硬; KD_RPM 30~80 越大越不摆但太大发木; KI 0.03~0.08 消静差。 */
#define SYNC_POS_KP         60.0f
#define SYNC_POS_KI         0.05f
#define SYNC_POS_ILIMIT     6000.0f
#define SYNC_POS_OUT_LIMIT  16000
#define SYNC_POS_DEAD       2
#define SYNC_POS_KD_RPM     50.0f	/* 速度反馈阻尼(输出/ rpm) */

short int Sync_Control(void)
{
	short int out;
	long v;
	/* 第二挡位拨轮处于极端位置(校准/掉头操作)时, 禁止底盘转向输出 */
	if(RC_CtrlData.rc_wheel>1200 || (RC_CtrlData.rc_wheel<400 && RC_CtrlData.rc_wheel!=0))
		return 0;
	v = (long)RC_CtrlData.rc_ch0 * SYNC_TURN_FULL_RPM;
	if (v >= 0)
		v = (v + CAR_STICK_FULL / 2) / CAR_STICK_FULL;
	else
		v = (v - CAR_STICK_FULL / 2) / CAR_STICK_FULL;
	out = (short int)v;
	out = (short int)(out * SYNC_TURN_DIR);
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
			Move_Transfrom(Car_Throttle_Map(Rc3), 0, Sync_Control());
	}
	else
	{
		/* 第一/第三挡位: 左摇杆前后(ch3)+旋转(ch2) 线性油门, 保留转头(180°)功能 */
		Move_Transfrom(Car_Throttle_Map(Rc3), 0, Car_Throttle_Map(Rc2));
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
		float d = Yaw - BMI088Anglex;
		/* 修正: 原实现超过 +179.5° 后返回 359+d(可达 538°)，-179.5° 又落到 +179.5° 反向，
		 * 掉头第一拍误差巨大/方向错误。统一归一到 [-180,180]（目标角可超出 ±180，同样适用）。 */
		if (d > 180.0f) d -= 360.0f;
		else if (d < -180.0f) d += 360.0f;
		return d;
}

short int Rc0_Temp=0;
unsigned char Return180_Stick=0;
unsigned char Return180_TimeOut=0;

/* 上电标定(固定开发板): Roll均值(无保存零点时)作为水平零点, 同时采样陀螺均值作为零偏 */
float Gyro_Bias[3] = {0.0f, 0.0f, 0.0f};	/* 上电静止2.0~2.5s测得的陀螺零偏(rad/s), Mahony里扣除 */
static u32 pitch_cal_ms = 0;
static float pitch_cal_sum = 0.0f;
static float gyro_bias_sum[3] = {0.0f, 0.0f, 0.0f};
static u16 pitch_cal_n = 0;
static u8 pitch_cal_done = 0;

void cloud_Control(void)
{
	/* Pitch 控制状态(原为块内static，提到函数顶部便于挡位切换/掉线重连时统一复位) */
	static float pitch_f=0.0f;
	static u8 pitch_f_init=0;
	static short int pitch_last_out=0;
	static short int hold_target=0;
	static u8 hold_valid=0;
	static u16 pitch_sat_ms=0;
	static short int pitch_sat_act=0;
	static u8 pitch_stalled=0;
	static signed char pitch_stall_dir=0;	/* 堵转锁方向: +1向上/ -1向下, 反向推杆时可立即解锁 */
	static u8 pitch_offline_reset=0;	/* RC掉线/重连或Flash冻结后: 复位斜坡/保持, 重新取Roll */
	static u8 pitch_mode_reset=0;		/* 挡位切换: 只复位保持/堵转状态, 输出斜坡保持无扰 */
	static u8 pitch_last_rotate=0xFF;

	/* 挡位变化在函数最前面检测, 让Pitch块在同一拍就完成状态复位(而不是晚一拍) */
	if (pitch_last_rotate != RotateSW)
	{
		pitch_last_rotate = RotateSW;
		pitch_mode_reset = 1;
	}

	/* 上电后2.0~2.5s 取Roll均值作为水平零点; 期间Pitch输出强制0 */
	if(pitch_cal_done==0)
	{
		pitch_cal_ms++;
		if(pitch_cal_ms>=2000 && pitch_cal_ms<=2500)
		{
			pitch_cal_sum+=Roll;
			gyro_bias_sum[0]+=BMI088_gyro[0];
			gyro_bias_sum[1]+=BMI088_gyro[1];
			gyro_bias_sum[2]+=BMI088_gyro[2];
			pitch_cal_n++;
		}
		if(pitch_cal_ms>2500)
		{
			if(pitch_cal_n>0)
			{
				float inv = 1.0f/(float)pitch_cal_n;
				if(!pitch_zero_saved_valid)
					Pitch_Zero = pitch_cal_sum*inv;	/* 有Flash保存的校准零点时优先用保存值 */
				Gyro_Bias[0]=gyro_bias_sum[0]*inv;
				Gyro_Bias[1]=gyro_bias_sum[1]*inv;
				Gyro_Bias[2]=gyro_bias_sum[2]*inv;
			}
			pitch_cal_done=1;
			cloud_Pitch_Set=0;
		}
	}

	if(RC_OffLine==0)
	{
		Set_CAN1_CloudMotor(0x1FF,0,0,0,0);
		Set_CAN2_CloudMotor(0x1FF,0,0,0,0);
		cloud_Online_Delay=100;
		pitch_offline_reset=1;
		return;
	}
	if(cloud_Online_Delay>0)
	{
		cloud_Online_Delay--;
		PID_CloudMotor[0].iout=0;				PID_CloudMotor[1].iout=0;
		PID_CloudMotor[0].OUT=0;				PID_CloudMotor[1].OUT=0;
		PID_CloudMotor[0].error=0;			PID_CloudMotor[1].error=0;
		PID_CloudMotor[0].Last_error=0;	PID_CloudMotor[1].Last_error=0;
		pitch_offline_reset=1;
		Set_CAN1_CloudMotor(0x1FF,0,0,PID_ShootMotor[0].OUT,0);
		Set_CAN2_CloudMotor(0x1FF,0,0,0,0);
		return;
	}

	/* PITCH (CAN2 GM6020): 右摇杆上下线性力度控制 + 松杆保持 + IMU角度堵转(限位)保护 */
	if(pitch_cal_done)
	{
		short int act_now, out_cmd, diff_act;

		if(pitch_offline_reset)
		{
			/* 掉线/重连/Flash冻结: 之前已向电机发0, 斜坡从0重新起步, 保持目标重新捕获 */
			pitch_offline_reset=0;
			pitch_f=Roll;
			pitch_f_init=1;
			pitch_last_out=0;
			hold_valid=0;
			pitch_sat_ms=0;
			pitch_sat_act=0;
			pitch_stalled=0;
			pitch_stall_dir=0;
		}
		if(pitch_mode_reset)
		{
			/* 挡位切换: 丢弃上一挡位的软保持目标(改为在新挡位重新捕获);
			 * 堵转锁只在摇杆回中时解除, 仍压杆时保留限位保护 */
			pitch_mode_reset=0;
			hold_valid=0;
			pitch_sat_ms=0;
			pitch_sat_act=0;
			if(Rc1>=-1 && Rc1<=1)
			{
				pitch_stalled=0;
				pitch_stall_dir=0;
			}
		}

		if(pitch_f_init==0){pitch_f=Roll;pitch_f_init=1;}
		else pitch_f += 0.05f*(Roll-pitch_f);
		act_now=(short int)(-(pitch_f-Pitch_Zero)*100.0f);

		if(Rc1>1 || Rc1<-1)
		{
			/* 力度控制: 摇杆偏移线性映射为电流 */
			hold_valid=0;
			out_cmd=(short int)(Rc1*PITCH_FORCE_SCALE);
			if(out_cmd>PITCH_OUT_LIMIT) out_cmd=PITCH_OUT_LIMIT;
			if(out_cmd<-PITCH_OUT_LIMIT) out_cmd=-PITCH_OUT_LIMIT;
			if(pitch_stalled)
			{
				/* 堵转锁定后: 若摇杆方向与堵转方向相反(如顶死下限后立刻向上推),
				 * 立即解除锁定并允许反向出力, 避免"卡在极限出不来";
				 * 同方向继续压杆则保持0输出, 需先松杆回中。 */
				if((out_cmd>0 && pitch_stall_dir<0) || (out_cmd<0 && pitch_stall_dir>0))
				{
					pitch_stalled=0;
					pitch_stall_dir=0;
					pitch_sat_ms=0;
					pitch_sat_act=act_now;
				}
				else
				{
					out_cmd=0;
					pitch_sat_ms=0;
				}
			}
			if(!pitch_stalled)
			{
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
							pitch_stalled=1;   /* 到达限位: 停止出力并锁定, 松杆/反向推杆解锁 */
							pitch_stall_dir=(out_cmd>0)?1:-1;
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
			pitch_stall_dir=0;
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
		static u8 sync_lock_req=0;	/* 第一挡位拨轮上推>1200时置位: 切到第二挡位后立即锁定当前角度 */
		static short int sync_target=0;
		static float sync_iout=0.0f;
		static u8 prev_rotate=0xFF;
		static u8 ret180_active=0;
		static u8 yaw_fresh=1;	/* 切回速率环后的第一拍: 跳过微分项, 避免对初始误差求导产生冲击 */
		static float yaw_last_err_f=0.0f;
		static float yaw_out_f=0.0f;
		static float yaw_rate_f=0.0f;	/* 低通后的Yaw角速度(抑制高频噪声进入D项) */
		static u16 yaw_still_ms=0;		/* 回中静止计时: 超时后平滑卸掉残留输出消除嗡嗡声 */

		/* 挡位切换: 清掉上一挡位遗留的Yaw控制状态。
		 * 原缺陷: 第二挡位位置环每拍把 PID_CloudMotor[0].OUT 写成位置环输出(可达±8000)且不更新
		 * Last_error; 切回第一挡位后速率环从该残留输出继续累加, 并用上次第一挡位的 Last_error
		 * 算微分项, 切换瞬间会向Yaw电机灌入大电流冲击(云台猛甩, 进而扰动以IMU Roll为反馈的Pitch)。
		 * 同时清掉 Return180 / sync 状态, 避免上一挡位的掉头/锁中心残留延续到新挡位。 */
		if (prev_rotate != RotateSW)
		{
			prev_rotate = RotateSW;
			sync_inited = 0;
			sync_iout = 0.0f;
			sync_target = Sync_Center;
			PID_CloudMotor[0].pout = 0;
			PID_CloudMotor[0].dout = 0;
			PID_CloudMotor[0].iout = 0;
			PID_CloudMotor[0].OUT = 0;
			PID_CloudMotor[0].error = 0;
			PID_CloudMotor[0].Last_error = 0;
			Return180_Flag = 0;
			Return180_Stick = 0;
			Return180_TimeOut = 0;
			Return180_Delay = 0;
			Rc0_Temp = Rc0;
			ret180_active = 0;
			yaw_fresh = 1;
			yaw_last_err_f = 0.0f;
			yaw_out_f = 0.0f;
			yaw_rate_f = 0.0f;
			yaw_still_ms = 0;
		}

		if (RotateSW == 3)
		{
			/* 第二挡位: 云台相对底盘角度锁定(GM6020编码器位置环) */
			short int err_y, e_y, out_y;
			float pout_y;

			/* 校准锁中心只允许从第一挡位发起:
			 * 第一挡位用摇杆调好云台 → 拨轮上推>1200(置 sync_lock_req) → 切到第二挡位,
			 * 进入第二挡位第一拍消费该请求, 锁定当前编码器角度为中心并掉电保存。
			 * 第二挡位内拨轮上推/下拨只保留原有的"底盘封锁"作用, 不再触发锁定。 */
			if (sync_lock_req)
			{
				sync_lock_req = 0;
				{
					short int new_center = (short int)CloudMotorNowAngle[0];
					short int dcenter = new_center - Sync_Center;
					if (dcenter > 4096) dcenter -= 8192;
					else if (dcenter < -4096) dcenter += 8192;
					if (dcenter < 0) dcenter = -dcenter;

					Sync_Lock_Cnt++;
					/* 同时校准 Pitch 水平/默认零点: 以当前云台俯仰角(滤波后的Roll)作为默认位置 */
					{
						float new_pitch_zero = pitch_f;
						float dpitch = new_pitch_zero - Pitch_Zero;
						if (dpitch < 0) dpitch = -dpitch;
						Pitch_Zero = new_pitch_zero;
						hold_valid = 0;		/* 新默认位置生效 */

						if (dcenter >= SYNC_CENTER_SAVE_DIFF || dpitch >= PITCH_ZERO_SAVE_DIFF)
						{
							/* 两项参数有变化才写Flash(擦写会阻塞CPU数百ms);
							 * 先把底盘/云台电流清0, 避免冻结期间继续动作 */
							Set_CAN1_Motor(0x200,0,0,0,0);
							Set_CAN2_Motor(0x200,0,0,0,0);
							Set_CAN1_CloudMotor(0x1FF,0,0,0,0);
							Set_CAN2_CloudMotor(0x1FF,0,0,0,0);
							delay_ms(2);
							Sync_Save_Cnt++;
							/* 掉电保存 Sync_Center + Pitch_Zero; 失败则保留旧 Sync_Center */
							if (Sync_Center_Save(new_center) == 0)
							{
								Sync_Center = new_center;
								pitch_zero_saved_valid = 1;
							}
							/* Flash擦写期间CPU/中断停顿: 重新对齐DBUS接收, 否则恢复后可能解析出
							 * 一帧错位数据(摇杆/挡位/拨轮全乱), 造成底盘轮子/Yaw短暂暴走 */
							Dbus_DR16_Resync();
							/* 冻结期间Pitch未更新且已发0: 恢复后斜坡从0起、保持目标重新捕获 */
							pitch_offline_reset = 1;
						}
						else
						{
							/* 两项都没明显变化: 只更新内存目标, 不擦写Flash、不阻塞控制 */
							Sync_Center = new_center;
						}
					}
					sync_target = Sync_Center;
					sync_iout = 0.0f;
				}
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
			if (e_y > -SYNC_POS_DEAD && e_y < SYNC_POS_DEAD) e_y = 0;
			pout_y = SYNC_POS_KP * (float)e_y;
			sync_iout += SYNC_POS_KI * (float)e_y;
			if (sync_iout > SYNC_POS_ILIMIT) sync_iout = SYNC_POS_ILIMIT;
			if (sync_iout < -SYNC_POS_ILIMIT) sync_iout = -SYNC_POS_ILIMIT;
			{
				/* P + I - 速度反馈阻尼(相对角速度来自GM6020 0x205反馈, rpm);
				 * 先float限幅再转short, 避免大误差(>~547ticks)时(short)溢出翻转 */
				float out_f = pout_y + sync_iout
				              - SYNC_POS_KD_RPM * (float)CloudMotorNowSpeed[0];
				if (out_f > (float)SYNC_POS_OUT_LIMIT) out_f = (float)SYNC_POS_OUT_LIMIT;
				if (out_f < -(float)SYNC_POS_OUT_LIMIT) out_f = -(float)SYNC_POS_OUT_LIMIT;
				out_y = (short int)out_f;
			}
			PID_CloudMotor[0].error = e_y;
			PID_CloudMotor[0].OUT = out_y;
			Set_CAN1_CloudMotor(0x1FF, PID_CloudMotor[0].OUT, 0, PID_ShootMotor[0].OUT, 0);
		}
		else
		{
			/* 第二挡位校准流程: 第一挡位先用摇杆调好云台角度, 拨轮上推>1200 记为
			 * "请求锁定", 切到第二挡位后自动把当前编码器角度锁为新的 Sync_Center 并保存。
			 * 第三挡位(射击)拨轮上推是发射, 不作为锁定请求。 */
			if (FrictionSW == 1)
			{
				if (RC_CtrlData.rc_wheel > 1200)
					sync_lock_req = 1;
			}
			else
			{
				sync_lock_req = 0;
			}
			/* 第一/三挡位: Yaw 陀螺速率环 */
			if(Return180_Flag==1)
			{
				/* 新一次掉头: 清掉上一次掉头的PID残留与计时, 避免首拍微分冲击/超时计数不连续 */
				if (!ret180_active)
				{
					PID_CloudMotor[2].pout = 0;
					PID_CloudMotor[2].dout = 0;
					PID_CloudMotor[2].iout = 0;
					PID_CloudMotor[2].OUT = 0;
					PID_CloudMotor[2].error = 0;
					PID_CloudMotor[2].Last_error = 0;
					Return180_Stick = 0;
					Return180_TimeOut = 0;
				}
				ret180_active = 1;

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
					else
					{
						Return180_TimeOut=0;	/* 必须连续3次到位才算完成 */
					}
				}
			}
			else
			{
				ret180_active = 0;
				Rc0_Temp=Rc0;
			}
			{
				/* 陀螺速率误差用浮点计算(去掉原(int)(gyro*10)截断台阶);
				 * 第一挡位云台异响/抖动的原因: 原始陀螺高频噪声经 D=800 项放大、积分持续爬升,
				 * 摇杆回中静止时残留的大输出会一直顶在Yaw电机上(嗡嗡响/发热)。
				 * 处理: 陀螺低通 + 回中误差小死区 + 静止一段时间后平滑卸掉残留输出。 */
				float rate_err_f, pout_f, dout_f;

				if(yaw_fresh)
				{
					yaw_rate_f = BMI088_gyro[2];
					yaw_still_ms = 0;
				}
				else
				{
					yaw_rate_f += 0.25f * (BMI088_gyro[2] - yaw_rate_f);
				}
				rate_err_f = (float)Rc0_Temp - yaw_rate_f*10.0f;
				if(Rc0_Temp == 0 && rate_err_f > -0.4f && rate_err_f < 0.4f)
					rate_err_f = 0.0f;	/* 回中死区(约0.04rad/s): 抑制零漂/噪声导致积分爬行 */

				if(yaw_fresh)
				{
					/* 第一拍无扰启动: 以当前误差为上次误差并清零输出, 不产生冲击 */
					yaw_last_err_f = rate_err_f;
					pout_f = 0.0f;
					dout_f = 0.0f;
					yaw_out_f = 0.0f;
					yaw_fresh = 0;
				}
				else
				{
					pout_f = (float)PID_CloudMotor[0].Pdat * rate_err_f;
					dout_f = (float)PID_CloudMotor[0].Ddat * (rate_err_f - yaw_last_err_f);
				}
				yaw_last_err_f = rate_err_f;
				PID_CloudMotor[0].error = (int)rate_err_f;
				PID_CloudMotor[0].pout = (int)pout_f;
				PID_CloudMotor[0].iout += (int)((float)PID_CloudMotor[0].Idat * rate_err_f);
				if(PID_CloudMotor[0].iout>10000)PID_CloudMotor[0].iout=10000;
				if(PID_CloudMotor[0].iout<-10000)PID_CloudMotor[0].iout=-10000;
				PID_CloudMotor[0].dout = (int)dout_f;
				PID_CloudMotor[0].Last_error = (int)yaw_last_err_f;
				yaw_out_f += pout_f + (float)PID_CloudMotor[0].iout/1000.0f + dout_f;

				/* 回中且静止超过150ms: 平滑卸掉残留输出, 消除Yaw电机堵转/积分残留的嗡嗡声
				 * (偏航轴竖直, 不靠输出抵抗重力, 卸力不会掉头) */
				if(Rc0_Temp == 0 && rate_err_f == 0.0f &&
				   yaw_rate_f > -0.03f && yaw_rate_f < 0.03f)
				{
					if(yaw_still_ms < 60000) yaw_still_ms++;
				}
				else
				{
					yaw_still_ms = 0;
				}
				if(yaw_still_ms > 150)
				{
					yaw_out_f *= 0.97f;
					if(yaw_out_f > -2.0f && yaw_out_f < 2.0f) yaw_out_f = 0.0f;
				}

				if(yaw_out_f>20000.0f) yaw_out_f=20000.0f;
				if(yaw_out_f<-20000.0f) yaw_out_f=-20000.0f;
				PID_CloudMotor[0].OUT = (int)yaw_out_f;
			}
			Set_CAN1_CloudMotor(0x1FF,PID_CloudMotor[0].OUT,0,PID_ShootMotor[0].OUT,0);
		}
	}
}

void PID_Init(void)
{
	Sync_Center_Load(); /* 读取上次校准保存的云台中心角度 */
	Pitch_Zero_Load();  /* 读取上次校准保存的Pitch水平/默认零点 */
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
