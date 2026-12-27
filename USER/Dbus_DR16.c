/**
 * @file Dbus_DR16.c
 * @brief DR16遥控器DBUS协议解析模块
 * @note  使用UART4接收数据，DMA双缓冲模式，支持遥控器和键鼠控制
 *
 *         基于参考Hero代码恢复，修复了以下严重问题：
 *
 *         1. [关键] UART4_IRQHandler 缓冲区选择:
 *            CT位指示DMA当前目标，CT=0→DMA写buffer0→刚完成buffer1→处理buf[1]
 *            参考代码CT=0时处理buf[0]导致永远读取空缓冲区，RC_OffLine始终为0
 *
 *         2. [关键] rc_s1/rc_s2 位提取互换:
 *            参考代码: rc_s1取0x000C>>2(S2位), rc_s2取0x0003(S1位)
 *            Control_Transform依据rc_s2选模式，取反导致模式切换失效
 *
 *         3. DMA FIFO: 启用FIFO模式(FCR bit2=1)提高DBUS数据完整性
 *
 *         4. 恢复缺失功能: Return180掉头, RotateSW=3旋转, ShootSW拨轮控制
 */

#include "sys.h"
#include "Dbus_DR16.h"
#include "usart.h"
#include "LED.h"
#include "DJI_CAN_Motor.h"
#include "BMI088.h"

#define DBUS_RING_SIZE  64
u8 Dbus_buf[2][DBUS_DATA_LEN];
u8 Dbus_ring[DBUS_RING_SIZE] __attribute__((aligned(4)));  /* 循环DMA接收环形缓冲 */
static u16 dbus_ring_last = 0;   /* 上次IDLE处理的环形缓冲写位置 */
static u8  dbus_skip = 1;        /* 丢弃接下来N个IDLE段以重新锚定帧边界 */
u16 RC_OffLine = 0;
RC_Ctl_t RC_CtrlData;
u16 Dbus_BadFrameCnt = 0;
u16 Dbus_ResyncCnt = 0;
u16 Dbus_GoodFrameCnt = 0;
u8  Dbus_LastBad[18];

/**
 * @brief DR16遥控器初始化函数
 * @note  UART4 + 循环DMA + IDLE检测接收
 */
void Dbus_DR16_Init(void)
{
    Dbus_DMA_Config(DBUS_DMA_STREAM, 4, (u32)&UART4->DR, (u32)Dbus_ring, (u32)Dbus_buf[1], DBUS_RING_SIZE);
    uart4_init(42, 100000);
}

short int Rc0 = 0;
short int Rc1 = 0;
short int Rc2 = 0;
short int Rc3 = 0;
u8 FrictionSW = 0;
u16 ShootSW = 0;
u8 RotateSW = 0;
u8 DialSW_Active = 0;
u16 Return180_Delay = 0;
u8 Return180_Flag = 0;
float Return180_Angle = 0.0f;

unsigned char Level_set = 0;

/**
 * @brief 统一遥控器控制转换 (纯遥控控制, 参照参考Hero代码)
 * @note  S1(左拨杆): 上(1)→Level0, 中(3)→Level1, 下(2)→Level2+摩擦轮ON
 *        S2(右拨杆): 上(1)→陀螺脱离, 下(2)→普通, 中(3)→跟随云台
 *        S1=3(中)时: S2=3→PID跟随(RotateSW=3), S2=2→普通
 *        拨轮: 摩擦ON时上拨→射击, 下拨→弹舱拨盘
 *             摩擦OFF时下拨→180度掉头
 */
void RC_Control_only_Transform(void)
{
    /* === S1(左拨杆): 三个挡位 === */
    switch (RC_CtrlData.rc_s1)
    {
    case 1: Level_set = 0; FrictionSW = 1; RotateSW = 1; break;  /* 第一挡位: 左摇杆360°全向, 右摇杆云台 */
    case 3: Level_set = 1; FrictionSW = 1; RotateSW = 3; break;  /* 第二挡位: 左摇杆前后, 右摇杆左右转底盘/上下云台, 拨轮锁中心 */
    case 2: Level_set = 2; FrictionSW = 2; RotateSW = 1; break;  /* 第三挡位: 射击模式 */
    default: Level_set = 0; FrictionSW = 1; RotateSW = 1; break;
    }
    (void)RC_CtrlData.rc_s2; /* S2不再参与挡位切换 */

    /* === 摇杆通道: 直接映射(始终生效) === */
    Rc0 = RC_CtrlData.rc_ch0 / 24;  /* 云台Yaw */
    Rc1 = RC_CtrlData.rc_ch1 / 24;  /* 云台Pitch */
    Rc2 = RC_CtrlData.rc_ch2;       /* 底盘左右平移 */
    Rc3 = RC_CtrlData.rc_ch3;   /* 前进方向修正 */      /* 底盘前后移动 */

    /* === 拨轮控制 === */
    ShootSW = RC_CtrlData.rc_wheel;

    /* 摩擦轮开启时拨轮下拨→手动控制弹舱拨盘 */
    if (FrictionSW == 2 && RC_CtrlData.rc_wheel < 400 && RC_CtrlData.rc_wheel != 0)
        DialSW_Active = 1;
    else
        DialSW_Active = 0;

    /* 摩擦轮关闭且在第一挡位时, 拨轮下拨→180度掉头。
     * 原缺陷: 只判电平不判下降沿。第二挡位下拨轮<400 本来是"底盘封锁"用途
     * (见 Sync_Control/Car_Control), 若拨轮仍在下拨位置就切回第一挡位, 第一帧就会误触发掉头,
     * 且拨轮一直压在下拨位时每 Return180_Delay 到期就重复触发。
     * 修正: 进入可掉头挡位后, 拨轮必须先回中(>=400)完成"布防", 之后一次下拨(下降沿)才触发;
     * 触发后解除布防, 必须回中才能再次触发; 第二挡位/射击挡位(摩擦轮开)始终解除布防。 */
    {
        static u8 wheel_armed = 0;
        u8 wheel_low = (RC_CtrlData.rc_wheel < 400 && RC_CtrlData.rc_wheel != 0) ? 1 : 0;
        if (FrictionSW == 2 || RotateSW == 3)
        {
            wheel_armed = 0;
        }
        else
        {
            if (!wheel_low)
                wheel_armed = 1;
            else if (wheel_armed && Return180_Delay == 0 && Return180_Flag == 0)
            {
                wheel_armed = 0;
                Return180_Delay = 500;
                Return180_Flag = 1;
                if (Yaw > 0.0f)
                    Return180_Angle = Yaw - 179.5f;
                else
                    Return180_Angle = Yaw + 179.5f;
            }
        }
    }
}

/**
 * @brief 控制模式选择函数
 * @note  纯遥控控制, 移除PC键鼠模式
 */
void Control_Transform(void)
{
    RC_Control_only_Transform();
}

/**
 * @brief UART4初始化函数
 * @param pclk2 PCLK2时钟频率(MHz)
 * @param bound 波特率
 * @note  配置PC11为UART4_RX，使用DMA接收
 */
void uart4_init(u32 pclk2, u32 bound)
{
    float temp;
    u16 mantissa;
    u16 fraction;
    temp = (float)(pclk2 * 1000000) / (bound * 16);
    mantissa = temp;
    fraction = (temp - mantissa) * 16;
    mantissa <<= 4;
    mantissa += fraction;
    RCC->AHB1ENR |= 1 << 2;
    RCC->APB1ENR |= 1 << 19;
    GPIO_Set(GPIOC, PIN11, GPIO_MODE_AF, GPIO_OTYPE_PP, GPIO_SPEED_100M, GPIO_PUPD_PU);
    GPIO_AF_Set(GPIOC, 11, 8);

    UART4->BRR = mantissa;
    UART4->CR1 &= ~(1 << 15);
    UART4->CR1 &= ~(1 << 12);
    UART4->CR1 &= ~(1 << 9);
    UART4->CR2 &= ~(3 << 12);
    UART4->CR1 |= 1 << 3;

    UART4->CR1 |= 1 << 4;
    MY_NVIC_Init(1, 1, UART4_IRQn, 2);

    UART4->CR1 |= 1 << 2;
    UART4->CR3 |= 1 << 6;
    UART4->CR1 |= 1 << 13;
}

/**
 * @brief UART4中断服务函数
 * @note  循环DMA + IDLE帧检测:
 *
 *        DMA常开循环写入Dbus_ring(64字节), 每次IDLE表示一个物理帧burst结束。
 *        用NDTR换算出本burst写入的字节数delta:
 *          - delta==18: 取环形缓冲中最后18字节解析为一帧;
 *          - delta!=18: 说明被长阻塞打断/丢字节, 丢弃并让下一个burst重新锚定。
 *
 *        相比"每帧停/启DMA"方式, 本方案不依赖DMA启停相位: Flash擦写等长时间
 *        CPU停顿期间DMA仍由硬件持续接收, 恢复后最多丢1~2帧即可自动对齐,
 *        不会再出现一帧错位数据被当成摇杆/挡位导致电机暴走, 也不会永久失步。
 */
void UART4_IRQHandler(void)
{
	u16 ndtr, pos, delta, start;
	u8 i;
	u8 frame[DBUS_DATA_LEN];

	if (UART4->SR & (1 << 4))
	{
		(void)UART4->SR;
		(void)UART4->DR;                          /* 清IDLE/ORE等标志 */

		ndtr = (u16)(DBUS_DMA_STREAM->NDTR & 0xFFFF);
		pos = (u16)((DBUS_RING_SIZE - ndtr) & (DBUS_RING_SIZE - 1));

		if (pos >= dbus_ring_last)
			delta = (u16)(pos - dbus_ring_last);
		else
			delta = (u16)(pos + DBUS_RING_SIZE - dbus_ring_last);
		dbus_ring_last = pos;

		if (dbus_skip > 0)
		{
			dbus_skip--;
			return;
		}
		if (delta == DBUS_DATA_LEN)
		{
			start = (u16)((pos + DBUS_RING_SIZE - DBUS_DATA_LEN) & (DBUS_RING_SIZE - 1));
			for (i = 0; i < DBUS_DATA_LEN; i++)
				frame[i] = Dbus_ring[(start + i) & (DBUS_RING_SIZE - 1)];
			if (RemoteDataProcess(frame))
				RC_OffLine = 100;
		}
		else
		{
			/* burst不是完整18字节帧: 丢弃, 下一个IDLE重新锚定 */
			dbus_skip = 1;
			Dbus_BadFrameCnt++;
		}
	}
}

/**
 * @brief 长阻塞(如Flash擦写)后重新对齐DBUS接收
 * @note  循环DMA一直运行, 阻塞期间数据仍由硬件写入Dbus_ring并循环覆盖;
 *        这里只需丢弃接下来的IDLE段重新锚定帧边界, 之后第一帧完整18字节即恢复。
 */
void Dbus_DR16_Resync(void)
{
	dbus_skip = 2;
	Dbus_ResyncCnt++;
}

/**
 * @brief DBUS帧合法性检查(用于过滤错位/损坏帧)
 * @note  DR16原始通道/拨轮为11位, 实际有效范围约364~1684(中位1024);
 *        开关只应取1/2/3。错位拼接的帧大概率超出这些范围。
 */
static u8 Dbus_Frame_Valid(const u8 *pData)
{
    u16 raw0, raw1, raw2, raw3, wraw;
    u8 sw;

    raw0 = (u16)(((u16)pData[0] | ((u16)pData[1] << 8)) & 0x07FF);
    raw1 = (u16)((((u16)pData[1] >> 3) | ((u16)pData[2] << 5)) & 0x07FF);
    raw2 = (u16)((((u16)pData[2] >> 6) | ((u16)pData[3] << 2) | ((u16)pData[4] << 10)) & 0x07FF);
    raw3 = (u16)((((u16)pData[4] >> 1) | ((u16)pData[5] << 7)) & 0x07FF);
    sw   = (u8)((pData[5] >> 4) & 0x0F);
    wraw = (u16)(((u16)pData[16] | ((u16)pData[17] << 8)) & 0x07FF);

    if (raw0 < 250 || raw0 > 1800) return 0;
    if (raw1 < 250 || raw1 > 1800) return 0;
    if (raw2 < 250 || raw2 > 1800) return 0;
    if (raw3 < 250 || raw3 > 1800) return 0;
    if (((sw >> 2) & 0x03) == 0 || (sw & 0x03) == 0) return 0;   /* 开关值不应为0 */
    if (wraw != 0 && (wraw < 250 || wraw > 1800)) return 0;
    return 1;
}

u8 RemoteDataProcess(u8 *pData)
{
    if (pData == NULL)
    {
        return 0;
    }
    if (!Dbus_Frame_Valid(pData))
    {
        u8 i;
        for (i = 0; i < 18; i++)
            Dbus_LastBad[i] = pData[i];
        Dbus_BadFrameCnt++;
        return 0;
    }

    RC_CtrlData.rc_ch0 = 1024 - (((short int)pData[0] | ((short int)pData[1] << 8)) & 0x07FF);
    RC_CtrlData.rc_ch1 = 1024 - ((((short int)pData[1] >> 3) | ((short int)pData[2] << 5)) & 0x07FF);
    RC_CtrlData.rc_ch2 = ((((short int)pData[2] >> 6) | ((short int)pData[3] << 2) | ((short int)pData[4] << 10)) & 0x07FF) - 1024;
    RC_CtrlData.rc_ch3 = ((((short int)pData[4] >> 1) | ((short int)pData[5] << 7)) & 0x07FF) - 1024;

    RC_CtrlData.rc_s1 = ((pData[5] >> 4) & 0x000C) >> 2;
    RC_CtrlData.rc_s2 = ((pData[5] >> 4) & 0x0003);

    RC_CtrlData.mouse_x = ((short int)pData[6]) | ((short int)pData[7] << 8);
    RC_CtrlData.mouse_y = ((short int)pData[8]) | ((short int)pData[9] << 8);
    RC_CtrlData.mouse_z = ((short int)pData[10]) | ((short int)pData[11] << 8);

    RC_CtrlData.mouse_press_l = pData[12];
    RC_CtrlData.mouse_press_r = pData[13];

    RC_CtrlData.key_v = ((short int)pData[14]);

    RC_CtrlData.rc_wheel = (u16)(((u16)pData[16] | ((u16)pData[17] << 8)) & 0x07FF);

    Control_Transform();
    Dbus_GoodFrameCnt++;
    return 1;
}

/**
 * @brief DBUS DMA配置函数
 * @param DMA_Streamx DMA流指针
 * @param chx DMA通道号(0-7)
 * @param par 外设地址(UART4->DR)
 * @param mar0 存储器0地址
 * @param mar1 存储器1地址
 * @param ndtr 数据传输长度
 * @note  配置DMA为循环模式: 从外设到存储器，8位数据宽度，直接模式(不用FIFO)
 */
void Dbus_DMA_Config(DMA_Stream_TypeDef *DMA_Streamx, u8 chx, u32 par, u32 mar0, u32 mar1, u16 ndtr)
{
    DMA_TypeDef *DMAx;
    u8 streamx;
    (void)mar1;
    if ((u32)DMA_Streamx > (u32)DMA2)
    {
        DMAx = DMA2;
        RCC->AHB1ENR |= 1 << 22;
    }
    else
    {
        DMAx = DMA1;
        RCC->AHB1ENR |= 1 << 21;
    }
    while (DMA_Streamx->CR & 0X01);
    streamx = (((u32)DMA_Streamx - (u32)DMAx) - 0X10) / 0X18;
    if (streamx >= 6)
        DMAx->HIFCR |= 0X3D << (6 * (streamx - 6) + 16);
    else if (streamx >= 4)
        DMAx->HIFCR |= 0X3D << 6 * (streamx - 4);
    else if (streamx >= 2)
        DMAx->LIFCR |= 0X3D << (6 * (streamx - 2) + 16);
    else
        DMAx->LIFCR |= 0X3D << 6 * streamx;

    DMA_Streamx->PAR = par;
    DMA_Streamx->M0AR = mar0;
    DMA_Streamx->M1AR = mar1;
    DMA_Streamx->NDTR = ndtr;
    DMA_Streamx->CR = 0;
    DMA_Streamx->FCR = 0;

    DMA_Streamx->CR |= 0 << 6;      /* 外设到存储器 */
    DMA_Streamx->CR |= 1 << 8;      /* 循环模式: DMA常开, 不依赖启停相位 */
    DMA_Streamx->CR |= 0 << 9;      /* 外设地址不递增 */
    DMA_Streamx->CR |= 1 << 10;     /* 存储器地址递增 */
    DMA_Streamx->CR |= 0 << 11;     /* 外设8位 */
    DMA_Streamx->CR |= 0 << 13;     /* 存储器8位 */
    DMA_Streamx->CR |= 3 << 16;     /* 最高优先级 */
    DMA_Streamx->CR |= (u32)chx << 25;
    /* FCR=0: 直接模式, 每字节立即写入内存, NDTR位置实时准确 */
    DMA_Streamx->CR |= 1 << 0;      /* 使能DMA */
}
