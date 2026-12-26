/***************************************************************************************************
 * 文件名称: PS2.c
 * 功能描述: PS2遥控器驱动，使用GPIO bit-bang方式通信
 * 接线:
 *   PS2 CLK -> PB13
 *   PS2 ATT -> PB12 (CS)
 *   PS2 CMD -> PB15 (MOSI)
 *   PS2 DAT -> PB14 (MISO)
 * 说明: PS2协议非标准SPI，硬件SPI时序不兼容，改用GPIO bit-bang
 ***************************************************************************************************/

#include "PS2.h"
#include "sys.h"

#define PS2_POLL_INTERVAL_MS 20

#define PS2_CS_H()   PBout(12)=1
#define PS2_CS_L()   PBout(12)=0
#define PS2_CLK_H()  PBout(13)=1
#define PS2_CLK_L()  PBout(13)=0
#define PS2_CMD_H()  PBout(15)=1
#define PS2_CMD_L()  PBout(15)=0
#define PS2_DAT_IN() PBin(14)

u8 PS2_Data[9] = {0};
u16 PS2_ButtonMask = 0;
static u16 PS2_LastButtonMask = 0;
u16 PS2_PressFlag = 0;
u8 PS2_Online = 0;
static u16 PS2_PollTick = 0;

static const u16 PS2_ButtonID[16] = {
    PSB_SELECT,
    PSB_L3,
    PSB_R3,
    PSB_START,
    PSB_PAD_UP,
    PSB_PAD_RIGHT,
    PSB_PAD_DOWN,
    PSB_PAD_LEFT,
    PSB_L2,
    PSB_R2,
    PSB_L1,
    PSB_R1,
    PSB_TRIANGLE,
    PSB_CIRCLE,
    PSB_CROSS,
    PSB_SQUARE
};

static void PS2_DelayShort(void)
{
    delay_us(5);
}

static void PS2_GPIO_Init(void)
{
    RCC->AHB1ENR |= 1 << 1;
    GPIO_Set(GPIOB, PIN12, GPIO_MODE_OUT, GPIO_OTYPE_PP, GPIO_SPEED_50M, GPIO_PUPD_PU);
    GPIO_Set(GPIOB, PIN13, GPIO_MODE_OUT, GPIO_OTYPE_PP, GPIO_SPEED_50M, GPIO_PUPD_PU);
    GPIO_Set(GPIOB, PIN14, GPIO_MODE_IN,  0,               0,              GPIO_PUPD_PU);
    GPIO_Set(GPIOB, PIN15, GPIO_MODE_OUT, GPIO_OTYPE_PP, GPIO_SPEED_50M, GPIO_PUPD_PU);
    PS2_CS_H();
    PS2_CLK_H();
    PS2_CMD_H();
}

static u8 PS2_Cmd(u8 cmd)
{
    u8 res = 0;
    u8 i;

    for (i = 0; i < 8; i++)
    {
        if (cmd & (1 << i))
            PS2_CMD_H();
        else
            PS2_CMD_L();

        delay_us(2);

        PS2_CLK_L();
        delay_us(8);
        PS2_CLK_H();
        delay_us(8);

        if (PS2_DAT_IN())
            res |= (1 << i);
    }
    PS2_CMD_H();
    return res;
}

static void PS2_ShortPoll(void)
{
    PS2_CS_L();
    delay_us(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x42);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_CS_H();
    delay_us(16);
}

static void PS2_EnterConfig(void)
{
    PS2_CS_L();
    delay_us(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x43);
    PS2_Cmd(0x00);
    PS2_Cmd(0x01);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_CS_H();
    delay_us(16);
}

static void PS2_TurnOnAnalogMode(void)
{
    PS2_CS_L();
    PS2_Cmd(0x01);
    PS2_Cmd(0x44);
    PS2_Cmd(0x00);
    PS2_Cmd(0x01);
    PS2_Cmd(0x03);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_CS_H();
    delay_us(16);
}

static void PS2_VibrationMode(void)
{
    PS2_CS_L();
    delay_us(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x4D);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x01);
    PS2_CS_H();
    delay_us(16);
}

static void PS2_ExitConfig(void)
{
    PS2_CS_L();
    delay_us(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x43);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    PS2_CS_H();
    delay_us(16);
}

static void PS2_SetInit(void)
{
    PS2_ShortPoll();
    PS2_ShortPoll();
    PS2_ShortPoll();
    PS2_EnterConfig();
    PS2_TurnOnAnalogMode();
    PS2_VibrationMode();
    PS2_ExitConfig();
}

void PS2_Init(void)
{
    PS2_GPIO_Init();
    delay_ms(100);
    PS2_SetInit();
    delay_ms(10);
}

void PS2_ReadData(void)
{
    u8 byte;

    PS2_ClearData();
    PS2_CS_L();
    delay_us(16);

    PS2_Data[0] = PS2_Cmd(0x01);
    PS2_Data[1] = PS2_Cmd(0x42);

    for (byte = 2; byte < 9; byte++)
    {
        PS2_Data[byte] = PS2_Cmd(0x00);
        delay_us(10);
    }

    PS2_CS_H();
    PS2_LastButtonMask = PS2_ButtonMask;
    PS2_ButtonMask = ((u16)PS2_Data[4] << 8) | PS2_Data[3];
    PS2_PressFlag = PS2_LastButtonMask & ~PS2_ButtonMask;
}

void PS2_Poll(void)
{
    if (PS2_PollTick == 0)
    {
        PS2_ReadData();
        PS2_PollTick = PS2_POLL_INTERVAL_MS;
    }
    else
    {
        PS2_PollTick--;
    }
}

void PS2_ClearData(void)
{
    u8 i;
    for (i = 0; i < 9; i++)
    {
        PS2_Data[i] = 0x00;
    }
}

u8 PS2_AnologData(u8 index)
{
    if (index >= 5 && index <= 8)
        return PS2_Data[index];
    return 0;
}

u8 PS2_ButtonPressed(u8 button_id)
{
    u8 i;
    for (i = 0; i < 16; i++)
    {
        if (PS2_ButtonID[i] == button_id)
            return (PS2_PressFlag & (1 << i)) ? 1 : 0;
    }
    return 0;
}

u8 PS2_ButtonHeld(u8 button_id)
{
    u8 i;
    for (i = 0; i < 16; i++)
    {
        if (PS2_ButtonID[i] == button_id)
            return (PS2_ButtonMask & (1 << i)) ? 0 : 1;
    }
    return 0;
}
