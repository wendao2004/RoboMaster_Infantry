/***************************************************************************************************
 * 文件名称: Remote.c
 * 功能描述: 遥控器抽象层。通过 Remote.h 中的 REMOTE_TYPE 选择 DR16 或 PS2。
 ***************************************************************************************************/

#include "Remote.h"
#include "PS2.h"

static u8 PS2_Follow_Enable = 1;

#if REMOTE_TYPE == REMOTE_TYPE_PS2

static void PS2_Control_Transform(void)
{
    short int rx, ry, lx, ly;

    if (PS2_Data[1] != 0x5A && PS2_Data[1] != 0x73)
    {
        PS2_Online = 0;
        Rc0 = 0;
        Rc1 = 0;
        Rc2 = 0;
        Rc3 = 0;
        RC_CtrlData.rc_ch0 = 0;
        RC_CtrlData.rc_ch1 = 0;
        RC_CtrlData.rc_ch2 = 0;
        RC_CtrlData.rc_ch3 = 0;
        FrictionSW = 1;
        ShootSW = 0;
        DialSW_Active = 0;
        RotateSW = 1;
        RC_OffLine = 0;
        return;
    }

    PS2_Online = 1;

    rx = (short int)PS2_AnologData(PSS_RX) - 128;
    ry = (short int)PS2_AnologData(PSS_RY) - 128;
    lx = (short int)PS2_AnologData(PSS_LX) - 128;
    ly = (short int)PS2_AnologData(PSS_LY) - 128;

    Rc0 = -rx / 5;
    Rc1 = ry / 5;
    Rc2 = lx * 5;
    Rc3 = ly * 5;

    RC_CtrlData.rc_ch0 = Rc0 * 24;
    RC_CtrlData.rc_ch1 = Rc1 * 24;
    RC_CtrlData.rc_ch2 = Rc2;
    RC_CtrlData.rc_ch3 = -Rc3;

    RC_OffLine = 100;

    if (PS2_ButtonHeld(PSB_L2))
    {
        Level_set = 2;
        FrictionSW = 2;
    }
    else
    {
        FrictionSW = 1;
    }

    if (PS2_ButtonHeld(PSB_R2))
    {
        ShootSW = 0;
        DialSW_Active = 1;
    }
    else
    {
        ShootSW = 0;
        DialSW_Active = 0;
    }

    if (PS2_ButtonPressed(PSB_CROSS))
        PS2_Follow_Enable = !PS2_Follow_Enable;

    RotateSW = PS2_Follow_Enable ? 1 : 4;
}
#endif

void Remote_Init(void)
{
#if REMOTE_TYPE == REMOTE_TYPE_PS2
    PS2_Init();
#else
    Dbus_DR16_Init();
#endif
}

void Remote_Poll(void)
{
#if REMOTE_TYPE == REMOTE_TYPE_PS2
    PS2_Poll();
    PS2_Control_Transform();
#else
    (void)0;
#endif
}

void Remote_Control_Transform(void)
{
#if REMOTE_TYPE == REMOTE_TYPE_PS2
    PS2_Control_Transform();
#else
    Dbus_DR16_Control_Transform();
#endif
}
