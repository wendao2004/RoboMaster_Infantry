/***************************************************************************************************
 * 文件名称: Remote.h
 * 功能描述: 遥控器抽象接口。可通过 REMOTE_TYPE 选择 DR16 或 PS2。
 ***************************************************************************************************/

#ifndef __REMOTE_H__
#define __REMOTE_H__

#include "sys.h"
#include "Dbus_DR16.h"

#define REMOTE_TYPE_DR16    0
#define REMOTE_TYPE_PS2     1

#ifndef REMOTE_TYPE
#define REMOTE_TYPE REMOTE_TYPE_PS2
#endif

void Remote_Init(void);
void Remote_Poll(void);
void Remote_Control_Transform(void);

#endif
