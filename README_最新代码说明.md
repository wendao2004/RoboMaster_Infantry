# Infantry 最新工程说明（整理于 2026-12-26）

本文件夹是从 `e:\电控代码\InfantryNew\Infantry` 复制并整理的最新可用代码；基于 `InfantryNew` 的最新版本，合入了 2026-12-26 当天的调试修改。

- 直接烧录：`TEST_latest.hex`（等同于 `OBJ/TEST.hex`，已校验通过，约 28.6KB）
- Keil 工程：`USER/TEST.uvprojx`（已切换为 Arm Compiler 6.24，`-Os` 优化；本机 Keil 位于 `E:\stm32\MDK-ARM`）
- 已剔除 `.git`、`.vscode`、`__backup_before_infantry_port`、`*.bak*`、`*.uvguix.*` 以及调试中的临时备份文件。

## 一、烧录

ST-Link 接 C 板 SWD 口（J8：1=SWDIO，2=SWCLK，3/4=3.3V，固定脚=GND）。烧录命令：

```
STM32_Programmer_CLI.exe -c port=SWD freq=1000 -w TEST_latest.hex -v -rst
```

- 若报 `DEV_USB_COMM_ERR` 或 `No STM32 target found`：先把 SWD 时钟降到 `freq=1000`（必要时 480/240），并检查 ST-Link 是否插紧、板子是否上电。

## 二、遥控器档位（S1 三档；S2 已不参与模式切换）

| S1 位置 | 值 | 功能 |
|---|---|---|
| 上 | 1 | **第一挡位**：左摇杆前后(ch3)+左右旋转(ch2)，即旧代码手感；右摇杆控制云台 Yaw(ch0)/Pitch(ch1)；拨轮极端下拨保留 180° 转头功能；摩擦轮关 |
| 中 | 3 | **第二挡位（同步+校准）**：左摇杆前后；右摇杆左右转底盘（`Rc0×40`，限幅 1500rpm）；右摇杆上下 Pitch；YAW 电机做编码器位置环，把云台相对底盘角度锁在 `Sync_Center`；**拨轮上推 >1200 一次**把当前 `CloudMotorNowAngle[0]` 锁为新中心并写入 Flash 掉电保存；拨轮处于极端位置时底盘强制 0、禁用 180° 掉头 |
| 下 | 2 | **第三挡位（射击）**：底盘同第一挡位，摩擦轮 ON（Level2）；拨轮上推 >1200 发射，拨轮下拨 <400 手控拨盘；摩擦轮关且拨轮下拨 <400 触发 180° 转头 |

摇杆通道映射：`Rc0=ch0/24`（云台 Yaw/第二挡位底盘转向）、`Rc1=ch1/24`（Pitch）、`Rc2=ch2`（第一/三挡位底盘旋转）、`Rc3=+rc_ch3`（前后，已修正方向）。

## 三、Pitch（上下摆）当前实现

- **水平零点**：上电后 2.0~2.5 秒内取 `Roll` 均值作为 `Pitch_Zero`；这 2.5 秒内 Pitch 输出强制 0。**上电请保持云台/开发板水平静止约 2.5 秒**。
- **线性力度控制**：右摇杆上下 `Rc1` 直接线性映射为电流：`out = Rc1 × 100`，限幅 ±2700；
- **松杆保持**：松杆时以松杆瞬间的角度为目标做软位置保持（P=2，死区 10=0.1°，限幅 1500），防止回落；
- **IMU 动态限位（堵转保护）**：发力期间若 800ms 内角度变化 <0.15°（15 个 0.01° 单位）且输出 >300，判定顶到机械限位，立即停止输出并锁定，**必须先松杆解锁**后才能再次发力；
- 输出斜坡：每 ms 最多变化 80。
- 日志：`[PITCH] out:%d set:%d act:%d`，其中 `set` 显示实际电流指令，`act` 是相对零点的角度（0.01°）。

## 四、CAN 总线分配（均为 1Mbps）

| 总线 | 引脚 | 设备 / 反馈 ID | 控制帧 |
|---|---|---|---|
| CAN1 | PD0/PD1 | 底盘 M3508 ×4（0x201~0x204）、YAW GM6020 ID1（0x205）、供弹 M3508 ID7（0x207，目前不在线 `Bo:0`） | 底盘 0x200；YAW/供弹 0x1FF |
| CAN2 | PB5/PB6 | 摩擦轮 M3508 ×2（0x201/0x202）、Pitch GM6020 ID2（0x206）、DM 拨盘（反馈 0x20，控制 0x10） | 摩擦轮 0x200；Pitch 0x1FF；拨盘 0x10 |

- **拨盘 DM 已改到 CAN2**（与 Pitch 同路）：`DM_CAN1_Send` 实际使用 `CAN2_Tx_Msg` 非阻塞发送；CAN2 接收中断加入 `0x20 → DM2325_DataProcess`。
- 拨盘仍离线（`[Dial] st:0 ol:0`、红灯）：离线时固件会在 CAN2 上以 100ms/个 轮询 `scan: 0~63`（发使能帧+零力矩 MIT 帧）。扫描无回应说明电机侧还需确认：**CAN_ID=0x10、Master_ID=0x20、波特率 1Mbps、MIT 模式**（用达妙上位机 + USB-CAN 读写），同时确认 24V 供电、CANH/CANL、共地与终端电阻。

## 五、第二挡位锁定中心的掉电保存

- 存储位置：内部 Flash 扇区 3（`0x0800C000`），格式 `0x5A5A0000 | (角度&0xFFFF)`；
- 上电时 `PID_Init()` 调用 `Sync_Center_Load()` 恢复；锁定（第二挡位拨轮上推 >1200 一次）时调用 `Sync_Center_Save()`；
- 写 Flash 前：先把 CAN1/CAN2 底盘电流清零并延时 2ms，然后擦写（擦扇区时 CPU 会暂停数百毫秒，**请在车静止时锁定**）。
- 日志：`[YAW] out:%d ctr:%d`，`ctr` 即当前 `Sync_Center`。

## 六、其他改动

- **DBUS 接收**：移植了验证过的 UART4 + DMA1 Stream2 Ch4 **单缓冲 + IDLE 中断**接收（替代原双缓冲实现），避免丢帧；解析层保留最新版 `RemoteDataProcess`/`RC_Control_only_Transform`。
- **底盘静止抖动**：四轮目标≈0 且反馈转速 <15rpm 时清零 PID 输出/积分/误差（`Car_Control` 功率限制前）。
- **CAN 发送状态位**：修复 `CAN1_Tx_Staus`/`CAN2_Tx_Staus` 中移位优先级问题。
- **Pitch 控制**：见第三节（原版角度 PID 已替换为线性力度 + IMU 堵转保护）。
- **日志新增**：`[RC]` 末尾加 `wheel:%d`；新增 `[CH] set/now/out` 四轮目标/反馈/输出；`[PITCH] act` 改为相对 `Pitch_Zero` 的角度；`[YAW]` 增加 `ctr`；`[Dial]` 增加 `scan`。

## 七、修改过的文件

- `USER/Dbus_DR16.c`：单缓冲 DBUS 接收；S1 三档映射；`Rc3=+rc_ch3`；180° 转头仅第一/三挡位有效
- `USER/Control.c`：档位底盘控制、`Sync_Control`、第二挡位 YAW 编码器位置环与中心锁存、Pitch 力度控制与堵转保护、静止清零、Flash 读写
- `USER/Control.h`：`Sync_Center`、`Pitch_Zero` 声明
- `USER/DM_Motor.c` / `DM_Motor.h`：DM 发送改 CAN2 非阻塞；CAN2 拨盘 ID 扫描 `DM_Probe_Step`
- `USER/DJI_CAN_Motor.c`：CAN2 接收加入 `0x20` 拨盘反馈解析
- `HARDWARE/CAN/can.c`：TX 状态位修复
- `USER/test.c`：日志扩展、`DM_Probe_Step` 调用、`logbuf` 扩到 1024
- `SYSTEM/sys/core_cmFunc.h`、`SYSTEM/sys/sys.c`、`SYSTEM/usart/usart.c`、`USER/Dbus_DR16.h`：AC6 兼容修改
- `USER/TEST.uvprojx`：切到 Arm Compiler 6.24 + `-Os`

## 八、当前待解决 / 注意

1. **拨盘无响应**：CAN2 扫描 0~63 全无反馈，`0x20` 未出现。需达妙上位机确认电机 ID/模式/波特率（见第四节）。
2. **第二挡位拨轮操作**：本版已在拨轮极端位置强制底盘 0 并禁用 180°；如仍有异常，查看 `[RC] ... wheel` 与 `[CH]` 日志。
3. **Pitch**：本版为线性力度+堵转保护；若手感需要再调，改 `Control.c` 顶部 `PITCH_FORCE_SCALE / PITCH_OUT_LIMIT / PITCH_STALL_*` 即可。
