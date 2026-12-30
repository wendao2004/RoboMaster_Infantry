# RoboMaster Infantry 电控系统

基于 **STM32F407**（RoboMaster 开发板 C 型）的步兵机器人电控程序，包含四轮底盘、云台（Yaw/Pitch）、摩擦轮发射、拨盘供弹及 DR16 遥控器解码。

> 本工程在原 RoboMaster 开源电控代码基础上整理与修改，当前为可编译、可烧录的运行版本。

---

## 功能特性

- **底盘控制**：4 × M3508（CAN1）+ C620，支持前后/旋转及下发功率限制、静止防抖
- **云台控制**
  - Yaw：GM6020（CAN1）陀螺速率环；第二挡位下切换为 GM6020 编码器位置环，锁定云台相对底盘角度
  - Pitch：GM6020（CAN2）上电水平零点校准 + 右摇杆线性力度控制 + 松杆软保持 + IMU 角度堵转限位
- **发射机构**
  - 摩擦轮：2 × M3508（CAN2）
  - 供弹电机：M3508 ID7（CAN1，可选，当前未接入）
  - 拨盘：达妙 DM 电机（CAN1），MIT 模式，固件已支持控制/反馈及离线 ID 扫描
- **遥控器**：DR16 接收机，UART4 + DMA 单缓冲接收，100 kbps DBUS 协议
- **档位切换**：S1 三挡定义（全向/同步校准/射击）
- **安全保护**
  - RC 离线 100 ms 超时停车，CAN 电机离线超时保护
  - 底盘功率限制
  - Pitch 上电标定期间禁止出力、右摇杆线性力度控制、松杆软保持、到达机械限位自动卸力
  - 第二挡位拨轮处于极端位置时强制底盘输出为 0
- **调试输出**：USB CDC 虚拟串口，定周期输出运行状态日志

---

## 硬件平台

| 项目 | 型号 / 参数 |
|---|---|
| 主控板 | RoboMaster 开发板 C 型（STM32F407IGH6，168 MHz，1 MB Flash） |
| 调试器 | ST-Link（SWD） |
| 底盘电机 | M3508 × 4 + C620 电调（CAN1，ID 1~4） |
| 云台 Yaw | GM6020（CAN1，ID 1） |
| 云台 Pitch | GM6020（CAN2，ID 2） |
| 摩擦轮 | M3508 × 2 + C620 电调（CAN2，ID 1~2） |
| 拨盘 | 达妙 DM 电机（DM2325 / DM3520-1EC，CAN1，需配置为 MIT 模式） |
| 供弹 | M3508 ID7（CAN1，可选） |
| 遥控接收机 | DJI DR16（DBUS，5 V 供电） |
| 蜂鸣器 / LED | 板载 / 外接，用于状态提示 |

### 引脚与外设

| 功能 | 外设 / 引脚 |
|---|---|
| DBUS 接收 | UART4_RX = PC11，100 kbps，DMA1_Stream2 Ch4，18 字节/帧 |
| CAN1 | PD0（RX）/ PD1（TX），1 Mbps |
| CAN2 | PB5（RX）/ PB6（TX），1 Mbps |
| BMI088 | SPI1（PB3/PB4/PA7），片选 PA4（加速度计）/ PB0（陀螺仪） |
| USB 日志 | USB OTG FS（USB CDC） |
| PWM 电机（旧） | TIM8（PC6/PI6/PI7）、TIM1（PE9/PE11/PE13/PE14） |

> SWD 下载口 J8（53261-0471）：1=SWDIO，2=SWCLK，3/4=VCC_3V3，固定脚=GND。

---

## CAN 总线与 ID 分配

两路 CAN 均为 **1 Mbps**，控制帧/反馈帧 ID 如下：

| 总线 | 设备 | 反馈 ID | 控制帧 |
|---|---|---|---|
| CAN1 | 底盘 M3508 ×4 | 0x201 ~ 0x204 | 0x200 |
| CAN1 | Yaw GM6020 ID1 | 0x205 | 0x1FF（槽 A） |
| CAN1 | 供弹 M3508 ID7 | 0x207 | 0x1FF（槽 C） |
| CAN1 | DM 拨盘 | 0x20 | 0x10 |
| CAN2 | 摩擦轮 M3508 ×2 | 0x201 / 0x202 | 0x200 |
| CAN2 | Pitch GM6020 ID2 | 0x206 | 0x1FF |

> 拨盘 CAN 线已单独改接到 **CAN1**：固件在 CAN1 发送 DM 控制帧（0x10）、在 CAN1 接收中断解析 0x20 反馈，离线 ID 扫描也在 CAN1 上进行。CAN1 同时承载 4 路底盘反馈 + Yaw 反馈 + 2 帧控制（约 7 帧/ms），因此拨盘控制/反馈帧按 `DM_SEND_DIV`（默认 5 ms，200 Hz）降频发送，避免总线饱和（需要满速率可把 `Control.c` 中 `DM_SEND_DIV` 改为 1）。

---

## 遥控器说明

摇杆通道映射：

| 通道 | 含义 | 用途 |
|---|---|---|
| ch0 | 右摇杆左右 | Yaw 速率；第二挡位下控制底盘转向 |
| ch1 | 右摇杆上下 | Pitch（线性力度） |
| ch2 | 左摇杆左右 | 第一/三挡位下底盘旋转 |
| ch3 | 左摇杆前后 | 底盘前进 / 后退 |
| 拨轮 | rc_wheel | 发射 / 手动拨盘 / 锁定中心 / 180° 转头 |
| 右拨杆 S2 | rc_s2 | 拨到下位(值 2)：拨盘反转退弹（任意挡位生效，摩擦轮状态不变） |

### S1 三档

| S1 位置 | 值 | 模式 | 说明 |
|---|---|---|---|
| 上 | 1 | 第一挡位 | 左摇杆前后 + 旋转（旧式操控手感）；右摇杆控制云台；拨轮先回中再下拨（下降沿）触发 180° 转头；摩擦轮关闭 |
| 中 | 3 | 第二挡位（同步/校准） | 左摇杆前后；右摇杆左右转底盘（满行程 `SYNC_TURN_FULL_RPM`=1500 rpm）；右摇杆上下 Pitch；Yaw 电机位置环锁定云台相对底盘角度；拨轮处于极端位置时底盘强制输出 0（**挡位内拨轮不再触发锁定**） |
| 下 | 2 | 第三挡位（射击） | 底盘同第一挡位；摩擦轮开启（高速档）；拨轮上推 >1200 发射；拨轮下拨 <400 手动控制拨盘 |

> S2（右拨杆）不参与挡位切换：拨到下位（值 2）时拨盘反转退弹（`DIAL_RETRACT_SPEED`，默认 -50 rad/s，任意挡位生效、摩擦轮状态不变）；中/上位置不触发。

---

## 控制逻辑说明

### 底盘

- M3508 速度闭环（PID + 功率限制，`Car_PowLevel_Tab`）
- 静止检测：四轮目标≈0 且反馈转速 <15 rpm 时清零 PID 输出与积分，消除静止抖动
- 第二挡位底盘转向由 `Sync_Control()` 根据右摇杆 ch0 生成

### 云台 Yaw

- 第一/三挡位：陀螺速率环（`BMI088_gyro[2]` 反馈），`Rc0` 为目标速率，具备 180° 转头逻辑
- 第二挡位：GM6020 编码器位置环（PD+I：Kp=60、Ki=0.05、速度反馈阻尼 `SYNC_POS_KD_RPM`=50/ rpm、积分限幅 ±6000、输出限幅 ±16000、死区 2 ticks），目标 `Sync_Center`（0~8191，默认 6604），支持拨轮锁定与 Flash 保存；右摇杆转向满行程目标 `SYNC_TURN_FULL_RPM`=1500 rpm
  - 校准（仅从第一挡位发起，同时标定两项）：第一挡位用摇杆把云台调到想要的朝向和俯仰默认位置 → 拨轮上推 >1200（置位 `sync_lock_req`）→ 切到第二挡位，自动把当前 Yaw 编码器角度锁为 `Sync_Center`、**同时把当前俯仰角锁为 `Pitch_Zero`（水平/默认位置）**，两项一起写 Flash（`0x0800C000`=Sync_Center，`0x0800C004`=Pitch_Zero）；任一变化量达到阈值（Yaw ≥16 ticks 或 Pitch ≥0.2°）才擦写 Flash，否则只更新内存；第三挡位拨轮上推是发射，不置位
  - `Pitch_Zero` 作为俯仰角度参考零点（`act_now=0`）并掉电保存；松杆时 Pitch 以松杆瞬间的实际角度为目标做软保持（不再自动回水平零点）
  - 第二挡位内拨轮上推/下拨只保留“底盘封锁”作用，不再触发锁定
- 挡位切换（`RotateSW` 变化）时统一复位 Yaw 位置环/速率环状态、`Return180` 计时与 `PID_CloudMotor[0]`，
  切回第一挡位的第一拍跳过微分项，避免第二挡位位置环输出/旧 `Last_error` 造成 Yaw 大电流冲击
- 180° 转头：仅在摩擦轮关闭且处于第一/三挡位时可用，需“拨轮回中后下拨”的下降沿触发（防止从第二挡位切回时拨轮仍在下方而误触发）；
  角度误差按最短路径归一化到 [-180°, 180°]，每次转向前清掉 `PID_CloudMotor[2]` 旧状态

### 云台 Pitch

- 上电 2.0~2.5 s 采样陀螺均值作为零偏 `Gyro_Bias[3]`（Mahony 中扣除）；`Pitch_Zero` 若 Flash 有保存值（第一挡位校准写入）则优先使用保存值，否则采样该窗口的 `Roll` 均值作为水平零点；期间禁止 Pitch 输出。**上电仍需静止约 2~3 s 以完成陀螺零偏标定**
- 右摇杆 `Rc1`（`rc_ch1/24`）线性映射为输出：`out = Rc1 × PITCH_FORCE_SCALE`（220），限幅 ±6000（≈5.8V）
- 松杆（`|Rc1|<=1`）时解除堵转锁，以松杆瞬间角度为目标做 IMU 软保持：误差 >0.1° 时 `out = 误差 × 2`，限幅 ±2800，避免云台自行下落
- Mahony 加速度计自适应门控：测得重力与估计重力残差 <1.2° 全信、1.2°~4° 线性衰减、>4° 忽略（防加减速/转弯线性加速度带偏 Pitch）；残差大且静止 >2 s 时自动恢复校正
- 堵转检测：发力期间 800 ms 内角度变化 <0.15° 且输出 >660，判定到达机械极限，停止输出并锁定，松杆/反向推杆解锁
- 输出斜坡：150 / ms
- 挡位切换时清软保持目标与堵转计时；RC 掉线/重连、Flash 冻结后会重置斜坡与保持状态

### 发射与拨盘

- 摩擦轮：`FricSpeedLevel_Tab = {5000, 6000, 7000}` rpm（CAN2）
- 供弹电机：M3508 ID7，速度 -200 rpm，带堵转检测/反转/暂停恢复（当前未上线）
- 拨盘：DM MIT 模式（CAN1），力矩控制（速度 PID 输出）：`DialSpeedLevel_Tab = {50, 80, 100} rad/s`；
  PID 按 1 ms 更新，控制/反馈帧每 `DM_SEND_DIV` ms（默认 5 ms）发送一帧
- 拨盘退弹：S2 拨到下位（`rc_s2 == 2`）→ 最高优先级、任意挡位 `Dial_SetSpeed = DIAL_RETRACT_SPEED`（默认 -50 rad/s 反转）；进入退弹时清 PID 积分/上次误差；S2 回中/上即恢复原逻辑
- 离线 ID 扫描：拨盘未上线时在 CAN1 上以 100 ms/个轮询 `0x00~0x3F`，发送使能帧 + 零力矩 MIT 帧；通过 `[Dial] ... scan:` 查看当前候选 ID

---

## 日志与调试

USB CDC（虚拟串口，115200 打开即可）周期性输出文本日志，主要字段：

```text
[Online] RC:xx YAW:xx PIT:xx Bo:xx F1:xx F2:xx Di:xx/xx/xx/xx
[RC] ch0:.. ch1:.. ch2:.. ch3:.. s1:.. s2:.. FricSW:.. ShootSW:.. wheel:..
[Fric] set1:.. now1:.. set2:.. now2:..
[Shoot] set:.. now:.. pid:.. cur:.. jam:..
[Dial] st:.. ol:.. v:.. set:.. out:.. scan:..
[PITCH] out:.. set:.. act:..
[YAW] out:.. ctr:..
[CH] set:a/b/c/d now:a/b/c/d out:a/b/c/d
[CAN2] cnt:.. TEC:.. <IDs>
[CAN1] cnt:.. IDs: <IDs>
```

- `[Online]` 各离线计数：非 0 表示对应设备在线（100 为满值）
- `[PITCH] act`：相对 `Pitch_Zero` 的俯仰角（0.01°）
- `[YAW] ctr`：第二挡位中心编码器值 `Sync_Center`
- `[Dial] scan`：当前扫描候选 CAN ID

---

## 目录结构

```text
├─ HARDWARE/         外设驱动
│  ├─ BEEP/          蜂鸣器
│  ├─ BMI/           BMI088 IMU
│  ├─ CAN/           CAN1/CAN2 驱动
│  ├─ DMA/           DMA 配置
│  ├─ KEY/          按键
│  ├─ LED/           LED
│  ├─ MahonyAHRS/    Mahony 姿态解算
│  ├─ SPI/           SPI1
│  ├─ STMFLASH/      内部 Flash 读写
│  ├─ TIMER/         TIM3 1ms 中断
│  └─ USB_VOFA/      USB CDC / VOFA 调试输出
├─ SYSTEM/           系统与底层初始化（时钟、延时、串口、CMSIS）
├─ USB/              ST USB 设备库（CDC 虚拟串口）
├─ USER/             应用逻辑
│  ├─ Control.c/.h   底盘、云台、发射、PID 与阈值
│  ├─ Dbus_DR16.c/.h DR16 DBUS 接收与遥控解析
│  ├─ DJI_CAN_Motor.c/.h  大疆电机 CAN 收发
│  ├─ DM_Motor.c/.h  达妙电机（拨盘）
│  ├─ test.c         main 与日志
│  ├─ Data_Transfer.c / bluetooth.c / PS2.c / Remote.c
│  └─ TEST.uvprojx   Keil MDK 工程
├─ OBJ/              编译输出（被 .gitignore 忽略）
├─ README.md
└─ keilkill.bat
```

---

## 编译与烧录

### 环境

- Keil MDK-ARM（uVision 5）
- Arm Compiler **6.24**（工程已配置，`-Os` 优化，Use MicroLIB）
- 目标芯片：STM32F407IGHx

### 编译

打开 `USER/TEST.uvprojx` 编译即可。命令行示例：

```bash
UV4.exe -b USER/TEST.uvprojx -j0 -o build.log
```

### 烧录

使用 STM32CubeProgrammer CLI：

```bash
STM32_Programmer_CLI.exe -c port=SWD freq=1000 -w OBJ/TEST.hex -v -rst
```

- 若出现 `DEV_USB_COMM_ERR` / `No STM32 target found`，可把 SWD 频率降到 `freq=1000`（或 480/240）并检查 ST-Link 接触和板子供电。

---

## 关键参数（`USER/Control.c`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `MOVE_SPEED_SCALE` | 5 | 底盘油门系数（原 3）：摇杆满行程目标轮速 = 660×5 = 3300 rpm，大于 M3508 物理极速，前段即给足扭矩，实际极速由电机/功率限制决定 |
| `CAR_SPEED_FULL_RPM` | 3300 | = `CAR_STICK_FULL × MOVE_SPEED_SCALE`，线性油门满行程目标 rpm |
| `CAR_STICK_FULL` | 660 | 摇杆满行程原始值（ch2/ch3/rc_ch0） |
| `CAR_SPEED_CMD_LIMIT` | 16384 | 轮速目标限幅 |
| `SYNC_TURN_DIR` | -1 | 第二挡位右摇杆转向方向（转向用 `rc_ch0` 原始通道走同一线性油门映射） |
| `PITCH_OUT_LIMIT` | 6000 | Pitch 力度控制最大输出（GM6020 电压指令，≈5.8V） |
| `PITCH_FORCE_SCALE` | 220 | `Rc1` 到输出的比例 |
| `PITCH_HOLD_KP` | 2 | 松杆软保持比例（每 0.01°） |
| `PITCH_HOLD_LIMIT` | 2800 | 松杆软保持最大输出 |
| `PITCH_HOLD_DEAD` | 10 | 松杆保持角度误差死区（0.01°） |
| `PITCH_OUT_RAMP` | 150 | Pitch 输出斜坡（每 ms） |
| `PITCH_STALL_MS` | 800 | 堵转检测时间 |
| `PITCH_STALL_DIFF` | 15 | 堵转角度变化阈值（0.01°） |
| `PITCH_STALL_MIN` | 660 | 堵转检测最小输出（≈3×FORCE_SCALE；堵转锁在摇杆反向或回中时立即解除） |
| `FricSpeedLevel_Tab` | 5000/6000/7000 | 摩擦轮三档速度 |
| `ShootSpeedLevel_Tab` | -200 | 供弹速度 |
| `DialSpeedLevel_Tab` | 50/80/100 | 拨盘三档速度（rad/s） |
| `DIAL_RETRACT_SPEED` | -50 | S2 下位退弹时拨盘反转速度（rad/s，负=反转，按需调） |
| `DM_SEND_DIV` | 5 | 拨盘控制/反馈帧发送间隔（ms，CAN1 降载） |
| `Car_PowLevel_Tab` | 13650/17065/20480 | 底盘限流三档（四轮电流指令绝对值之和的限幅；**不是**按裁判系统功率闭环，调大需自行确认不超当赛季底盘功率上限） |

---

## 已知问题与待办

- **拨盘未上线**：CAN1 扫描 `0x00~0x3F` 无反馈，`[Dial]` 始终 `st:0 ol:0`；红灯表示未使能。请用达妙上位机 + USB-CAN 确认电机：CAN ID=0x10、Master ID=0x20、波特率 1 Mbps、MIT 模式，并检查拨盘 CAN 线是否接在 CAN1、24 V 供电、CANH/CANL、共地与 120 Ω 终端电阻。
- **供弹 M3508 ID7 未接入**（`Bo:0`），如不需要可忽略。
- Pitch 控制参数可能需要根据实际云台惯量/负载微调（见上表）。

---

## 贡献

欢迎提交 Issue / Pull Request。提交前请：

1. 保证 `USER/TEST.uvprojx` 编译 0 Error；
2. 不提交 `OBJ/`、`*.hex`、`*.axf`、`RTE/`、`DebugConfig/` 等构建和本地文件（已在 `.gitignore` 中）；
3. 修改控制参数时在 PR 描述中说明测试条件与实际效果。

---

## 许可证

本仓库未附带独立开源许可证文件；对外分发/商用前请依据原项目及团队约定补充 `LICENSE`（如 MIT、Apache-2.0）。

## 致谢

- DJI RoboMaster 开发板 C 型参考资料
- 原开源电控代码作者与贡献者
- Mahony AHRS、ST USB 设备库、正点原子 STMFLASH 驱动等开源实现
