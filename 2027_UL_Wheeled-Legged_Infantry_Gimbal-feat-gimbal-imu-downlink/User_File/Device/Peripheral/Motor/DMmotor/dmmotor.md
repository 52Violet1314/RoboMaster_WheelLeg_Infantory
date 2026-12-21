# DM 电机驱动

本驱动通过 `Class_DMMotor` 适配当前工程的 `bsp_can`，提供 DM-J4310-2EC V1.2 手册列出的四种控制接口：MIT、位置-速度、速度和力位混控。实际可用模式取决于电机型号与固件版本，不能仅凭接口存在判断电机支持该模式。

## 使用前配置

DM-J3507-2EC V1.1（2026-04-13）PDF第9至13页与现有MIT、位置速度、速度、模式写入接口一致。
第10页列出的示例映射为PMAX=12.566、VMAX=100、TMAX=5，必须以电机调试助手实际值为准。
该PDF第4页列出减速比1:7、额定0.8 N·m、峰值3 N·m；用户提供图片的10:1、3/7 N·m与之不同，
机构配置应在硬件参数确认后启用。驱动按协议rad、rad/s、N·m编解码，减速比换算由机构层明确。
反馈D0按手册为`ID | (ERR << 4)`，使用大于0x0F的控制ID会覆盖状态位，
例如0x62的raw=7无法区分使能及部分故障。新增设备应选低四位ID，以保留完整状态码。

显式调用`SetMode()`后，`IsModeConfirmed()`仅在收到匹配且未超时的寄存器应答后为真。
等待或超时期间ready保持false，应用可重试模式写入；超时不等于模式已执行。
总线进入恢复时设备停止ready，成功重启后还须收到当前恢复代次的新反馈才能恢复控制许可。
连续接口拒绝NaN/Inf，返回false且保留上次提交结果。

达妙调试助手中的模式必须与 `Init()` 的模式及代码调用的控制接口一致。`Init()` 只设置本地实例并注册反馈回调，不会修改电机内部模式或映射参数。`can_id` 对应 CAN ID，`master_id` 对应 Master ID（反馈帧 ID）。以下是驱动默认编码范围，使用前必须与调试助手实际读出的数值核对：

- 位置：`-12.5 ~ 12.5 rad`
- 速度：`-30 ~ 30 rad/s`
- 力矩：`-10 ~ 10 N·m`
- MIT Kp：`0 ~ 500`
- MIT Kd：`0 ~ 5`

PMAX/VMAX/TMAX 是协议映射范围，不代表电机的额定或峰值能力；输出力矩、速度和控制增益应由应用层按电机和负载单独限制。所有模式的反馈解码均使用这些范围。

三个映射范围参数必须是有限正数。`can_id`接受8位值，包含当前Pitch使用的`0x00`，反馈首字节以低四位核对节点号；`master_id`是标准CAN ID（`0x000~0x7FF`）。`Init()`校验模式、总线、反馈ID和映射范围。同一总线上的电机须使用不同的控制ID和反馈ID，并检查返回值。

## 初始化和通用命令

```c
Class_DMMotor motor;

motor.Init(&hfdcan1,
           0x01,
           0x00,
           Enum_DMMotor_Mode::SPEED); // FDCAN、CAN ID、Master ID、模式
motor.RequestEnabled(true);
motor.RequestEnabled(false);
motor.ClearError();
motor.SetZeroPosition();
```

`RequestEnabled(bool)`维护Application期望许可。首次Enable后等待新反馈。10ms无反馈或报告故障时禁止ready，提交安全目标及Disable，故障时追加ClearError。随后等待新的无故障失能反馈，在Application仍请求使能时重新Enable，再等待新的使能反馈恢复ready。关闭请求始终阻止重新使能。

TIM1msTask每1ms调用ServiceAll，ISR仅登记请求。普通失败命令10ms限频重试，清错后的等待周期100ms。总线恢复由BSP处理，设备必须收到当前恢复代次的新反馈。软件提交成功不代表设备执行。

```c
motor.Init(&hfdcan1, 0x01, 0x00,
           Enum_DMMotor_Mode::MIT, true, 12.5f, 30.0f, 10.0f);
```

## 同时使用 J4310 和 H6215

为每台电机创建独立实例，通过 `Init()` 的最后三个参数分别传入 PMAX、VMAX、TMAX，无需修改驱动默认值。下面的 `pmax4310` 等变量需由应用层按各自电机实际读数定义，CAN ID 和 Master ID 也需与电机配置一致：

```c
static Class_DMMotor motor4310;
static Class_DMMotor motor6215;

bool ok4310 = motor4310.Init(
    &hfdcan1, 0x01, 0x11, Enum_DMMotor_Mode::MIT, false,
    pmax4310, vmax4310, tmax4310);

bool ok6215 = motor6215.Init(
    &hfdcan1, 0x02, 0x12, Enum_DMMotor_Mode::MIT, false,
    pmax6215, vmax6215, tmax6215);
```

应用层应检查每个初始化结果，仅对成功初始化的实例发送控制命令。当前没有单独修改映射范围的 setter，也没有写入电机内部 PMAX/VMAX/TMAX 的公开接口；在调试助手中配置电机参数后，初始化一次本地实例即可。

[H6215 V1.0 手册](https://wiki.aifitlab.com/damiao-docs/dm-h6215-v10-motor-instruction-manual) 列出 MIT、位置-速度和速度三种模式，尚不能据此确认力位混控支持。该手册写参数回包表使用 `0x33`，与文字描述存在矛盾；当前驱动仅识别 `0x55 / 0x0A` 模式回包，使用 H6215 动态切换模式前需核对实际固件回包。如果返回 `0x33`，需要先适配参数回包识别，避免落入普通反馈解码。

## 控制模式

### MIT 模式

发送 ID 为 `can_id`，位置、速度、Kp、Kd 和力矩被压缩到 8 字节控制帧：

```c
motor.SetMIT(position_rad, velocity_rad_s, kp, kd, torque_nm);
```

只使用力矩前馈时可以调用：

```c
motor.SetTorque(1.0f);
```

该接口等价于 Kp、Kd、位置和速度均为零的 MIT 控制帧，因此电机必须配置为 MIT 模式。

`DM_KP_MIN/MAX` 和 `DM_KD_MIN/MAX` 定义协议中 Kp、Kd 的编码范围，分别为 `0~500` 和 `0~5`，两者均编码为 12 位整数。实际增益由 `SetMIT()` 的 `kp`、`kd` 参数传入，每个实例可以不同；调参时不应修改协议范围常量。

```text
输出力矩 = Kp × (目标位置 − 实际位置)
         + Kd × (目标速度 − 实际速度)
         + 前馈力矩
```

### 位置-速度模式

发送 ID 为 `0x100 + can_id`，数据包含 4 字节目标位置和 4 字节速度上限幅值。反向安装只翻转位置，速度上限始终非负。

```c
motor.SetPositionSpeed(1.0f, 2.0f); // 1 rad，2 rad/s
```

`reverse=true` 会同时反转目标位置和目标速度的符号；它们必须与电机端模式契约一致。

### 速度模式

发送 ID 为 `0x200 + can_id`，数据为 4 字节速度：

```c
motor.SetSpeed(1.0f); // 1 rad/s
```

### 力位混控模式

发送 ID 为 `0x300 + can_id`。速度限幅范围为 `0~100 rad/s`，电流限幅使用最大相电流的标幺比例 `0~1`：

```c
motor.SetForcePosition(1.0f, 5.0f, 0.2f);
```

此接口在 `reverse=true` 时反转位置，速度限幅仍编码为非负幅值；旧文档关于速度限幅变负的限制已不适用。

### CAN 切换模式

通过异步队列向 `0x7FF` 发送控制模式寄存器 `0x0A` 的写请求，电机参数修改不会自动保存到 Flash：

```c
motor.SetMode(Enum_DMMotor_Mode::POSITION_SPEED);
```

- `SetMode()` 非阻塞，返回命令入队结果：`true` 表示已入队；参数非法、其他模式仍待应答或入队失败时返回 `false`。返回值不代表电机已经切换成功。
- 请求成功入队后记录待确认模式，只有收到等待期限内、目标匹配的 `0x55 / 0x0A` 回包才更新软件模式。入队失败时保留原模式。
- 已识别的模式参数回包不参与位置、速度、力矩等普通反馈解码，重复或过期回包也不会覆盖已确认模式。
- 等待期间允许重发相同目标，但不会延长原来的超时；不同目标需等待当前请求确认或超时。
- 超时基于 `SYS_Timestamp.Get_Now_Microsecond()` 的整数微秒计时，阈值为 `250000 us`。清除动作在下一次 `SetMode()` 或通过基础校验的接收回调中执行，没有独立定时器；没有后续调用或反馈时，不会在第 250 ms 自动执行代码。
- 超时只清除等待标志，不推断电机端是否已切换成功，也不发送回退命令。通信恢复后需重新确认两端模式。

使用前应确保工程的 `SYS_Timestamp` 和 CAN 发送任务已经初始化。首次接入可先通过调试助手设置并保存控制模式，再使用一致的 `Init()` 参数。

浮点数据使用 STM32 的 IEEE 754 单精度小端格式。四个控制接口均更新 BSP 周期发送槽，实际发送由 `Can_Tx_Task` 完成，因此控制任务应周期调用当前模式对应的接口。

## 反馈

收到 Master ID 对应的反馈后，统一从 `Struct_DMMotor_Feedback feedback` 读取，
调试器展开 `motor.feedback` 即可集中查看：

```c
motor.feedback.state;
motor.feedback.position;
motor.feedback.total_position;
motor.feedback.velocity;
motor.feedback.torque;
motor.feedback.mos_temperature;
motor.feedback.rotor_temperature;
```

位置单位为 rad，速度为 rad/s，转矩为 N*m，温度为摄氏度；`state` 保留协议状态码。
反馈包含电机 ID 校验，并支持多圈位置累计和方向反转。

MIT 的 `kp`、`kd` 是发给电机内部控制器的控制参数，不属于反馈；当前驱动没有本地 PID 对象。
直接读取公开 feedback 结构体不保证跨中断一致性；控制计算应使用
`GetFeedbackSnapshot()`。其中 `requested_enabled` 为 Application 请求，`online` 为
Daemon 即时判断的合法运动反馈（`age < 10 ms`），`actual_enabled` 为反馈 `state == 1`，`fault` 为在线且状态既非失能也非使能，`ready` 为
请求使能、在线、实际使能、无故障、位置反馈已建立且没有待提交的离线失能；协议状态仍保存在 `feedback.state` 供诊断。`IsHealthy()` 等价于
`ready`。失能或反馈失效时，正常控制入口只发布安全目标；MIT 安全目标的
P/V/Kp/Kd/Torque 全为零。

所有 `SetXXX()` 控制入口都返回软件周期槽更新结果，不表示设备已执行。
`RequestEnabled(false)` 在首次请求或 `true→false` 边沿立即尝试覆盖旧周期目标；失败时由 `ServiceAll()` 补交。`ServiceAll()` 在未就绪且请求使能时也覆盖旧周期目标，并根据在线反馈维护设备协议期望状态，
清错由上层在合适时机显式请求，驱动不把 fault 自动解释为整车恢复许可。

## 接入示例

[双达妙云台](../../../../Application/Gimbal/README.md) 已由 ControlTask 接入，默认关闭
云台编译选项。以下是独立速度模式接入示例，不是云台的 MIT 控制实现：

- FDCAN1
- CAN ID：`0x01`
- Master ID：`0x00`
- 原生速度模式，发送 ID `0x201`
- 启动后等待 `2000 ms` 再使能
- 目标速度 `1.0 rad/s`
- 每 `1 ms` 刷新速度指令

```c
static Class_DMMotor dm_motor;

bool motor_ready = dm_motor.Init(
    &hfdcan1, 0x01, 0x00, Enum_DMMotor_Mode::SPEED);
if (motor_ready)
{
    osDelay(2000);
    dm_motor.RequestEnabled(true);
    dm_motor.SetSpeed(1.0f);
}

for (;;)
{
    osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);
    if (motor_ready)
    {
        dm_motor.SetSpeed(1.0f);
    }
}
```

应用请求停止时调用电机的失能请求；电机在首次请求或 `true→false` 边沿立即尝试发布安全周期目标并提交一次 Disable，之后低频服务补交失败项，并根据在线反馈纠正失能状态：

```c
motor.RequestEnabled(false);
```

以上调用通过 CAN 发送，不构成独立的硬件急停机制。

## 验证记录

当前修改已通过 Debug 构建及主机协议回归：模式确认前后发送 ID、参数回包与重复回包隔离、入队失败、`249999/250000 us` 超时边界、同目标重试不延期、迟到回包以及跨 32 位微秒边界。尚未完成电机实机验证。
