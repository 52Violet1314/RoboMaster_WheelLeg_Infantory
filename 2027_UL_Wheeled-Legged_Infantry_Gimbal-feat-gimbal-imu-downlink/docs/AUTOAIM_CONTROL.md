# 云台遥控与视觉控制

GimbalBoard使用统一正式控制流程。任务入口为`Control_Task_Gimbal.cpp`，输入策略由Application维护，RobotCmd负责发布命令。

## 控制链路

```text
下板CAN3 → 上板CAN2 → BoardTransport_Poll → Remote_Gimbal_Input_Topic
图传串口10 → Referee键鼠快照
视觉电脑USB CDC → USBVision完整目标快照
  → GimbalInput_Update → SourceArbitration_Resolve → RobotCmd_Update
  → Gimbal_Update / Shoot_Update
  → Yaw状态与鼠标动作下发
```

控制任务每1ms运行，外置IMU使用UART7。键鼠控制权沿用Ctrl+S切换，右键长按300ms请求视觉。遥控通道沿用下板的零基下标，CH9总使能、CH8视觉请求。遥控数据保持50ms时效，启动或遥控过期后须先收到关闭使能帧，再接受开启。键鼠的独立控制权及100ms数据时效沿用原流程。

## 视觉切换

遥控CH9总使能有效时，CH8中档为手动云台并持续发射，高档为视觉云台并持续发射，
低档停止摩擦轮/拨弹运动及视觉，但保留总许可下的电机使能请求；完整档位与拨弹就绪条件见[输入策略](../User_File/Application/Input/README.md)。
视觉等待、无目标及过期仍按LOCK处理，高档期间的发射请求持续有效。

首次获得控制许可、失能后重新使能，以及遥控与键鼠之间切换时，RobotCmd更新板内回中序号，Gimbal重新启动两轴回中。同一来源持续更新不重复触发。回中沿用现有规则，非零手操指令、视觉绝对角或LOCK可接管。

操作者开启视觉请求后进入LOCK保持姿态，等待切入后接收的新目标。有效目标进入IMU绝对角模式，两轴参考速度为零。目标无效或超过1000ms时保持姿态，关闭请求后返回RATE手动积分。失去遥控许可时停止遥控控制，IMU及电机异常继续由现有控制与驱动保护处理。

USB由视觉独占，线路40字节目标、32字节反馈，字段偏移、符号、时间戳及编码详见[USB协议](../User_File/Device/Peripheral/Vision/USB_PROTOCOL.md)。输入适配读取完整快照，协议层只负责解析与编码。默认每10ms反馈姿态，应用参数见`Struct_Gimbal_Input_Config`。开火建议保留在协议快照中，当前不自动触发发射。

## 控制与参数

回中、LQR、重力和摩擦补偿统一由[Gimbal](../User_File/Application/Gimbal/README.md)执行，默认值在`Gimbal_Config.h`维护。Yaw使用K=[20.1618111699,0.8091097432]，Pitch使用K=[5.572786450,0.488656503]。离线模型及重算入口见[辨识目录](../sysid/README.md)。

板间角度发送在Gimbal更新后执行，0x82使用Yaw电机单圈角度和外置IMU Z轴角速度。线路约定、20ms数据时效与CAN提交语义见[Transport](../User_File/System/Transport/README.md)。

## 验证

`python Tests/run_gimbal_link.py`使用主机桩验证当前USB固定字节、遥控与键鼠视觉切换、超时恢复、新参数及上板0x82发送。真实底盘接收、方向、控制周期和机构跟踪效果仍须实机验证。
