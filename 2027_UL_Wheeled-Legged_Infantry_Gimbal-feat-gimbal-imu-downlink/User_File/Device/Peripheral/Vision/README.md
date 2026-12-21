# USB视觉接口

云台板通过USB CDC与视觉电脑通信。当前目标帧40字节、反馈帧32字节，协议契约由[USB_PROTOCOL.md](USB_PROTOCOL.md)统一维护。

`usb_vision.cpp`负责固定长度拆帧、粘帧、错误重同步、数值校验和反馈编码。USB接收回调是目标快照的唯一写入者，读取接口复制完整快照并保留接收时间。无目标帧撤销当前参考及开火建议。

`TransportTask`在USB枚举前调用`USBVision_Init()`，注册唯一接收者。`GimbalInput`消费目标并交给现有输入仲裁，`VisionFeedback_Update`生成惯性反馈。USB发送沿用BSP在途缓冲与忙时跳过行为。

遥控与键鼠切换策略见[控制链路说明](../../../../docs/AUTOAIM_CONTROL.md)，参数归属见[云台应用](../../../Application/Gimbal/README.md)。主机验证运行`python Tests/run_gimbal_link.py`，硬件接口使用桩。
