# USB视觉接口

协议依据用户提供的《infantry-cwr串口协议_电控对接.md》。PA11为D−，PA12为D+，
USB_OTG_HS使用内置PHY、Full Speed和CDC。TransportTask在USB枚举前注册USBVision接收回调，
云台板CDC由视觉独占。旧UART1协议源码及诊断继续保留。

## 线路数据

固定FE头、0D尾，大端IEEE754 float32，SI单位，按固定长度拼接，载荷中的FE/0D可正常传输。
当前协议没有CRC。拆帧保留，非法完整帧搜索下一候选头。

视觉到电控40字节，以下为从0开始的偏移。

| 偏移 | 字段 |
| --- | --- |
| 0 / 1 | FE / fire_advice |
| 2 / 6 / 10 | yaw / pitch / distance |
| 14 / 15 / 19 | id / target_v_yaw / target_state |
| 20～21 | 保留 |
| 22 / 26 | yaw / pitch规划速度 |
| 30 / 34 | yaw / pitch规划加速度 |
| 38 / 39 | 保留校验 / 0D |

八个浮点字段均须有限，id范围0～9，两个标志须为0或1。
target_state为1且distance>0才发布有效参考。无效参考发布撤销状态、清参考和建议，距离为−1。
Pitch角、速度和加速度在接收边界反号为应用的抬头正方向。

电控到视觉32字节。

| 偏移 | 字段 |
| --- | --- |
| 0 / 1 | FE / mode（0～5） |
| 2 / 6 / 10 / 14 | roll / pitch / yaw / bullet_speed |
| 18 | uint32源快照毫秒时间 |
| 22 / 26 | yaw / pitch实际姿态角速度 |
| 30 / 31 | 年龄 / 0D |

反馈每10ms发送，角度来自同份Gimbal_INS_State_Topic快照，欧拉角速度由相邻采样差分，
Yaw用跨±π最短角差。源时间为uint32(timestamp_us/1000)，重复发送保持原时间。
年龄为0x80加0～126ms，姿态无效或超限时为FF。首次快照速度为0。
Pitch角和速度在编码时反号。USB忙时跳过本次，BSP复制并持有在途数据。
Remote独立云台入口默认mode=0、弹速16m/s，沿用原参数默认值，实际投放参数需按设备标定。
正式入口沿用裁判阵营映射和GimbalInput中的反馈周期、弹速配置。

## 控制接管

当前GimbalBoard的Remote独立入口保留原遥控使能及必须观察开关关闭的互锁。
进入绝对角模式后，只有新到达且有效、接收年龄不超过1000ms的USB参考接管两轴绝对角。
CH8请求打开后立即屏蔽两轴遥控速度，remote_rate_active清除。
等待新目标、无目标或参考超过1000ms时进入LOCK，捕获当前实测姿态并保持。
有效目标到达后切换IMU绝对角跟随；丢目标再次进入LOCK时重新捕获姿态。
LOCK与IMU接管均结束本次使能的启动回中阶段。关闭CH8恢复手动，CH9关闭或遥控失联仍失能。
反馈不改变接收时刻，读取不续期。

正式入口由GimbalInput读取USB快照并交给原SourceArbitration，使用CH9总使能与CH8视觉请求和现有键鼠许可。
规划速度、加速度及fire_advice保留在设备快照中，本次使用绝对角跟随，未接入运动前馈或自动投放。

板型和应用开关沿用当前CMake缓存。当前Remote配置也已接入本接口。

## Linux固定设备路径

云台USB产品名为`RescueGimbal-CDC`，VID/PID为`0483:5740`，序列号沿用MCU唯一ID。
小电脑通过[99-gimbal-vision.rules](99-gimbal-vision.rules)创建固定别名`/dev/ttyUSB0`。
规则按产品名和VID/PID匹配，适用于连接一台该固件云台的场景。
Linux原始CDC节点为`/dev/ttyACM*`，按协议要求额外创建`/dev/ttyUSB0`别名。
该名称须没有被其他USB串口设备占用，避免与内核分配的同名节点冲突。
视觉端将设备路径配置为`/dev/ttyUSB0`，协议仍选`infantry`、921600、8N1、无流控。

在小电脑上，切换到包含本规则的目录后执行以下命令。

```sh
sudo install -m 0644 99-gimbal-vision.rules /etc/udev/rules.d/99-gimbal-vision.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
ls -l /dev/ttyUSB0
```

新固件烧录后重新连接USB以更新产品描述符。视觉程序用户须具有`dialout`组的串口访问权限。
同时连接多台相同固件时，应在规则中增加该板的`ATTRS{serial}`匹配，为每台板分配不同别名。
