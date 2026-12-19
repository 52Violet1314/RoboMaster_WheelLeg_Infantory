# C 版 WheelLeg 仿真

`wheelleg_c_sim` 是不依赖 Python 运行时的 MuJoCo C 控制循环。它读取原来的
`wheelbipe_lqr.xml`，并直接调用仓库已有的 `embedded_mpc/explicit_mpc.c`。

当前已迁入 C 的运行路径：状态测量与坐标变换、10 维状态组装、腿长 PID、VMC
支持力、轮反力前馈、双腿防劈腿 PID、位置积分、输入限幅和显式 MPC。

从仓库根目录构建：

```powershell
cmake -S MuJoCo_WheeledLeg/c_sim -B MuJoCo_WheeledLeg/c_sim/build -G "MinGW Makefiles"
cmake --build MuJoCo_WheeledLeg/c_sim/build --parallel
```

在 `MuJoCo_WheeledLeg` 目录运行：

```powershell
./c_sim/build/wheelleg_c_sim.exe ./wheelbipe_lqr.xml 5.0 0.1339 0.0
```

五个可选位置参数依次为：模型 XML、时长（s）、目标腿长（m）、目标速度（m/s）、
离地测试开关（`0/1`）。最后一项为 `1` 时，程序在 1 秒处给车身一个向上的测试脉冲：

```powershell
./c_sim/build/wheelleg_c_sim.exe ./wheelbipe_lqr.xml 4.0 0.1339 0.0 1
```

程序打印的 `TwL/TwR/TbL/TbR` 是每个 1 ms 控制周期中 C 显式 MPC 的虚拟输入；
控制并不调用 Python。

启动原生 C GUI：

```powershell
./c_sim/build/wheelleg_c_sim.exe --gui ./wheelbipe_lqr.xml 0.1339 0.0
```

GUI 的左侧是 MuJoCo 三维视图；右侧从上到下分别画 `x` 的车身状态、双腿状态、
显式 MPC 输出 `u=[TwL,TwR,TbL,TbR]` 和支持力。支持力图同时显示从 STM32
离地算法移植来的 `Fn est L/R`、MuJoCo 轮地接触真值 `Fn contact L/R`，以及
15 N 离地、22.5 N 接地阈值。曲线独立按 100 Hz 采样，保留最近 5 秒，
控制和物理步进仍为 1 kHz。

实时 GUI 和命令行末参数 2 使用 25 kg 模型（配重加在机身），每腿一根恒力 450 N 气弹簧。空格模式蹬地时每腿两关节输出 −40 / +40 N·m，Tp 为零，不设 Fn 目标。模型使用滑动关节，仅按虚功换算轴向执行器输入。实时模型在内存中将每腿滑动关节被动阻尼设为 5 N·s/m（待实测），腾空时取消静态车重前馈，收至 140 mm，腾空 260 ms 后将目标恢复至 270 mm 准备落地。先到 325 mm 的腿触发双侧撤力，给惯性伸长留出余量。以 MuJoCo 接触力记录腾空高度，滤波离地判定独立显示。仿真保留 XML 关节行程，140–340 mm 是控制目标范围。命令行末参数 2 在 1 秒时发起一次主动跳跃。

普通无窗口运行和末参数 1 的冲量测试使用固件 `app_leg_force_compensation.cpp` 的连续气弹簧模型
（四连杆几何 + 理想气体律，`F0 = -J(L0)*K/(s(L0)-s0)`）：
被动弹簧正向推力与电机负向补偿分别施加，离地观测器再按固件做法将两者还原
为轮端净 `F0`。因此支持力对比也覆盖气弹簧补偿项，不只是无弹簧的简化公式。

| 操作 | 功能 |
| --- | --- |
| 按住 `8/5` 或 `W/S` | 直接请求 ±2 m/s，使用 9 m/s² 的目标速度变化率限制；松开后速度目标归零 |
| 按住 `4/6` 或 `A/D` | 左/右转向 3 rad/s；松开后停止转向 |
| `1/2/3` | 腿长目标 140 / 270 / 340 mm，跳跃期间选择的档位在落地缓冲后生效 |
| 按住 `0` 或小键盘 `0` | 髋部力矩限幅降至 ±2 N·m；松开恢复 ±10 N·m |
| `F` | 开关相机跟随车体 |
| `T` | 行进跳跃（命令行末参数 3）。按键时记录车身前向速度，下蹲和蹬地保持该速度参考，触地恢复驾驶输入；静止时竖跳。蹬地时保留显式 MPC 的 Tp，限幅 ±4 N·m，剩余关节力矩伸腿。空中先收至 140 mm，260 ms 后伸至 320 mm 准备缓冲。控制台位移取蹬地开始至首次触地的质心水平净位移，不含落地后滑行。 |
| `7` | 正常行驶时重置到 120° 倒地测试姿态。自起过程中按下则中止，保持当前姿态自由落地，气弹簧仍然受力 |
| `9` | 从当前姿态启动自起，倒地测试的前 1 秒内按下会等待落稳。支持主键盘和小键盘 |
| `Space` | 主动跳跃，自动下蹲、蹬地、腾空收腿、落地缓冲并恢复所选档位 |
| `J` | 给车身向上测试脉冲，观察离地—落地判定 |
| `M` | 显示或隐藏左右电机输出表。Wheel 为轮电机指令，Joint 1/2 为限幅后按 VMC 映射的关节力矩（N·m），Leg force 为轴向电机力（N）。橙色表示到达力矩上限。 |
| `I` | 显示或隐藏左下角详细调试信息，默认隐藏 |
| `G` | 显示或隐藏右侧曲线 |
| `B` | 显示或隐藏程序独占的控制台，不改变共享终端 |
| `V` | 开关 MuJoCo 接触力箭头 |
| 鼠标左键拖动 | 自由旋转视角 |
| 鼠标右键拖动或滚轮 | 缩放 |
| `C` | 恢复默认相机角度 |
| `K`、`R`、`Esc` | 暂停/继续、复位、退出 |

## HPM6750 串口同步仿真

从仓库根目录用 PowerShell 执行。第一行需要 Visual Studio C++ Build Tools，
可追加 `-MujocoRoot "含 include 和 mujoco.dll 的目录"`。默认搜索 Windows Store Python 的安装包。

```powershell
./MuJoCo_WheeledLeg/c_sim/build_msvc.ps1
./MuJoCo_WheeledLeg/c_sim/build_msvc/wheelleg_c_sim.exe --hil loop ./MuJoCo_WheeledLeg/wheelbipe_lqr.xml 1.2 0.1339 0.15 1
```

loop 每步对比本地 MPC 与帧处理函数的四个输出和区域号，不经过 USB。
以下步骤会暂停当前核心并加载独立 RAM 固件，断电或复位后需要重新加载。
确认调试器能识别核心，关闭占用串口的软件。仅在看到 HIL_STARTED 后运行最后一行。
COM33 按实际 UART0 虚拟串口替换，DAP 的 JTAG 连接与 UART 转接需要分别确认。

```powershell
./HPM6750/run_hil_ram.ps1
./MuJoCo_WheeledLeg/c_sim/build_msvc/wheelleg_c_sim.exe --hil COM33 --gui ./MuJoCo_WheeledLeg/wheelbipe_lqr.xml
```

板端仅运行 UART0 和显式 MPC，使用 rv32imafc、ilp32f 和 enable_fpu()，
不启动电机、CAN 或 RTOS。PC 保留状态估计、PID、VMC 和物理引擎。
UART0 为 PY06 TX、PY07 RX，921600 8N1。每步请求 88 字节，含目标腿长、
10 维状态、4 个限幅和 4 个偏置。回复 64 字节，含 4 路输出、模型及区域信息、
求解状态、板端计时 tick 和计时器频率。两帧均使用小端序、序号和 CRC-32，布局见 ../embedded_mpc/mpc_hil.h。
接收超时 250 ms 或回复无效时退出。每步线路时间至少 1.65 ms，
模型时间推进 1 ms，GUI 每帧可执行多次同步步进，约 12 ms 后让出时间绘制。省略 --hil 沿用原本的本机模式。

协议 v3 需要同时更新 PC 和板端。GUI 左上角的 HPM6750 MPC 包含模型选择和显式 MPC
求值，使用板端 MCHTMR 计数。CPU 用 mcycle 和 CPU 时钟交叉核对，RTT 从 PC 写串口前计到读完回复，包含板端计算、
帧处理和 USB 串口传输，不包含 MuJoCo 物理仿真与绘制。命令行结束时打印平均值和 MPC 峰值。

按住 Shift 将速度和转向指令减至 35%。串口 GUI 默认使用 HPM6750 HIL，按 P 临时切换到
PC PREVIEW，用本机显式 MPC 预览动作，不发送串口请求。再按 P 从当前姿态恢复板端计算。
Sim 显示仿真时间与实际时间之比。切换不会改变物理步长或控制器参数。

### 混合模式与倍率对照

从仓库根目录启动（板端仍使用相同的 v3 RAM 固件）。

```powershell
./MuJoCo_WheeledLeg/c_sim/build_msvc/wheelleg_c_sim.exe --hybrid COM33 --gui ./MuJoCo_WheeledLeg/wheelbipe_lqr.xml
```

- Hybrid 每 40 步的第一步等待板端 MPC，后 39 步由 PC 对最新状态求值，每步都是 1 ms。
- H 在混合模式和逐步板端 HIL 间切换。P 切换到 PC 预览，再按 P 返回先前模式。
- 标题栏每约 0.5 秒更新 Sim 倍率、规划后的目标速度和累计板端采样数。目标速度不代表实测车速。
- 混合模式用于实时交互。验证板端每步输出、耗时和通信稳定性时使用 --hil。

### 倒地自起回归

自起使用 self_right.h。仅测试键 7 设置倒地初态，9 不改写基座姿态。自起期间关闭移动、跳跃和调腿命令，临时将 MuJoCo 滑动关节软限位换算到 140–340 mm 腿长范围。髋关节执行器上限 20 N·m，保留气弹簧补偿及单关节 40 N·m 限幅。完成翻身、抬腿、摆腿、站立后，MPC 在 150 mm 接管。超过 45 秒仍未成功则关闭电机指令并显示 FAULT，按 9 重试或 R 复位。

在 c_sim 目录执行以下 C 版测试。模式 4 后依次为倒地角度和左右腿是否不对称。最后检查俯仰、横滚、腿角、腿长和控制状态，失败时返回 2。

```powershell
./build_msvc/wheelleg_c_sim.exe ../wheelbipe_lqr.xml 18 0.15 0 4 120 0
./build_msvc/wheelleg_c_sim.exe ../wheelbipe_lqr.xml 18 0.15 0 4 120 1
```
