# HPM6750 主控固件（轮腿步兵 · 新主控）

RoboMaster 轮腿步兵的新一代底盘主控固件。主控从 **STM32H723VGT6** 换成
**先楫 HPM6750（双 RISC-V，816 MHz）**，运行平台是**野火 HPM6750 开发板
（BTB 核心板 + 底板）**，RTOS 用 FreeRTOS，工具链、SDK、烧录配置**全部本地化**
在本目录内，CMake **全部相对路径**，整个 `HPM6750/` 目录可以整体拷走再编译。

> 本工程是**新主控开发的起点**：板级 + RTOS + 电机/通信链路已经打通并编译通过，
> 控制律部分（LQR 等）按 `docs/01_STM32到HPM6750移植对照.md` 的分阶段计划继续移植。
> 具体进度见 `docs/03_开发状态与路线.md`。

---

## 1. 30 秒上手

```powershell
cd HPM6750

.\build.cmd            # 编译（不需要装任何环境变量，工具链在 tools/ 里）
.\build.cmd -Fpu       # 硬件浮点构建（rv32imafc/ilp32f，MPC 快一个数量级）
.\tools\flash.ps1      # 编译 + OpenOCD 烧写（板载 DAP）
```

串口：核心板 USB2UART0 → **115200 8N1**，上电应看到

```
============================================================
 RoboMaster 轮腿步兵 · HPM6750 主控固件 (core0 / FreeRTOS)
 Board : 野火 HPM6750 (BTB 核心板 + 底板)
 CPU   : 816 MHz    SDK: HPM SDK 1.12.1 (localized)
 输入 help 查看调试命令
============================================================
hpm6750>
```

详细参数见 `docs/02_编译烧录调试.md`。

---

## 2. 自包含设计（本次“本地化”做了什么）

| 项 | 之前（参考工程） | 现在（本工程） |
| --- | --- | --- |
| SDK | 环境变量 `HPM_SDK_BASE` 指向外部安装目录 | `./hpm_sdk_localized_for_hpm6750`（12 MB，只保留用到的模块） |
| 工具链 | `D:\sdk_env\toolchains\...` 绝对路径 | `./tools/toolchain/...`，由 `CMakeLists.txt` 设成 `ENV{GNURISCV_TOOLCHAIN_PATH}` |
| CMake / Ninja / Python | `D:\sdk_env\tools\...` | `./tools/{cmake,ninja,python3}`，`build.ps1` 与 `CMakePresets.json` 都指向工程内副本 |
| 烧录 | README 里的绝对路径命令 | `./tools/openocd/wildfire_hpm6750.cfg` + `tools/flash.ps1`（探针、flash 参数、复位事件全部写死在工程里） |
| CMake 路径 | 混用绝对路径 | 全部 `${CMAKE_CURRENT_SOURCE_DIR}` / `${HPM_PROJECT_ROOT}` 推导 |

验证方式：`.\build.ps1 -Rebuild` 在**没有任何 HPM 环境变量**的干净终端里能直接
配置 + 编译 + 链接通过（构建日志见 `build/rebuild.log`）。

> 二进制工具链（543 MB）不入 Git，新机器上用 `tools/fetch-tools.ps1` 从本机
> HPM SDK 安装目录还原，见 `tools/README.md`。

---

## 3. 目录结构

```
HPM6750/
├── CMakeLists.txt                     # 全部相对路径；工具链/SDK/板级都在这里绑定
├── CMakePresets.json                  # cmake --preset Debug 也能直接用（自带环境变量）
├── build.ps1                          # 一键编译（设置 TEMP 到 build/tmp，避免系统临时目录权限问题）
├── hpm_sdk_localized_for_hpm6750/     # 本地化 SDK（HPM SDK 1.12.1，12 MB）
├── boards/wildfire_hpm6750/           # 板级端口：时钟树 / 引脚复用 / 板级描述（BOARD_SEARCH_PATH 注入，不改 SDK）
├── bsp/                               # 面向对象驱动：CAN FD / UART(RS485+DMA) / DMA / SPI / I2C
├── app/
│   ├── app_main.c                     # 上电初始化顺序
│   ├── app_rtos.c                     # FreeRTOS 6 个任务 + 钩子
│   ├── app_state.[Ch]                 # 全车共享状态（g_App）
│   ├── app_config.h                   # **所有可调参数集中在这里**
│   ├── FreeRTOSConfig.h               # core0 RTOS 配置（heap 64 KB，1 kHz Tick）
│   ├── motor/dm_motor.[Ch]            # 达妙电机协议（MIT/速度/位置速度、反馈解码）
│   ├── motor/motor_bus.[Ch]           # CAN2 总线 + 6 台电机对象表 + 在线/掉线统计
│   ├── comm/app_boardlink.[Ch]        # 云台板 RS485（共用 ../Common/board_link_protocol.h）
│   ├── comm/app_remote.[Ch]           # SBUS 遥控（16 通道、中位标定、超时保护）
│   ├── ins/hi14.[Ch] + app_ins.[Ch]   # HiPNUC HI14 惯导（0x5A 0xA5 帧 + CRC16-CCITT）
│   ├── ctrl/Pid.[Ch]                  # 浮点 PID（与 STM32 版本逐行等价）
│   ├── ctrl/vmc.[Ch]                  # 四连杆正运动学 + 雅可比（虚拟力控制）
│   ├── ctrl/leg_ctrl.[Ch]             # 腿长闭环（PID + 起身偏置 + 旋钮标尺）
│   ├── ctrl/balance.[Ch]              # 轮端平衡环（PD 骨架，LQR 待移植）
│   ├── ctrl/Control.[Ch]              # 1 ms 主流水线 + 安全状态机
│   └── shell/app_shell.[Ch]           # 命令行调试（USB 控制台）
├── tools/                             # 本地化工具链 + 烧录/调试脚本（见 tools/README.md）
└── docs/                              # 移植对照 / 编译烧录 / 开发状态
```

---

## 4. 硬件连接（野火 HPM6750 底板）

| 功能 | 外设 | 引脚 / 接口 | 参数 | 说明 |
| --- | --- | --- | --- | --- |
| 调试控制台 | UART0 | PY06/PY07，板载 USB2UART0 | 115200 8N1 | `printf` 与命令行共用 |
| 板间通信（云台） | UART1 + MAX3485 | PB27 TXD / PB26 RXD / **PB20 = DE** | 2 Mbps 8N1 | 与 `Common/board_link_protocol.h` 配套 |
| 惯导 HiPNUC HI14 | UART10 (RS232-A) | PD24 TXD / PD23 RXD，J13 | 921600 8N1 | 与 STM32 侧传感器配置一致 |
| 遥控 SBUS | UART7 (RS232-B) | PC03 TXD / PC02 RXD，J13 | 100000 8E2 | **需外接一级反相**，详见 `docs/02` |
| 达妙电机总线 | CAN2 + TJA1042T | PD20 TXD / PD25 RXD，J14 | 1 Mbps 仲裁 / 5 Mbps 数据，FD+BRS | 6 台电机共用一条总线 |
| 电机 | DM8009 ×4 + DM3519 ×2 | CAN ID 0x091–0x096 | — | ID 沿用已烧进电机里的值 |

> 电机 <-> 腿 的映射是有符号的，代码注释与 `docs/01` 里有完整对照：
> 左腿 = P1(0x091)/P2(0x092)，右腿大腿 = **P4(0x094)**、右腿髋臂 = **P3(0x093)**。
> 这是实车镜像安装造成的，改线时必须同步改 `app/ctrl/Control.c`。

---

## 5. 任务与实时性

| 任务 | 周期 | 优先级 | 职责 |
| --- | --- | --- | --- |
| CTRL | 1 ms | 9 | 收电机反馈 → 四连杆解算 → 安全判定 → 腿长闭环 → 平衡环 → VMC → 下发 |
| REMOTE | 1 ms | 8 | SBUS 解析、目标速度/腿长 |
| INS | 1 ms | 7 | HI14 解析、姿态与角速度 |
| LINK | 10 ms | 4 | 板间 RS485 收发 |
| SHELL | 5 ms | 3 | 命令行 |
| DEFAULT | 500 ms | 2 | 心跳日志、栈水位 |

控制周期的实测耗时与抖动在 `g_App.Ctrl_Max_Us` / shell `status` 里可见；
超 1 ms 会计入 `Ctrl_Overrun`。

---

## 6. 命令行

```
help                     命令列表
status                   模式 / 故障 / 姿态 / 遥控 / 电机在线 / 控制耗时
motor                    6 台电机反馈一览
motor on|off|zero        使能 / 失能 / 零力矩
motor test <0-5> <Nm>    单台电机力矩测试（3 秒自动归零，仅台架）
can                      总线统计与当前波特率
can speed <Arb> <Data>   运行时改波特率
can send <Id> <hex...>   发原始帧，如 can send 91 FF FF FF FF FF FF FF FC
Leg                      腿长 / 腿角 / VMC 输出
Imu / Imu zero           姿态；记录零点
Remote / Remote cal      遥控通道；摇杆中位标定
Link                     板间通信与云台状态
ctrl / ctrl reset        控制状态；清故障锁存
tasks                    任务栈水位
```

---

## 7. 当前状态（诚实版）

已完成并编译通过：

- [X] 自包含构建（SDK/工具链/cmake/ninja/python/openocd 本地化 + 全相对路径）
- [X] 野火 HPM6750 板级端口（时钟树 816 MHz、PMP、引脚复用）
- [X] FreeRTOS 6 任务调度 + 栈溢出/内存失败钩子
- [X] CAN2 达妙电机链路（FD+BRS 1M/5M，MIT/速度模式、反馈解码、在线/掉线统计）
- [X] RS485 板间通信（协议与 STM32 侧共用同一头文件）
- [X] SBUS 遥控解析 + 中位标定 + 超时保护
- [X] HI14 惯导解析（CRC 校验、单位/符号对齐 STM32）
- [X] 四连杆 VMC 解算 + 腿长 PID + 安全状态机
- [X] 命令行调试 + 一键编译/烧录/调试脚本

尚未完成（下一步）：

- [ ] **LQR 移植**：`app_K_value.cpp` 的 41 组 4×10 增益 → 新工程 `lqr_gain_schedule.c`，
      见 `docs/03` 的 Phase 3
- [ ] 平衡环增益整定（当前 `BAL_*` 增益全为 0，上电轮端不出力 —— 刻意的安全默认值）
- [ ] 滚转稳定差动（`app_roll_stability.cpp`）与弹簧预载补偿（`app_leg_force_compensation.cpp`）
- [ ] BMI088 SPI 惯导 / DMIMU，与 HI14 做 EKF 融合
- [ ] 上台阶检测、离地检测、轮速卡尔曼
- [ ] core1（第二核）承担日志/MPC，参考 `docs/mpc_hpm6754/HPM6754_MPC5_方案.md`

---

## 8. 文档

| 文档 | 内容 |
| --- | --- |
| `docs/01_STM32到HPM6750移植对照.md` | 外设/任务/数据结构逐项对照、移植顺序、风险清单 |
| `docs/02_编译烧录调试.md` | 工具链版本、构建产物、OpenOCD/J-Link 烧录、GDB 调试、常见故障 |
| `docs/03_开发状态与路线.md` | 本次交付内容、未完成项、分阶段路线与验收判据 |
| `docs/04_审查修正记录.md` | 交付前静态审查修正的 7 个缺陷 + 刻意保持的 4 项 |
| `docs/05_MPC耗时与浮点选项.md` | MPC 耗时基准的测法、hpm_math 可用性结论、硬件浮点开关 |
| `tools/README.md` | 本地化工具的版本与还原方法 |
