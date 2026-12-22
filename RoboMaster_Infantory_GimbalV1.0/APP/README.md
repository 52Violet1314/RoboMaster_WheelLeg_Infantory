# GimbalV1.0 Application / Task / BSP Architecture

The gimbal firmware now follows the V2.1.4 chassis-board architecture:

```text
APP/
├─ APP_Task/
│  ├─ inc/app_Data_Task.hpp, app_Task.hpp, app_INSTask.hpp,
│  │     app_Remote_Task.hpp, ControlTask.hpp, app_DebugTask.hpp
│  └─ src/app_Task.cpp, app_INSTask.cpp, app_Remote_Task.cpp,
│        ControlTask.cpp, app_DebugTask.cpp
├─ Referee_2027/
│  ├─ inc/src/Referee_Regular.c/h   # 常规裁判系统链路 (115200)
│  └─ inc/src/Referee_VTM.c/h       # 图传链路 (VTM 键鼠/自定义数据)
├─ inc/app_gimbal.hpp, app_gimbal_config.hpp, app_input.hpp,
│     app_shoot.hpp, app_transport.hpp, app_debug.hpp, ...
└─ src/app_main.cpp, app_gimbal.cpp, app_input.cpp, app_shoot.cpp,
      app_transport.cpp, app_debug.cpp
BSP/
├─ bsp_UART.c/h        # USART10 referee system DMA receive
├─ bsp_Interrupt.c/h   # UART5 SBUS / UART7 HI14 / USART10 / FDCAN callbacks
├─ bsp_fdcan.c/h       # FDCAN1 filter setup
├─ Log.cpp/h, Log_Weak.c
HardWare/
├─ Hipnuc_hi14.c, Hipnuv_hi14.h  # HI14 gyro on UART7 (921600)
├─ Can_Motor.c/h                 # DM motors on FDCAN1, IDs unchanged
└─ Remote.c/h                    # SBUS UART5 receiver
```

## Startup flow

`Core/Src/main.c` calls `app_main()` (same entry shape as V2.1.4):

1. `Log_Init()` + `DebugLogger` init
2. `Referee_Regular_Init()`, `Referee_VTM_Init()`, `Remote_Init()`
3. `Bsp_UART10_Init()` — USART10 referee/VTM receive
4. `Task_Init()` — native FreeRTOS queues/tasks (no CMSIS-OS2)
5. `vTaskStartScheduler()`

Tasks created in `APP/APP_Task/src/app_Task.cpp`:

| Task | Period | Responsibility |
| --- | --- | --- |
| `INS` | event (HI14 DMA) | HI14 decode → `INS_ControlSnapshot_t` → `IMU_ControlQueueHandle` |
| `Remote` | 1 ms | SBUS / USART10 referee VTM parse via `GInputService.Update()` |
| `Can` | 1 ms | `Can_Motor_Process()` feedback/timeout/recovery |
| `Control` | 1 ms | `GimbalInput → RobotCmd → GimbalController → Shoot → Transport`, debug snapshot |
| `Debug` | 10 ms | `DebugLogger` output |

## Hardware mapping

- Pitch: FDCAN1, DM id `0x03` / feedback `0x13` (kept from GimbalV1.0)
- Friction wheels: FDCAN1, DM id `0x01` / `0x02`
- IMU: HI14 on **UART7** (921600, DMA receive-to-idle, `Hipnuc_hi14.c`)
- Referee system: **USART10** (115200); `APP/Referee_2027` splits into 常规链路 `Referee_Regular` and 图传链路 `Referee_VTM`, both fed from the USART10 callback
- Remote: SBUS on UART5
- Log: USART1, DMA double buffer in `.RAM_D2`
- Yaw motor: none on this board; `yaw.control_enabled = false`, `0x82` falls back to IMU yaw + gyro Z

## Control logic

The gimbal control logic from the previous port is preserved unchanged:
`GimbalController` LQR, `GimbalInput`/`SourceArbiter`/`RobotCmd` arbitration,
`ShootController` friction logic, `GimbalTransport` `0x80/0x81/0x82/0x83`
protocol, and `DebugLogger` diagnostics. Only task/hardware wiring changed.

## Naming

New APP/BSP identifiers use UpperCamelCase (first letter uppercase).
Legacy C driver external fields and the 2027 protocol C file keep their
original names for compatibility.

## Math

APP uses `app_math.hpp` (CMSIS-DSP `arm_math.h`) instead of `<cmath>`;
HI14/INS helper code uses CMSIS-DSP math where applicable.

## Debug

Default mode `Health` every 100 ms, switchable at runtime through SWD symbol
`GDebugModeRequest` (0 Off, 1 Health, 2 Imu, 3 Input, 4 Motor, 5 Gimbal,
6 Shoot, 7 Transport, 8 FireWater). `GPitchTrace` is the C-compatible pitch
live-watch trace.
