#!/usr/bin/env python3
"""Host regression of production USB vision, input arbitration, control and board downlink."""
from pathlib import Path
import subprocess
import re

ROOT = Path(__file__).resolve().parents[1]
build = ROOT / "build/gimbal-link-tests"
stubs = build / "stubs"
stubs.mkdir(parents=True, exist_ok=True)

headers = {
    "bsp_usb.h": """
#pragma once
#include "usart.h"
#include "sys_timestamp.h"
#define USB_BUFFER_SIZE 512
enum { USBD_OK, USBD_BUSY, USBD_FAIL };
using USB_Callback = void (*)(uint8_t*, uint16_t);
void USB_Init(USB_Callback);
uint8_t USB_Transmit_Data(uint8_t*, uint16_t);
""",
    "stm32h7xx.h": """
#pragma once
#include <cstdint>
extern uint32_t test_primask;
inline uint32_t __get_PRIMASK() { return test_primask; }
inline void __disable_irq() { test_primask = 1; }
inline void __set_PRIMASK(uint32_t v) { test_primask = v; }
inline void __DMB() {}
extern "C" uint32_t HAL_GetTick();
""",
    "usart.h": """
#pragma once
#include "stm32h7xx.h"
struct UART_HandleTypeDef { struct { uint32_t BaudRate; } Init{}; };
extern UART_HandleTypeDef huart1, huart2, huart3, huart5, huart7, huart10;
enum { HAL_OK, HAL_ERROR, HAL_BUSY };
int HAL_UART_Init(UART_HandleTypeDef*);
""",
    "fdcan.h": """
#pragma once
#include "stm32h7xx.h"
struct FDCAN_HandleTypeDef { int id; };
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
""",
    "bsp_uart.h": """
#pragma once
#include "usart.h"
using UART_Callback = void (*)(uint8_t*, uint16_t);
void UART_Init(UART_HandleTypeDef*, UART_Callback);
bool UART_InitInterruptRx(UART_HandleTypeDef*, UART_Callback);
uint8_t UART_Transmit_Nonblocking(UART_HandleTypeDef*, uint8_t*, uint16_t);
""",
    "bsp_can.h": """
#pragma once
#include "fdcan.h"
struct Struct_CAN_Tx_Msg { FDCAN_HandleTypeDef* hfdcan; uint32_t id; uint8_t len; uint8_t data[8]; };
using CAN_RxCallback_t = void (*)(FDCAN_HandleTypeDef*, uint32_t, uint8_t*, uint32_t, void*);
bool BSP_CAN_RegisterCallback(uint32_t, FDCAN_HandleTypeDef*, CAN_RxCallback_t, void*);
bool CAN_Tx_Submit(Struct_CAN_Tx_Msg*);
bool CAN_Tx_Perform(Struct_CAN_Tx_Msg*);
uint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef*);
""",
    "daemon.h": """
#pragma once
#include <cstdint>
class Daemon { public: explicit Daemon(uint32_t) {} void Feed() {} bool IsOnline() const { return true; }
uint32_t OfflineDurationMs() const { return 0; } };
class DaemonManager { public: static bool Register(Daemon&) { return true; } };
""",
    "sys_timestamp.h": """
#pragma once
#include <cstdint>
extern "C" uint64_t SYS_Timestamp_Get_Microsecond();
""",
    "dji_motor.h": """
#pragma once
#include "fdcan.h"
struct PID_InitTypeDef { float K_P, K_I, K_D, I_Out_Max, Out_Max, D_T; };
enum class Enum_DJIMotor_Type { M3508 };
enum Enum_DJIMotor_Loop { DJI_MOTOR_CURRENT_LOOP=1, DJI_MOTOR_SPEED_LOOP=2, DJI_MOTOR_ANGLE_LOOP=4 };
struct Struct_DJIMotor_Init_Config {
FDCAN_HandleTypeDef* hfdcan; uint8_t can_id; Enum_DJIMotor_Type motor_type; float gear_ratio=0;
int close_loop, outer_loop; bool reverse=false; PID_InitTypeDef current_pid{}, speed_pid{}, angle_pid{};
};
struct Struct_DJIMotor_Motion_Snapshot { float output_total_angle=0, output_speed=0; uint64_t timestamp_us=0; bool ready=false, online=false; };
extern Struct_DJIMotor_Init_Config dji_config[9];
extern Struct_DJIMotor_Motion_Snapshot dji_snapshot[9];
extern bool dji_enabled[9];
extern float dji_reference[9];
class Class_DJIMotor { uint8_t id=0; public:
bool Init(const Struct_DJIMotor_Init_Config& c) { id=c.can_id; dji_config[id]=c; return true; }
bool RequestEnabled(bool e) { dji_enabled[id]=e; return true; }
Struct_DJIMotor_Motion_Snapshot GetMotionSnapshot() { auto s=dji_snapshot[id]; s.ready=s.online && dji_enabled[id]; return s; }
void Set_Outer_Loop(Enum_DJIMotor_Loop) {}
void Control(float value) { dji_reference[id]=value; }
};
class Class_DJIMotor_Group { Class_DJIMotor* a=nullptr; Class_DJIMotor* b=nullptr; public:
bool Init(Class_DJIMotor* x, Class_DJIMotor* y=nullptr) { a=x; b=y; return true; }
bool RequestEnabled(bool e) { a->RequestEnabled(e); if(b) b->RequestEnabled(e); return true; }
void Control(float x, float y=0) { a->Control(x); if(b) b->Control(y); }
};
""",
    "dmmotor.h": """
#pragma once
#include "fdcan.h"
enum class Enum_DMMotor_Mode { MIT, POSITION_SPEED, SPEED, FORCE_POSITION };
struct Struct_DMMotor_Snapshot { struct { float position = 0; float total_position = 0; float velocity = 0; float torque = 0; uint8_t state = 0; } feedback; bool ready = false;
bool online = true; bool fault = false; };
extern Struct_DMMotor_Snapshot test_motors[256];
extern float test_torque[256];
extern bool test_enabled[256];
struct MotorDiagnostics { uint32_t feedback_count=0; uint32_t feedback_gap_over_5ms_count=0; uint32_t max_feedback_gap_us=0; uint32_t last_feedback_gap_ms=0; uint32_t feedback_state_change_count=0; uint32_t offline_transition_count=0; uint32_t last_offline_transition_ms=0; uint32_t enable_request_count=0; uint32_t disable_request_count=0; uint32_t enable_submit_count=0; uint32_t disable_submit_count=0; };
class Class_DMMotor { uint8_t id = 0; public:
MotorDiagnostics GetDiagnostics() const { return {}; }
void SetFeedbackStateCodes(uint8_t, uint8_t, uint8_t = 0) {}
bool Init(FDCAN_HandleTypeDef*, uint8_t n, uint16_t, Enum_DMMotor_Mode, bool, float, float, float) { id = n; return true; }
bool RequestEnabled(bool enabled) { test_enabled[id] = enabled; return true; }
Struct_DMMotor_Snapshot GetFeedbackSnapshot() const { auto s = test_motors[id]; s.ready = s.online && test_enabled[id]; return s; }
bool SetMode(Enum_DMMotor_Mode) { return true; }
bool IsModeConfirmed(Enum_DMMotor_Mode) const { return true; }
bool SetSpeed(float speed) { test_torque[id] = speed; return true; }
bool SetPositionSpeed(float position, float) { test_torque[id] = position; return true; }
bool SetTorque(float torque) { test_torque[id] = torque; return true; }
};
""",
}
for name, source in headers.items():
    (stubs / name).write_text(source, encoding="utf8")

includes = [
    stubs,
    ROOT / "User_Config/Board",
    ROOT / "User_File/System/MessageCenter",
    ROOT / "User_File/System/Transport",
    ROOT / "User_File/Application/Input",
    ROOT / "User_File/Application/Shoot",
    ROOT / "User_File/Application/Gimbal",
    ROOT / "User_File/Application/RobotCmd",
    ROOT / "User_File/Device/Peripheral/Referee",
    ROOT / "User_File/Device/Peripheral/Remote",
    ROOT / "User_File/Device/Peripheral/Vision",
    ROOT / "User_File/Device/Peripheral/EricTool",
]
flags = ["-std=c++17", "-Wall", "-Wextra", "-Werror", "-g"]
include_flags = [f"-I{path}" for path in includes]
objects = []
for rel in [
    "User_Config/Board/gimbal_board_config.cpp",
    "User_File/System/MessageCenter/message_center.cpp",
    "User_File/System/Transport/transport_protocol.cpp",
    "User_File/System/Transport/transport_gimbal.cpp",
    "User_File/System/Transport/gimbal_link_protocol.c",
    "User_File/Application/Input/input_state.cpp",
    "User_File/Application/Input/source_arbitration.cpp",
    "User_File/Application/Input/gimbal_input.cpp",
    "User_File/Application/Input/vision_feedback.cpp",
    "User_File/Application/Shoot/Shoot.cpp",
    "User_File/Application/RobotCmd/RobotCmd.cpp",
    "User_File/Application/Gimbal/Gimbal.cpp",
    "User_File/Device/Peripheral/Vision/usb_vision.cpp",
    "Tests/gimbal_link_test.cpp",
]:
    obj = build / f"source-{len(objects)}.o"
    subprocess.run(["g++", *flags, *include_flags, "-c", str(ROOT / rel), "-o", str(obj)], check=True)
    objects.append(obj)
binary = build / "gimbal-link-test.exe"
subprocess.run(["g++", *(str(obj) for obj in objects), "-o", str(binary)], check=True)
subprocess.run([str(binary)], check=True)

# Exercise the actual lower BSP initialization function with captured HAL calls.
# Isolating this function keeps unrelated RTOS/ARM assembly out of the host test.
bsp = (ROOT / "User_File/Middleware/BSP/CAN/bsp_can.c").read_text(encoding="utf8")
function = re.search(r"static bool BSP_CAN_ConfigBus\(FDCAN_HandleTypeDef\s*\*\s*hfdcan\)\s*\{.*?\n\}", bsp, re.S)
assert function, "Cannot locate CAN initialization function"
hal = (ROOT / "Drivers/STM32H7xx_HAL_Driver/Inc/stm32h7xx_hal_fdcan.h").read_text(encoding="utf8")
constants = []
for name in ["FDCAN_STANDARD_ID", "FDCAN_FILTER_DUAL", "FDCAN_FILTER_MASK", "FDCAN_FILTER_TO_RXFIFO0",
             "FDCAN_FILTER_TO_RXFIFO1", "FDCAN_FILTER_REJECT", "FDCAN_ACCEPT_IN_RX_FIFO0", "FDCAN_REJECT", "FDCAN_REJECT_REMOTE"]:
    value = re.search(rf"#define {name}\s+\(\(uint32_t\)(0x[0-9A-Fa-f]+U)\)", hal)
    assert value, f"Cannot read HAL constant {name}"
    constants.append(f"#define {name} {value[1]}")
filter_test = build / "can-filter-test.c"
filter_test.write_text("""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define HAL_OK 0
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE (1U << 0)
#define FDCAN_IT_RX_FIFO0_FULL (1U << 1)
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST (1U << 2)
#define FDCAN_IT_RX_FIFO1_NEW_MESSAGE (1U << 3)
#define FDCAN_IT_RX_FIFO1_FULL (1U << 4)
#define FDCAN_IT_RX_FIFO1_MESSAGE_LOST (1U << 5)
#define FDCAN_IT_BUS_OFF (1U << 6)
#define FDCAN_IT_ERROR_WARNING (1U << 7)
#define FDCAN_IT_ERROR_PASSIVE (1U << 8)
#define FDCAN_IT_ARB_PROTOCOL_ERROR (1U << 9)
#define FDCAN_IT_DATA_PROTOCOL_ERROR (1U << 10)
#define FDCAN_IT_RAM_ACCESS_FAILURE (1U << 11)
#define FDCAN_IT_RAM_WATCHDOG (1U << 12)
#define FDCAN_IT_RESERVED_ADDRESS_ACCESS (1U << 13)
#define FDCAN_IT_ERROR_LOGGING_OVERFLOW (1U << 14)
#include "board_can_config.h"
typedef struct { unsigned number; } FDCAN_HandleTypeDef;
typedef struct { uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2; } FDCAN_FilterTypeDef;
FDCAN_HandleTypeDef hfdcan1 = {1}, hfdcan2 = {2}, hfdcan3 = {3};
static FDCAN_FilterTypeDef captured[2];
static uint32_t standard_action, extended_action;
static unsigned calls;
static bool extended;
static bool BSP_CAN_ExtendedEnabled(FDCAN_HandleTypeDef *bus) { (void)bus; return extended; }
static int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *bus, const FDCAN_FilterTypeDef *filter)
{ (void)bus; captured[filter->FilterIndex] = *filter; ++calls; return HAL_OK; }
""" + "\n".join(constants) + """
static int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *bus, uint32_t standard, uint32_t ext, uint32_t rs, uint32_t re)
{ (void)bus; standard_action=standard; extended_action=ext;
  assert(rs==FDCAN_REJECT_REMOTE && re==FDCAN_REJECT_REMOTE); ++calls; return HAL_OK; }
static int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *bus, uint32_t flags, uint32_t buffer)
{ const uint32_t all = (1U << 15) - 1U;
  const uint32_t fifo1 = FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL | FDCAN_IT_RX_FIFO1_MESSAGE_LOST;
  assert(flags==(bus==&hfdcan2 ? all : all & ~fifo1) && buffer==0); ++calls; return HAL_OK; }
static int HAL_FDCAN_Start(FDCAN_HandleTypeDef *bus) { (void)bus; ++calls; return HAL_OK; }
""" + function[0] + """
int main(void)
{
    FDCAN_HandleTypeDef *buses[] = {&hfdcan1, &hfdcan2, &hfdcan3};
    for (unsigned ext=0; ext<2; ++ext) for (unsigned bus=0; bus<3; ++bus)
    {
        extended=ext; calls=0;
        assert(BSP_CAN_ConfigBus(buses[bus]));
        const unsigned filter_count = bus==1 ? 2U : 1U;
        assert(calls==filter_count+3U);
        assert(extended_action==(extended ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT));
        for (unsigned id=0; id<=0x7FF; ++id)
        {
            uint32_t destination = 0;
            for (unsigned index=0; index<filter_count; ++index)
            {
                const FDCAN_FilterTypeDef *f = &captured[index];
                assert(f->IdType==FDCAN_STANDARD_ID && f->FilterIndex==index);
                const bool match=f->FilterType==FDCAN_FILTER_DUAL ?
                    (id==f->FilterID1 || id==f->FilterID2) :
                    ((id & f->FilterID2)==(f->FilterID1 & f->FilterID2));
                if (match) { destination=f->FilterConfig; break; }
            }
            const uint32_t expected = bus==1 &&
                (id==BOARD_GIMBAL_LOADER_FEEDBACK_ID || id==BOARD_GIMBAL_YAW_FEEDBACK_ID) ?
                FDCAN_FILTER_TO_RXFIFO1 : FDCAN_FILTER_TO_RXFIFO0;
            assert(destination==expected);
        }
    }
    puts("PASS actual BSP hardware filter: all 2048 standard IDs, CAN2 yaw/loader FIFO1 isolation, FIFO0 fallback, all buses and extended policy");
}
""")
binary = build / "can-filter-gimbal.exe"
subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-DH7_GIMBAL_RATE_INPUT=1", f"-I{ROOT / 'User_Config/Board'}",
                str(filter_test), "-o", str(binary)], check=True)
subprocess.run([str(binary)], check=True)
