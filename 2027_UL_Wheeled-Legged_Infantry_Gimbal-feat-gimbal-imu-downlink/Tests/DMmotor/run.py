"""Compile the real DM codec against deterministic host bus/daemon stubs."""
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
build = root / "build/dm-protocol-tests"
stubs = build / "stubs"
stubs.mkdir(parents=True, exist_ok=True)
headers = {
    "fdcan.h": """
#pragma once
#include <cstdint>
struct FDCAN_HandleTypeDef { int id; };
extern uint32_t mask;
inline uint32_t __get_PRIMASK() { return mask; }
inline void __disable_irq() { mask=1; }
inline void __enable_irq() { mask=0; }
inline void __set_PRIMASK(uint32_t value) { mask=value; }
inline void __DMB() {}
uint32_t HAL_GetTick();
""",
    "sys_timestamp.h": """
#pragma once
#include <cstdint>
extern uint64_t now_us;
struct Clock { uint64_t Get_Now_Microsecond() const { return now_us; } };
extern Clock SYS_Timestamp;
""",
    "daemon.h": """
#pragma once
#include "sys_timestamp.h"
class Daemon {
uint64_t last=0;
public:
Daemon(uint32_t, void (*)(void*), void*) {}
void Feed() { last=now_us; }
bool IsOnline() const { return last && now_us-last<=100000; }
};
struct DaemonManager { static bool Register(Daemon&) { return true; } };
""",
    "alg_basic.h": """
#pragma once
#include <cmath>
inline bool Basic_Math_Is_Invalid_Float(float x) { return !std::isfinite(x); }
inline float Basic_Math_Constrain(float x,float low,float high) { return x<low?low:x>high?high:x; }
inline float Basic_Math_Int_To_Float(int x,int low,int high,float out_low,float out_high)
{ return (x-low)*(out_high-out_low)/(high-low)+out_low; }
inline int Basic_Math_Float_To_Int(float x,float low,float high,int out_low,int out_high)
{ return static_cast<int>((x-low)*(out_high-out_low)/(high-low)+out_low); }
""",
}
for name, text in headers.items():
    (stubs / name).write_text(text, encoding="utf8")
binary = build / "dm-protocol-test.exe"
subprocess.run([
    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
    f"-I{stubs}", f"-I{root / 'User_File/Middleware/BSP/CAN'}",
    f"-I{root / 'User_File/Device/Peripheral/Motor/DMmotor'}",
    str(root / "User_File/Device/Peripheral/Motor/DMmotor/dmmotor.cpp"),
    str(Path(__file__).with_name("test.cpp")), "-o", str(binary),
], check=True)
subprocess.run([str(binary)], check=True)
