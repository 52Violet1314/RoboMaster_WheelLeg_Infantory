from pathlib import Path
import subprocess
import ast
root=Path(__file__).resolve().parents[2]
build=root/'build/dji-timeout-tests'
stubs=build/'stubs'
stubs.mkdir(parents=True,exist_ok=True)
syntax=ast.parse((root/'Tests/DMmotor/run.py').read_text(encoding='utf8'))
headers=next(ast.literal_eval(n.value) for n in syntax.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='headers' for t in n.targets))
for name in ['fdcan.h','sys_timestamp.h']:
    (stubs/name).write_text(headers[name],encoding='utf8')
(stubs/'alg_basic.h').write_text('''#pragma once
#include <cmath>
#include <cstdint>
constexpr float PI=3.14159265358979323846f;
inline bool Basic_Math_Is_Invalid_Float(float x) { return !std::isfinite(x); }
inline float Basic_Math_Abs(float x) { return std::fabs(x); }
inline float Basic_Math_Constrain(float x,float low,float high) { return x<low?low:x>high?high:x; }
inline void Basic_Math_Constrain(float *x,float low,float high) { *x=Basic_Math_Constrain(*x,low,high); }
''',encoding='utf8')
(stubs/'daemon.h').write_text('''#pragma once
#include "fdcan.h"
class Daemon { uint32_t timeout,last=0; bool seen=false; public:
explicit Daemon(uint32_t t) : timeout(t) {}
bool SetTimeoutMs(uint32_t t) { timeout=t; return true; }
void Feed() { last=HAL_GetTick(); seen=true; }
bool IsOnline() const { return seen && HAL_GetTick()-last<timeout; }
};
struct DaemonManager { static bool Register(Daemon&) { return true; } };
''',encoding='utf8')
paths=[stubs,root/'User_File/Middleware/BSP/CAN',root/'User_File/Device/Peripheral/Motor/DJImotor',root/'User_File/Middleware/Algorithm/PID',root/'User_File/Middleware/Algorithm/Filter/IIR']
binary=build/'test.exe'
subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',*[f'-I{p}' for p in paths],str(root/'User_File/Device/Peripheral/Motor/DJImotor/dji_motor.cpp'),str(root/'User_File/Middleware/Algorithm/PID/alg_pid.cpp'),str(root/'User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.cpp'),str(Path(__file__).with_name('test.cpp')),'-o',str(binary)],check=True)
subprocess.run([str(binary)],check=True)
