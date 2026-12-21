from pathlib import Path
import ast
import subprocess

root = Path(__file__).resolve().parents[2]
build = root / 'build/shoot-tests'
stubs = build / 'stubs'
stubs.mkdir(parents=True, exist_ok=True)
syntax = ast.parse((root / 'Tests/run_gimbal_link.py').read_text(encoding='utf8'))
headers = next(ast.literal_eval(node.value) for node in syntax.body
               if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'headers' for t in node.targets))
for name in ['stm32h7xx.h', 'usart.h', 'fdcan.h', 'sys_timestamp.h', 'dji_motor.h']:
    (stubs / name).write_text(headers[name], encoding='utf8')
(stubs / 'dmmotor.h').write_text(r'''
#pragma once
#include "fdcan.h"
enum class Enum_DMMotor_Mode { MIT=1, POSITION_SPEED=2, SPEED=3, FORCE_POSITION=4 };
struct Struct_DMMotor_Snapshot {
    struct { float position=0, total_position=0, velocity=0; } feedback;
    bool online=true, ready=false, fault=false;
};
extern Struct_DMMotor_Snapshot dm_snapshot;
extern bool dm_enabled, dm_confirmed;
extern float dm_speed, dm_torque, dm_position;
extern unsigned dm_mode_requests;
class Class_DMMotor { public:
    bool Init(FDCAN_HandleTypeDef*, uint8_t, uint16_t, Enum_DMMotor_Mode, bool, float, float, float) { return true; }
    bool IsModeConfirmed(Enum_DMMotor_Mode) const { return dm_confirmed; }
    bool SetMode(Enum_DMMotor_Mode) { ++dm_mode_requests; return true; }
    bool RequestEnabled(bool value) { dm_enabled=value; if(!value) dm_speed=dm_torque=0; return true; }
    Struct_DMMotor_Snapshot GetFeedbackSnapshot() const {
        auto result=dm_snapshot;
        result.ready=result.ready && result.online && !result.fault && dm_enabled && dm_confirmed;
        return result;
    }
    bool SetSpeed(float value) { dm_speed=value; return true; }
    bool SetTorque(float value) { dm_torque=value; return true; }
    bool SetPositionSpeed(float value, float) { dm_position=value; return true; }
};
''', encoding='utf8')
(stubs / 'bsp_can.h').write_text('#pragma once\n#include "fdcan.h"\nuint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef*);\n', encoding='utf8')
for mode, kd in [('SPEED', 0), ('MIT', 0), ('MIT', .5), ('POSITION_SPEED', 0), ('FORCE_POSITION', 0), ('SPEED', -.5), ('DJI', 0)]:
    variant = build / f'{mode}-{kd}'
    variant.mkdir(exist_ok=True)
    source = (root / 'User_File/Application/Shoot/Shoot.cpp').read_text(encoding='utf8')
    config = (root / 'User_File/Application/Shoot/Shoot_Config.h').read_text(encoding='utf8')
    config = config.replace('dm_loader_mode = Enum_DMMotor_Mode::SPEED;', f'dm_loader_mode = Enum_DMMotor_Mode::{"SPEED" if mode == "DJI" else mode};')
    config = config.replace('dm_loader_mit_kd = 0.0f;', f'dm_loader_mit_kd = {kd}f;' if kd else 'dm_loader_mit_kd = 0.0f;')
    (variant / 'Shoot.cpp').write_text(source, encoding='utf8')
    (variant / 'Shoot_Config.h').write_text(config, encoding='utf8')
    (build / 'physical_units.h').write_text((root / 'User_File/Application/physical_units.h').read_text(encoding='utf8'), encoding='utf8')
    binary = variant / 'test.exe'
    include_dirs = [stubs, variant, root / 'User_Config/Board', root / 'User_File/System/MessageCenter', root / 'User_File/Application/Shoot']
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', *[f'-I{p}' for p in include_dirs], *(['-DTEST_DJI=1'] if mode == 'DJI' else []),
                    str(variant / 'Shoot.cpp'), str(root / 'User_File/System/MessageCenter/message_center.cpp'),
                    str(root / 'Tests/Shoot/test.cpp'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
