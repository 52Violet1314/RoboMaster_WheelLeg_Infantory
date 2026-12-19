#ifndef __APP_LEG_CONTROL_HPP__
#define __APP_LEG_CONTROL_HPP__

#include "app_Data_Task.hpp"
#include "app_roll_stability.hpp"
#include <cstdint>

#define LEG_CONTROL_TEST_MODE                       0
#define LEG_CONTROL_TEST_ENABLE_SPRING_COMPENSATION 1

/* 实验性普通摆腿角度PID开关；台阶动作独立由STEP_CLIMB_CONTROL_ENABLE控制。 */
#ifndef LEG_SWING_CONTROL_TEST_ENABLE
#define LEG_SWING_CONTROL_TEST_ENABLE 0
#endif

/* 腿长控制标定参数，单位统一为 m、N、s。
 * 仅供 LegControl_Update() 使用：PID 算法本体不保存任何腿的专用限幅。
 * I_OUTPUT_LIMIT 是积分“输出项”的限幅（N），不是 Err_Int 内部的 m·s。
 * 左右腿使用同一组参数。 */
#define LEG_LENGTH_PID_KP                 500.0f  // N/m
#define LEG_LENGTH_PID_KI                 100.0f  // N/(m·s)
#define LEG_LENGTH_PID_KD                   70.0f  // N·s/m，乘负的实际腿长速度 (m/s)
/* 新几何roll配套试调值：仅ROLL_GEOMETRY_ENABLE开启且起立后的普通运行使用。
 * P比500提高50%，10mm误差产生7.5N修正；不直接按新旧roll目标差的3倍放大。
 * I/D先保持原值，共用下方积分限幅；不新增PID总输出限幅，未经实车整定。 */
#define GEOMETRY_LEG_LENGTH_PID_KP         750.0f  // N/m
#define GEOMETRY_LEG_LENGTH_PID_KI         100.0f  // N/(m·s)
#define GEOMETRY_LEG_LENGTH_PID_KD          70.0f  // N·s/m
#define STEP_LEG_LENGTH_PID_KP             900.0f
#define STEP_LEG_LENGTH_PID_KI             450.0f
#define STEP_LEG_LENGTH_PID_KD              75.0f
#define LEG_LENGTH_PID_DEADBAND_M           0.0001f
#define LEG_LENGTH_PID_I_OUTPUT_LIMIT_N      5.0f
#define LEG_SWING_PID_KP                    20.0f
#define LEG_SWING_PID_KI                    10.0f
#define LEG_SWING_PID_KD                    2.0f
#define LEG_SWING_PID_I_OUTPUT_LIMIT_NM     1.0f
#define LEG_SWING_PID_OUTPUT_LIMIT_NM       4.0f
/* 地面系 theta 与 VMC phi0 方向相反，摆腿 PID 力矩需反向映射。 */
#define LEG_SWING_PID_OUTPUT_SIGN          -1.0f

/* 腿长旋钮映射、气弹簧补偿、roll 差分和腿长 PID 的统一入口。
 * 普通基础目标最高330mm，台阶模式可用340mm；roll单腿行程仍为150~340mm。
 * 摆腿输入为地面系目标腿角，本模块按各侧反馈计算最短角误差。 */
void LegControl_Init(void);
void LegControl_Update(Classic_Data_t *pClassicData, float dt,
                       bool stand_up, bool leg_pid_enabled, bool lqr_enabled, bool airborne, bool step_height_mode,
                       int16_t leg_knob_channel, bool override_leg_target,
                       float override_leg_target_m, bool force_min_leg_target,
                       bool override_left_length, float left_length_target_m, bool step_length_pid,
                       bool swing_left_enable, bool swing_right_enable,
                       bool swing_joint_capacity_limit,
                       float swing_target_rad, float leg_target_offset_m);

/* 获取本轮纯腿长 PID 输出（N）：不含弹簧、固定 +10 N、roll 等补偿。 */
void LegControl_GetLengthPidForce(float *left_n, float *right_n);
/* 获取加入 roll 修正并限幅后的左右腿长目标（m）。 */
void LegControl_GetLengthTargets(float *left_m, float *right_m);

#endif
