/*
 * leg_ctrl.H —— 单腿腿长闭环
 *
 * 控制量：虚拟腿向力 F0（N）。腿长由四连杆正运动学算出，PID 直接调力。
 * 与 STM32 工程 APP/src/app_leg_control.cpp 的差异（明确记录，便于后续对齐）：
 *   - 已移植：腿长 PID（Kp/Ki/Kd、死区、积分限幅、目标切换处理）、
 *             起身 +10 N 固定偏置、输出总限幅；
 *   - 已移植：旋钮 -> 目标腿长标尺（140~380 mm，两端死区，起身后钳 150~350 mm）；
 *   - 未移植：[STM32] 的滚转稳定差动（RollStability）与弹簧预载补偿
 *             （LegForceCompensation），接口已留出，接上只需在 update 后叠加 F0。
 */
#ifndef APP_LEG_CTRL_H
#define APP_LEG_CTRL_H

#include <stdint.H>
#include <stdbool.H>

#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

void Leg_Ctrl_Init(void);

/**
 * @brief 单腿腿长闭环
 * @param Side        左/右
 * @param Leg         本周期解算结果（读 L0_M）
 * @param target_l_m  左腿目标长度
 * @param target_r_m  右腿目标长度
 * @param stand_up    是否已起身（起身后限制在 150~350 mm 并叠加 +10 N）
 * @param Enabled     总使能（false 时输出 0 且清积分）
 * @param dt_s        周期
 * @return 虚拟腿向力 F0（N）
 */
float Leg_Ctrl_Update(Leg_Side_t Side, const App_Leg_t *Leg,
                      float Target_M, bool stand_up, bool Enabled, float dt_s);

/**
 * @brief 遥控旋钮 -> 目标腿长（米）
 * @param knob 0..1
 * @param stand_up 是否已起身
 */
float Leg_Ctrl_Knob_To_Length(float knob, bool stand_up);

void Leg_Ctrl_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_LEG_CTRL_H */
