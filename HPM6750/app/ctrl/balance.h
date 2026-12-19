/*
 * balance.H —— 轮端平衡环
 *
 * 现状（v1，明确标注）：
 *   这是**接口已经打通、增益尚未整定**的 PD 平衡环，用来替代 STM32 侧的 10 维
 *   LQR（[STM32] 的 LQR 实现在 APP/src/app_K_value.cpp + numeric_lqr.py 生成）。
 *   默认增益全部为 0，因此上电后轮端不出力 —— 这是刻意的：没有上车整定过的
 *   增益绝不能让机器人自己动起来。
 *
 * 下一步移植 LQR 的两个落点：
 *   1. 把 app_K_value.cpp 的 41 组 K（4x10）导出成 lqr_gain_schedule.c；
 *   2. 在 Balance_Update() 里按腿长插值 K，用 10 维状态算 [Fw_L, Fw_R, Tp_L, Tp_R]，
 *      其中 Fw 部分覆盖本函数，Tp 部分由 leg_ctrl 之后叠加。
 */
#ifndef APP_BALANCE_H
#define APP_BALANCE_H

#include <stdbool.H>

#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

void Balance_Init(void);

/**
 * @brief 轮端虚拟力
 * @param Out         两腿输出（写 Fw_N）
 * @param Imu         姿态快照
 * @param Target      目标（v_set / w_set / pitch_ref）
 * @param V_Meas_M_S  轮速实测（两轮平均，M/s）
 * @param w_meas_rad_s 偏航角速度实测
 * @param Enabled     总使能
 */
void Balance_Update(App_Ctrl_Out_t Out[LEG_COUNT], const App_Imu_t *Imu,
                    const App_Target_t *Target,
                    float V_Meas_M_S, float w_meas_rad_s, bool Enabled);

/** 单轮前向速度（M/s 口径，含右侧镜像符号与 STM32 同一标定） */
float Balance_Wheel_Velocity(Leg_Side_t Side);

/** 两轮平均前向速度（M/s） */
float Balance_Wheel_Speed(const App_Leg_t legs[LEG_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* APP_BALANCE_H */
