/*
 * vmc.H —— 轮腿四连杆的虚拟力控制（VMC）解算
 *
 * 结构（俯视单腿，单位 M）：
 *
 *        A(髋)──L1──B(大腿关节)──L2──C(小腿端/轮心)
 *          \                         /
 *           L4(髋臂)      L3(连杆)   /
 *            \                     /
 *             D ────── 连杆 ──────┘
 *
 *   Phi1 = 大腿角（L1），Phi4 = 髋臂角（L4），phi2 = 小腿角（L2），phi3 = 连杆角（L3）
 *   虚拟腿：等效为从髋部指向轮心的“腿长 L0 + 腿角 phi0”
 *
 * 与 STM32 工程 APP/src/app_vmc.cpp 的公式逐项一致（数值也一样），
 * 只把 Classic_Data_t 换成了 App_Leg_t / App_Ctrl_Out_t。
 */
#ifndef APP_VMC_H
#define APP_VMC_H

#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 单腿正运动学：由 Phi1/Phi4 解出 phi2/phi3/L0/phi0 */
void Vmc_Solve_Leg(float Phi1_Rad, float Phi4_Rad, App_Leg_t *Leg);

/** 两腿一起更新，并对 L0/dphi0 做一阶微分 + 低通（对齐 STM32 update 语义） */
void Vmc_Update(App_Leg_t legs[LEG_COUNT],
                const float Phi1[LEG_COUNT], const float Phi4[LEG_COUNT],
                float Dt);

/** 虚拟力/力矩 -> 两个关节力矩 */
void Vmc_Map_Force(const App_Leg_t *Leg, float F0_N, float Tp_Nm,
                   float *T1_Nm, float *T2_Nm);

/** 限幅：Tp 与关节力矩分别按配置上限 */
float Vmc_Clamp_Symmetric(float Value, float Limit);

#ifdef __cplusplus
}
#endif

#endif /* APP_VMC_H */
