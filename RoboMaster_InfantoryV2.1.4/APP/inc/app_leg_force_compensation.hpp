#ifndef __APP_LEG_FORCE_COMPENSATION_HPP__
#define __APP_LEG_FORCE_COMPENSATION_HPP__

/* 腿部气弹簧 F0 补偿：四连杆几何 + 气弹簧两参数（等温理想气体律）。
 *
 * AE = 0 时五连杆退化为风筝形四连杆，恒关于腿轴 AC 对称：
 *   l1 = l4 = a = 0.210 m（髋-膝）、l2 = l3 = b = 0.250 m（膝-轮）
 * 气弹簧下端在 l3 上距 D 点 r = DC/8 = 0.03125 m，上端接髋关节 E，于是
 *   s^2 = a^2 + r^2 - 2 a r cos(theta) = p0 + p1 * L0^2
 *   J = ds/dL0 = p1 * L0 / s
 *   F0 = -J * K / (s - s0)
 * p0、p1 由连杆尺寸确定，只有 K、s0 由实测数据辨识；具体数值在
 * app_leg_force_compensation.cpp。
 *
 * 采样表 140~380 mm 每 10 mm 一项，来自 fit_leg_spring_compensation.m，
 * 只用于审阅和重新拟合记录；实际运行使用同一模型的连续函数。
 * 负值为收腿/拉腿。 */
#define LEG_FORCE_COMP_TABLE_COUNT    25U
#define LEG_FORCE_COMP_MIN_LENGTH_M   0.140f
#define LEG_FORCE_COMP_LENGTH_STEP_M  0.010f
#define LEG_FORCE_COMP_MAX_LENGTH_M   0.380f

typedef struct {
    float leg_length_m;
    float f0_compensation_n;
} LegForceCompensationParam_t;

extern const LegForceCompensationParam_t
        LegForceCompensationTable[LEG_FORCE_COMP_TABLE_COUNT];

/* 连续函数 F0 = -J(L0) * K / (s(L0) - s0)，一次 sqrt：
 *   s = sqrt(p0 + p1 * L0^2)，J = p1 * L0 / s。
 * L0 越界钳到 [140, 380] mm；函数在钳位点连续，不产生 F0 跳变，
 * 因此不需要端点拼接、斜率匹配或额外的力修正。 */
#ifdef __cplusplus
extern "C" {
#endif
float LegForceCompensation_GetFittedF0(float leg_length_m);
#ifdef __cplusplus
}
#endif

#endif
