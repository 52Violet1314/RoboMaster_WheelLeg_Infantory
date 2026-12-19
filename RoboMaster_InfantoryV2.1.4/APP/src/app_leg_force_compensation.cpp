#include "app_leg_force_compensation.hpp"
#include <math.h>

/* 气弹簧 F0 补偿：连杆几何模型，取代原来的四阶多项式 + 两段 smoothstep
 * + 130~140 mm Hermite 拼接（9 个手调参数）。
 *
 * 虚功原理给出 F0 = -J * F_spring(s)：气弹簧推长腿，补偿反向拉回。
 * J 与 s 只由连杆几何决定，与摆腿角无关；需要辨识的只有气弹簧的 K、s0。
 * 该安装位置下气弹簧轴线与 ED 的夹角全程 5~9 度，与实车"气弹簧与 ED
 * 平行、交点距 D 约 30 mm"一致。
 *
 * 辨识：140~370 mm 共 24 个实测点最小二乘；380 mm 的 +2 N 相对 370 mm
 * 跳变 37 N，按测量异常点剔除。RMSE 0.87 N、最大偏差 2.04 N
 * （原分段拟合 1.91 N / 5.31 N）。 */
#define LEG_FORCE_COMP_P0_M2     0.031751562f
#define LEG_FORCE_COMP_P1        0.125000000f
#define LEG_FORCE_COMP_C_NM2     1.570828598f
#define LEG_FORCE_COMP_S0_M      0.145000000f

/* p0  = a^2 + r^2 - (r/b) * (a^2 + b^2)
 *      = 0.210^2 + 0.03125^2 - 0.125 * (0.210^2 + 0.250^2) = 0.031751562 m^2
 * p1  = r / b = 0.03125 / 0.250 = 0.125
 * C   = p1 * K，K = 12.566629 N*m（等温理想气体 P*V）
 * s0  = 0.145 m，等效气柱零点长度，即 s0 + 59 mm 处为名义气柱长度。
 * 采样表数值单位 N，负值为收腿。 */
const LegForceCompensationParam_t
        LegForceCompensationTable[LEG_FORCE_COMP_TABLE_COUNT] = {
    {0.140f, -29.776f}, {0.150f, -30.977f}, {0.160f, -32.044f},
    {0.170f, -32.983f}, {0.180f, -33.799f}, {0.190f, -34.498f},
    {0.200f, -35.086f}, {0.210f, -35.572f}, {0.220f, -35.962f},
    {0.230f, -36.262f}, {0.240f, -36.481f}, {0.250f, -36.625f},
    {0.260f, -36.700f}, {0.270f, -36.713f}, {0.280f, -36.670f},
    {0.290f, -36.576f}, {0.300f, -36.437f}, {0.310f, -36.258f},
    {0.320f, -36.044f}, {0.330f, -35.797f}, {0.340f, -35.524f},
    {0.350f, -35.226f}, {0.360f, -34.908f}, {0.370f, -34.572f},
    {0.380f, -34.221f},
};

float LegForceCompensation_GetFittedF0(float leg_length_m) {
    if (!isfinite(leg_length_m)) return 0.0f;

    /* 运行区间 140~380 mm（腿长旋钮下限 0.140 m）。越界只做钳位：
     * 函数在两端本来就连续，钳位不会引入 F0 跳变。 */
    if (leg_length_m < LEG_FORCE_COMP_MIN_LENGTH_M)
        leg_length_m = LEG_FORCE_COMP_MIN_LENGTH_M;
    if (leg_length_m > LEG_FORCE_COMP_MAX_LENGTH_M)
        leg_length_m = LEG_FORCE_COMP_MAX_LENGTH_M;

    /* F0 = -C * L0 / (s * (s - s0))，s = sqrt(p0 + p1 * L0^2)。 */
    const float spring_length_m = sqrtf(LEG_FORCE_COMP_P0_M2
            + LEG_FORCE_COMP_P1 * leg_length_m * leg_length_m);
    return -LEG_FORCE_COMP_C_NM2 * leg_length_m /
            (spring_length_m * (spring_length_m - LEG_FORCE_COMP_S0_M));
}
