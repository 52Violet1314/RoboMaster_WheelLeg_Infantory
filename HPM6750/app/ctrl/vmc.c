/*
 * vmc.c —— 四连杆 VMC 解算实现
 *
 * 说明：STM32 版本用 CMSIS-DSP 的 arm_sin_f32 / arm_cos_f32 / arm_sqrt_f32。
 * HPM6750 是 RISC-V，CMSIS-DSP 的预编译库不可用；这里直接用编译器 libm
 * （newlib-nano）的 sinf/cosf/sqrtf —— 精度更高，单腿约 30 条浮点指令，
 * 816MHz 下开销可以忽略（实测见 docs/02_实时性能.md）。
 */
#include "vmc.h"

#include <math.H>

static float s_Last_L0[LEG_COUNT];
static float s_Last_Dl0[LEG_COUNT];
static float s_Last_Phi0[LEG_COUNT];

float Vmc_Clamp_Symmetric(float Value, float Limit)
{
    if (Value > Limit) {
        return Limit;
    }
    if (Value < -Limit) {
        return -Limit;
    }
    return Value;
}

static void Vmc_Solve(float Phi1, float Phi4, App_Leg_t *Leg)
{
    const float L1 = LEG_L1_M;
    const float L2 = LEG_L2_M;
    const float L3 = LEG_L3_M;
    const float L4 = LEG_L4_M;

    const float Yd = L4 * sinf(Phi4);
    const float Yb = L1 * sinf(Phi1);
    const float Xd = L4 * cosf(Phi4);
    const float Xb = L1 * cosf(Phi1);

    const float Dx = Xd - Xb;
    const float Dy = Yd - Yb;
    const float Lbd2 = Dx * Dx + Dy * Dy;

    const float A0 = 2.0f * L2 * Dx;
    const float B0 = 2.0f * L2 * Dy;
    const float C0 = L2 * L2 + Lbd2 - L3 * L3;

    float Root_Sq = A0 * A0 + B0 * B0 - C0 * C0;
    if (Root_Sq < 0.0f) {
        Root_Sq = 0.0f;          /* 机构奇异/装配误差：钳到 0，避免 NaN 扩散 */
    }

    Leg->Phi1_Rad = Phi1;
    Leg->Phi4_Rad = Phi4;
    Leg->Phi2_Rad = 2.0f * atan2f(B0 + sqrtf(Root_Sq), A0 + C0);

    {
        const float Y3 = Yb - Yd + L2 * sinf(Leg->Phi2_Rad);
        const float X3 = Xb - Xd + L2 * cosf(Leg->Phi2_Rad);
        Leg->Phi3_Rad = atan2f(Y3, X3);
    }

    {
        const float Xc = L1 * cosf(Phi1) + L2 * cosf(Leg->Phi2_Rad);
        const float Yc = L1 * sinf(Phi1) + L2 * sinf(Leg->Phi2_Rad);
        Leg->L0_M = sqrtf(Xc * Xc + Yc * Yc);
        Leg->Phi0_Rad = atan2f(Yc, Xc);
    }
}

void Vmc_Solve_Leg(float Phi1_Rad, float Phi4_Rad, App_Leg_t *Leg)
{
    if (Leg == 0) {
        return;
    }
    Vmc_Solve(Phi1_Rad, Phi4_Rad, Leg);
}

void Vmc_Update(App_Leg_t legs[LEG_COUNT],
                const float Phi1[LEG_COUNT], const float Phi4[LEG_COUNT],
                float Dt)
{
    if ((legs == 0) || (Phi1 == 0) || (Phi4 == 0)) {
        return;
    }
    if (Dt <= 0.0005f) {
        Dt = 0.001f;
    }

    for (uint32_t Side = 0U; Side < LEG_COUNT; Side++) {
        const float Inv_Dt = 1.0f / Dt;
        App_Leg_t *Leg = &legs[Side];

        Vmc_Solve(Phi1[Side], Phi4[Side], Leg);

        /* 腿长速度/加速度：一阶差分 + 低通（保留 STM32 的 0.2 系数） */
        {
            const float Raw_Dl0 = (Leg->L0_M - s_Last_L0[Side]) * Inv_Dt;
            Leg->DL0_M_S = LEG_FEEDBACK_FILTER_A * Raw_Dl0 +
                           (1.0f - LEG_FEEDBACK_FILTER_A) * Leg->DL0_M_S;
            const float Raw_Ddl0 = (Leg->DL0_M_S - s_Last_Dl0[Side]) * Inv_Dt;
            Leg->DdL0_M_S2 = LEG_FEEDBACK_FILTER_A * Raw_Ddl0 +
                             (1.0f - LEG_FEEDBACK_FILTER_A) * Leg->DdL0_M_S2;
            s_Last_Dl0[Side] = Leg->DL0_M_S;
        }

        /* 腿角速度：用真实 1/Dt（STM32 侧写死 ×1000 只在 Dt=1ms 时等价） */
        {
            const float Raw_Dphi0 = (Leg->Phi0_Rad - s_Last_Phi0[Side]) * Inv_Dt;
            Leg->Dphi0_Rad_S = LEG_FEEDBACK_FILTER_A * Raw_Dphi0 +
                               (1.0f - LEG_FEEDBACK_FILTER_A) * Leg->Dphi0_Rad_S;
        }

        s_Last_L0[Side] = Leg->L0_M;
        s_Last_Phi0[Side] = Leg->Phi0_Rad;
    }
}

void Vmc_Map_Force(const App_Leg_t *Leg, float F0_N, float Tp_Nm,
                   float *T1_Nm, float *T2_Nm)
{
    if ((Leg == 0) || (T1_Nm == 0) || (T2_Nm == 0)) {
        return;
    }

    const float L1 = LEG_L1_M;
    const float L4 = LEG_L4_M;

    float Sin32 = sinf(Leg->Phi3_Rad - Leg->Phi2_Rad);
    /* 机构接近奇异时 Sin32 -> 0，雅可比会爆；限幅到 0.05（约 3°） */
    if (fabsf(Sin32) < 0.05f) {
        Sin32 = (Sin32 >= 0.0f) ? 0.05f : -0.05f;
    }

    const float Sin12 = sinf(Leg->Phi1_Rad - Leg->Phi2_Rad);
    const float Sin03 = sinf(Leg->Phi0_Rad - Leg->Phi3_Rad);
    const float Cos03 = cosf(Leg->Phi0_Rad - Leg->Phi3_Rad);
    const float Sin02 = sinf(Leg->Phi0_Rad - Leg->Phi2_Rad);
    const float Cos02 = cosf(Leg->Phi0_Rad - Leg->Phi2_Rad);
    const float Sin34 = sinf(Leg->Phi3_Rad - Leg->Phi4_Rad);

    const float L0 = (Leg->L0_M > 0.01f) ? Leg->L0_M : 0.01f;

    const float J11 = L1 * Sin03 * Sin12 / Sin32;
    const float J12 = L1 * Cos03 * Sin12 / (L0 * Sin32);
    const float J21 = L4 * Sin02 * Sin34 / Sin32;
    const float J22 = L4 * Cos02 * Sin34 / (L0 * Sin32);

    *T1_Nm = J11 * F0_N + J12 * Tp_Nm;
    *T2_Nm = J21 * F0_N + J22 * Tp_Nm;
}
