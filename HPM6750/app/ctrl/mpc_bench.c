/*
 * mpc_bench.c —— 5 步 MPC 计算耗时基准（纯 C 矩阵运算 + mchtmr 计时）
 *
 * 计时口径：
 *   mchtmr 是 24 MHz 固定计数，1 tick = 1/24 us；CPU 816 MHz，1 tick = 34 cycle。
 *   所以同时给出 us 与 CPU cycle，避免"只看 us 不知道算力用在哪"。
 *
 * 单次"控制步"包含（与 docs/mpc_hpm6754 的伪代码一一对应）：
 *   ① g 组装：X = Φx0 - Xref（50x10 乘 10x1 + 减）后再 g = 2·Γᵀ·Qbar·X - 2·Rbar·Uref
 *      → 50x10 matvec + 20x50 matvec（Qbar/Rbar 是对角阵，用点乘代替完整矩阵乘）
 *   ② K 次投影梯度：HX = H·U（20x20 matvec），U = clip(U - α(HX+g))
 */
#include "mpc_bench.h"

#include <string.h>
#include <math.h>

#include "board.h"
#include "hpm_mchtmr_drv.h"
#include "app_log.h"
#include "app_state.h"
#include "FreeRTOS.h"
#include "task.h"

/* ------------------------------------------------------------------------- */
/* 规模                                                                        */
/* ------------------------------------------------------------------------- */
#define MPC_NX      10U
#define MPC_NU       4U
#define MPC_NP       5U
#define MPC_NV      (MPC_NU * MPC_NP)          /* 20 个决策变量 */
#define MPC_NROW    (MPC_NX * MPC_NP)          /* 50 行预测 */

#define MPC_MCHTMR_HZ   24000000UL
#define MPC_CPU_HZ      816000000UL
#define MPC_CYC_PER_TICK (MPC_CPU_HZ / MPC_MCHTMR_HZ)   /* 34 */

/* 权重（对角，只按元素使用） */
static const float s_Q[MPC_NX] = {
    12.0f, 3.0f, 20.0f, 2.0f, 30.0f, 1.0f, 30.0f, 1.0f, 200.0f, 6.0f
};
static const float s_P[MPC_NX] = {           /* 终端代价，取 Q 的倍数 */
    24.0f, 6.0f, 40.0f, 4.0f, 60.0f, 2.0f, 60.0f, 2.0f, 400.0f, 12.0f
};
static const float s_R[MPC_NU] = { 0.30f, 0.30f, 0.05f, 0.05f };

/* 力矩边界（N·m） */
static const float s_Umin[MPC_NU] = { -6.0f, -6.0f, -20.0f, -20.0f };
static const float s_Umax[MPC_NU] = {  6.0f,  6.0f,  20.0f,  20.0f };

static const float s_Alpha = 0.05f;          /* 投影梯度步长（1/λmax(H) 的保守估计） */

/* ------------------------------------------------------------------------- */
/* 静态存储（全部在 .bss，避免堆）                                             */
/* ------------------------------------------------------------------------- */
static float s_A[MPC_NX * MPC_NX];
static float s_B[MPC_NX * MPC_NU];
static float s_Phi[MPC_NROW * MPC_NX];
static float s_Gamma[MPC_NROW * MPC_NV];
static float s_H[MPC_NV * MPC_NV];
static float s_G[MPC_NV];
static float s_U[MPC_NV];
static float s_X[MPC_NROW];
static float s_Xref[MPC_NROW];
static float s_Uref[MPC_NV];
static float s_UminV[MPC_NV];
static float s_UmaxV[MPC_NV];

volatile Mpc_Bench_Result_t g_Mpc_Result;
static bool s_Inited;
static volatile float s_Sink;                 /* 防止编译器把计算优化掉 */

/* ------------------------------------------------------------------------- */
/* 基础矩阵运算（与 hpm_math 的 hpm_dsp_mat_*_f32 同语义，便于将来替换）        */
/* ------------------------------------------------------------------------- */
#if defined(APP_MPC_USE_HPM_MATH_DSP) && (APP_MPC_USE_HPM_MATH_DSP != 0)
#include "hpm_math.h"
#define MPC_MATVEC(Out, Mat, Vec, Row, Col) \
    hpm_dsp_mat_mult_f32((Mat), (Vec), (Out), (Row), (Col), (Col), 1U)
#else
/** Out[Row] = Mat[Row][Col] * Vec[Col] */
static void Mpc_Matvec(float *Out, const float *Mat, const float *Vec,
                       uint32_t Row, uint32_t Col)
{
    for (uint32_t I = 0U; I < Row; I++) {
        const float *Row_P = &Mat[I * Col];
        float Acc = 0.0f;
        for (uint32_t J = 0U; J < Col; J++) {
            Acc += Row_P[J] * Vec[J];
        }
        Out[I] = Acc;
    }
}
#define MPC_MATVEC(Out, Mat, Vec, Row, Col) Mpc_Matvec((Out), (Mat), (Vec), (Row), (Col))
#endif

static inline uint32_t Mpc_Ticks(void)
{
    return (uint32_t)mchtmr_get_count(HPM_MCHTMR);
}

static inline uint32_t Mpc_Cycles(uint32_t Ticks)
{
    return Ticks * MPC_CYC_PER_TICK;
}

/* ------------------------------------------------------------------------- */
/* 模型与预处理                                                               */
/* ------------------------------------------------------------------------- */
/* 线性化模型：固定腿长、双轮接地的平衡点附近。
 * 数值只是为了"规模真实、条件数像样"，不是标定过的实车模型（标定留待 Phase 3）。 */
static void Mpc_Build_Model(void)
{
    const float Ts = 0.001f;                 /* 1 ms 采样 */
    const float G = 9.81f;

    memset(s_A, 0, sizeof(s_A));
    memset(s_B, 0, sizeof(s_B));

    /* A: 位置-速度-角度-角速度 的标准倒立摆结构 */
    s_A[0 * MPC_NX + 1] = 1.0f;              /* s     <- ds     */
    s_A[1 * MPC_NX + 1] = 0.98f;             /* ds    <- ds     */
    s_A[1 * MPC_NX + 8] = 0.35f;             /* ds    <- pitch  */
    s_A[2 * MPC_NX + 3] = 1.0f;              /* yaw   <- dyaw   */
    s_A[3 * MPC_NX + 3] = 0.95f;             /* dyaw  <- dyaw   */
    s_A[4 * MPC_NX + 5] = 1.0f;              /* th_L  <- dth_L  */
    s_A[5 * MPC_NX + 4] = -18.0f;            /* dth_L <- th_L   */
    s_A[5 * MPC_NX + 5] = 0.90f;
    s_A[6 * MPC_NX + 7] = 1.0f;              /* th_R  <- dth_R  */
    s_A[7 * MPC_NX + 6] = -18.0f;
    s_A[7 * MPC_NX + 7] = 0.90f;
    s_A[8 * MPC_NX + 9] = 1.0f;              /* pitch <- dpitch */
    s_A[9 * MPC_NX + 8] = (G / 0.25f);       /* dpitch<- pitch  */
    s_A[9 * MPC_NX + 9] = 0.96f;

    /* B: 轮端力矩推动 ds/pitch，髋力矩推动腿角 */
    s_B[1 * MPC_NU + 0] = 0.45f;
    s_B[1 * MPC_NU + 1] = 0.45f;
    s_B[3 * MPC_NU + 0] = 0.10f;
    s_B[3 * MPC_NU + 1] = -0.10f;
    s_B[5 * MPC_NU + 2] = 0.30f;
    s_B[7 * MPC_NU + 3] = 0.30f;
    s_B[9 * MPC_NU + 0] = -0.25f;
    s_B[9 * MPC_NU + 1] = -0.25f;

    /* 离散化 Ad = I + Ts·A，Bd = Ts·B（Euler，够本基准用；实车要用 ZOH） */
    {
        float Ad[MPC_NX * MPC_NX];
        float Bd[MPC_NX * MPC_NU];
        for (uint32_t I = 0U; I < MPC_NX; I++) {
            for (uint32_t J = 0U; J < MPC_NX; J++) {
                Ad[I * MPC_NX + J] = (I == J ? 1.0f : 0.0f) + Ts * s_A[I * MPC_NX + J];
            }
            for (uint32_t J = 0U; J < MPC_NU; J++) {
                Bd[I * MPC_NU + J] = Ts * s_B[I * MPC_NU + J];
            }
        }
        memcpy(s_A, Ad, sizeof(s_A));
        memcpy(s_B, Bd, sizeof(s_B));
    }
}

/* Φ = 把 A^k 堆起来；Γ 的第 i 行块 = A^(i-1-j)·B */
static void Mpc_Build_Prediction(void)
{
    float Ak[MPC_NX * MPC_NX];
    float Tmp[MPC_NX * MPC_NX];

    memset(s_Phi, 0, sizeof(s_Phi));
    memset(s_Gamma, 0, sizeof(s_Gamma));

    memcpy(Ak, s_A, sizeof(Ak));                 /* A^1 */
    for (uint32_t Step = 0U; Step < MPC_NP; Step++) {
        /* Φ 的第 Step 块 = A^(Step+1) */
        memcpy(&s_Phi[(Step * MPC_NX) * MPC_NX], Ak, sizeof(Ak));

        /* Γ 的第 Step 块第 j 列块 = A^(Step-j)·B，j <= Step */
        for (uint32_t J = 0U; J <= Step; J++) {
            /* A^(Step-J) 先算出来（Step-J=0 时是单位阵） */
            memset(Tmp, 0, sizeof(Tmp));
            for (uint32_t I = 0U; I < MPC_NX; I++) {
                Tmp[I * MPC_NX + I] = 1.0f;
            }
            for (uint32_t P = 0U; P < (Step - J); P++) {
                float Next[MPC_NX * MPC_NX];
                for (uint32_t R = 0U; R < MPC_NX; R++) {
                    for (uint32_t C = 0U; C < MPC_NX; C++) {
                        float Acc = 0.0f;
                        for (uint32_t K = 0U; K < MPC_NX; K++) {
                            Acc += Tmp[R * MPC_NX + K] * s_A[K * MPC_NX + C];
                        }
                        Next[R * MPC_NX + C] = Acc;
                    }
                }
                memcpy(Tmp, Next, sizeof(Tmp));
            }
            /* 写入 Γ 的第 (Step, J) 块 = Tmp · B */
            for (uint32_t R = 0U; R < MPC_NX; R++) {
                for (uint32_t C = 0U; C < MPC_NU; C++) {
                    float Acc = 0.0f;
                    for (uint32_t K = 0U; K < MPC_NX; K++) {
                        Acc += Tmp[R * MPC_NX + K] * s_B[K * MPC_NU + C];
                    }
                    s_Gamma[(Step * MPC_NX + R) * MPC_NV + (J * MPC_NU + C)] = Acc;
                }
            }
        }

        /* Ak = A^(Step+2) */
        {
            float Next[MPC_NX * MPC_NX];
            for (uint32_t R = 0U; R < MPC_NX; R++) {
                for (uint32_t C = 0U; C < MPC_NX; C++) {
                    float Acc = 0.0f;
                    for (uint32_t K = 0U; K < MPC_NX; K++) {
                        Acc += Ak[R * MPC_NX + K] * s_A[K * MPC_NX + C];
                    }
                    Next[R * MPC_NX + C] = Acc;
                }
            }
            memcpy(Ak, Next, sizeof(Ak));
        }
    }

    /* H = 2·(Γᵀ·Qbar·Γ + Rbar)，Qbar 对角（最后一行块用 P） */
    memset(s_H, 0, sizeof(s_H));
    for (uint32_t R = 0U; R < MPC_NV; R++) {
        for (uint32_t C = 0U; C < MPC_NV; C++) {
            float Acc = 0.0f;
            for (uint32_t I = 0U; I < MPC_NROW; I++) {
                const uint32_t Block = I / MPC_NX;
                const float W = (Block == (MPC_NP - 1U)) ? s_P[I % MPC_NX] : s_Q[I % MPC_NX];
                Acc += s_Gamma[I * MPC_NV + R] * W * s_Gamma[I * MPC_NV + C];
            }
            Acc *= 2.0f;
            if (R == C) {
                Acc += 2.0f * s_R[R / MPC_NP];   /* Rbar 对角 */
            }
            s_H[R * MPC_NV + C] = Acc;
        }
    }

    /* 参考与边界 */
    for (uint32_t I = 0U; I < MPC_NROW; I++) {
        s_Xref[I] = 0.0f;
    }
    s_Xref[0] = 0.10f;                            /* 目标前进 10 cm */
    for (uint32_t I = 0U; I < MPC_NV; I++) {
        s_Uref[I] = 0.0f;
    }
    for (uint32_t Step = 0U; Step < MPC_NP; Step++) {
        for (uint32_t C = 0U; C < MPC_NU; C++) {
            s_UminV[Step * MPC_NU + C] = s_Umin[C];
            s_UmaxV[Step * MPC_NU + C] = s_Umax[C];
        }
    }
}

void App_Mpc_Bench_Init(void)
{
    uint32_t T0;
    uint32_t T1;
    uint32_t Ticks;

    if (s_Inited) {
        return;
    }

    T0 = Mpc_Ticks();
    Mpc_Build_Model();
    Mpc_Build_Prediction();
    T1 = Mpc_Ticks();
    Ticks = T1 - T0;

    s_Inited = true;
    g_Mpc_Result.Preprocess_Us = Ticks / (MPC_MCHTMR_HZ / 1000000UL);

    App_Log("mpc", "预处理 Φ/Γ/H 一次: %lu us (%lu kcycle)",
            (unsigned long)(Ticks / (MPC_MCHTMR_HZ / 1000000UL)),
            (unsigned long)(Mpc_Cycles(Ticks) / 1000UL));
    App_Log("mpc", "规模: x=%u, u=%u, N=%u -> 预测 %u 行 / %u 个决策变量",
            (unsigned)MPC_NX, (unsigned)MPC_NU, (unsigned)MPC_NP,
            (unsigned)MPC_NROW, (unsigned)MPC_NV);
}

/* ------------------------------------------------------------------------- */
/* 单步 MPC                                                                   */
/* ------------------------------------------------------------------------- */
/** 返回一次控制步耗时（mchtmr tick） */
static uint32_t Mpc_One_Step(const float *X0, uint32_t Iterations)
{
    float Ax[MPC_NROW];
    float Resid[MPC_NV];
    float Hx[MPC_NV];

    const uint32_t T0 = Mpc_Ticks();

    /* ① Xref 偏差 + Φx0 */
    MPC_MATVEC(Ax, s_Phi, X0, MPC_NROW, MPC_NX);
    for (uint32_t I = 0U; I < MPC_NROW; I++) {
        s_X[I] = Ax[I] - s_Xref[I];
    }

    /* g = 2·Γᵀ·Qbar·X - 2·Rbar·Uref */
    {
        /* 先做 Qbar·X（对角），再乘 Γᵀ（20x50） */
        float Qx[MPC_NROW];
        for (uint32_t I = 0U; I < MPC_NROW; I++) {
            const uint32_t Block = I / MPC_NX;
            const float W = (Block == (MPC_NP - 1U)) ? s_P[I % MPC_NX] : s_Q[I % MPC_NX];
            Qx[I] = s_X[I] * W;
        }
        for (uint32_t R = 0U; R < MPC_NV; R++) {
            float Acc = 0.0f;
            for (uint32_t I = 0U; I < MPC_NROW; I++) {
                Acc += s_Gamma[I * MPC_NV + R] * Qx[I];
            }
            s_G[R] = 2.0f * Acc - 2.0f * s_R[R / MPC_NP] * s_Uref[R];
        }
    }

    /* ② 投影梯度迭代（warm start：s_U 保留上一次的解，左移一位） */
    for (uint32_t Step = 0U; Step < (MPC_NP - 1U); Step++) {
        memmove(&s_U[Step * MPC_NU], &s_U[(Step + 1U) * MPC_NU], MPC_NU * sizeof(float));
    }
    for (uint32_t C = 0U; C < MPC_NU; C++) {
        s_U[(MPC_NP - 1U) * MPC_NU + C] = s_U[(MPC_NP - 2U) * MPC_NU + C];
    }

    for (uint32_t It = 0U; It < Iterations; It++) {
        MPC_MATVEC(Hx, s_H, s_U, MPC_NV, MPC_NV);
        for (uint32_t I = 0U; I < MPC_NV; I++) {
            Resid[I] = Hx[I] + s_G[I];
        }
        for (uint32_t I = 0U; I < MPC_NV; I++) {
            float V = s_U[I] - s_Alpha * Resid[I];
            if (V < s_UminV[I]) {
                V = s_UminV[I];
            } else if (V > s_UmaxV[I]) {
                V = s_UmaxV[I];
            }
            s_U[I] = V;
        }
    }

    s_Sink += s_U[0];

    return Mpc_Ticks() - T0;
}

void App_Mpc_Bench_Run(uint32_t Iterations, uint32_t Runs)
{
    float X0[MPC_NX];
    uint32_t Ticks_Sum = 0U;
    uint32_t Ticks_Min = 0xFFFFFFFFUL;
    uint32_t Ticks_Max = 0U;

    if (!s_Inited) {
        App_Mpc_Bench_Init();
    }
    if (Iterations == 0U) {
        Iterations = 50U;
    }
    if (Runs == 0U) {
        Runs = 100U;
    }

    /* 让每个样本的初值略有不同，避免"同一份数据反复算"被缓存/预测优化 */
    for (uint32_t I = 0U; I < MPC_NX; I++) {
        X0[I] = 0.0f;
    }
    X0[8] = 0.02f;                    /* pitch 2 deg */
    X0[1] = 0.30f;                    /* 前进速度 */

    /* FreeRTOS 的 RISC-V 端口虽然保存了 f0-f31，但基准仍挂起调度器：
     * ① 排除任务切换对计时的干扰；② 保证结果可重复。
     * 注意上电自动运行时调度器还没启动，此时不能调用 vTaskSuspendAll()。 */
    {
        const bool Sched_Running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
        if (Sched_Running) {
            vTaskSuspendAll();
        }

    for (uint32_t R = 0U; R < Runs; R++) {
        uint32_t Ticks;

        X0[0] = (float)R * 0.0001f;
        Ticks = Mpc_One_Step(X0, Iterations);

        Ticks_Sum += Ticks;
        if (Ticks < Ticks_Min) {
            Ticks_Min = Ticks;
        }
        if (Ticks > Ticks_Max) {
            Ticks_Max = Ticks;
        }
    }

    if (Sched_Running) {
        (void)xTaskResumeAll();
    }
    }

    {
        const uint32_t Avg = Ticks_Sum / Runs;
        const uint32_t Us_Avg = Avg / (MPC_MCHTMR_HZ / 1000000UL);
        const uint32_t Us_Min = Ticks_Min / (MPC_MCHTMR_HZ / 1000000UL);
        const uint32_t Us_Max = Ticks_Max / (MPC_MCHTMR_HZ / 1000000UL);
        const uint32_t Cyc_Avg = Mpc_Cycles(Avg);

        g_Mpc_Result.Iterations = Iterations;
        g_Mpc_Result.Runs       = Runs;
        g_Mpc_Result.Avg_Us     = Us_Avg;
        g_Mpc_Result.Min_Us     = Us_Min;
        g_Mpc_Result.Max_Us     = Us_Max;
        g_Mpc_Result.Avg_Cycles = Cyc_Avg;
        g_Mpc_Result.Valid      = 1U;

        App_Log("mpc", "N=%u 步 / %u 变量 / %lu 次迭代 / %lu 样本",
                (unsigned)MPC_NP, (unsigned)MPC_NV,
                (unsigned long)Iterations, (unsigned long)Runs);
        App_Log("mpc", "单步耗时: avg=%lu us (%lu kcycle), min=%lu us, max=%lu us",
                (unsigned long)Us_Avg, (unsigned long)(Cyc_Avg / 1000UL),
                (unsigned long)Us_Min, (unsigned long)Us_Max);
        App_Log("mpc", "其中每迭代 ≈ %lu us（H·U + 投影，%u 维）",
                (unsigned long)(Us_Avg / Iterations), (unsigned)MPC_NV);

        /* 预算分析 */
        if (Us_Max < 1000U) {
            App_Log("mpc", "1 kHz 周期(1000 us) 占用 %.1f%%，余量 %lu us -> 可放进控制环",
                    (double)Us_Avg * 100.0 / 1000.0, (unsigned long)(1000U - Us_Max));
        } else if (Us_Max < 2000U) {
            App_Log("mpc", "1 kHz 放不下；2 kHz 周期(500 us) 更不行。建议 2 ms 周期或拆到 core1");
        } else {
            App_Log("mpc", "超出 2 ms 周期，需要降迭代次数/降维或换 DSP 库");
        }
    }
}
