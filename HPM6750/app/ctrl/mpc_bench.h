/*
 * mpc_bench.h —— 5 步时域 MPC 的**计算耗时**基准
 *
 * 目的不是做控制器，而是回答两个工程问题：
 *   1. 这颗 816 MHz 的 RISC-V，跑一次"N=5 步、20 个决策变量"的线性 MPC，
 *      从组装 g 到投影梯度迭代收敛，到底要多少微秒？
 *   2. 这个耗时放进 1 ms / 2 ms 的控制周期，还剩多少余量？
 *
 * 模型规模与仓库 docs/mpc_hpm6754/HPM6754_MPC5_方案.md 一致：
 *   x: 10 维（s, ds, yaw, dyaw, theta_L, dtheta_L, theta_R, dtheta_R, pitch, dpitch）
 *   u:  4 维（TwL, TwR, TbL, TbR）
 *   N = 5  → 预测 50 行、决策变量 20 个
 *
 * 数学库说明（重要）：
 *   真正的 hpm_math DSP 实现依赖 Andes 定制的 nds-gcc 与预编译 libdsp.a。
 *   本工程现有工具链是 rv32imac/ilp32（软浮点），实测：
 *     - libdspf.a / libdspd.a 是硬浮点 ABI，与本工程不兼容；
 *     - libdsp.a 虽是软浮点，但含 Andes DSP 重定位（0xf1/0xf5），本 linker 不识别。
 *   因此这里用同签名的纯 C 矩阵乘实现；若将来换 nds-gcc 工具链，把
 *   APP_MPC_USE_HPM_MATH_DSP 置 1 即可切到 hpm_dsp_mat_mult_f32()。
 */
#ifndef APP_MPC_BENCH_H
#define APP_MPC_BENCH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 基准结果（同时放在全局里，便于没有串口时用调试器读） */
typedef struct {
    uint32_t Iterations;
    uint32_t Runs;
    uint32_t Avg_Us;
    uint32_t Min_Us;
    uint32_t Max_Us;
    uint32_t Avg_Cycles;
    uint32_t Preprocess_Us;
    uint32_t Valid;
} Mpc_Bench_Result_t;

extern volatile Mpc_Bench_Result_t g_Mpc_Result;

/** 构建 Φ/Γ/H（一次性，可在上电时调用；重复调用只构建一次） */
void App_Mpc_Bench_Init(void);

/**
 * @brief 跑一轮基准并打印结果
 * @param Iterations 投影梯度迭代次数（建议 20/50/100 各跑一次看收敛-耗时曲线）
 * @param Runs       统计样本数（默认 100）
 */
void App_Mpc_Bench_Run(uint32_t Iterations, uint32_t Runs);

#ifdef __cplusplus
}
#endif

#endif /* APP_MPC_BENCH_H */
