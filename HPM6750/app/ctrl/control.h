/*
 * control.H —— 1ms 控制主流水线
 *
 * 这一步相当于 STM32 工程里的 CalculateTask + ControlTask 合体：
 *   读电机反馈 -> 四连杆解算 -> 安全判定 -> 腿长闭环 -> 平衡环 -> VMC 映射 -> 下发
 * 合并的理由：HPM6750 单核 816MHz 跑完整条链开销远小于 1ms，先保住“一拍算完”
 * 的确定性；等控制律变重（LQR/MPC）再按 STM32 的结构拆成两个任务。
 */
#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.H>

#include "app_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化：PID、平衡环、使能电机（上电即使能，输出为 0 力矩） */
void App_Control_Init(void);

/** 1ms 周期调用（由 Control 任务驱动） */
void App_Control_Step_1ms(void);

/** 清除故障锁存并回到 DISABLED（shell: ctrl reset） */
void App_Control_Reset_Fault(void);

/** 当前是否在出力状态 */
bool App_Control_Enabled(void);

/** 最近一个周期的执行时间（us） */
uint32_t App_Control_Last_Us(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_CONTROL_H */
