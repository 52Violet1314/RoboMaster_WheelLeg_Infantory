/*
 * app_rtos.H —— FreeRTOS 任务划分
 *
 * 任务表（对齐 STM32 工程的 app_Task.cpp）：
 *   CTRL     1ms   优先级 9   控制主流水线（读电机→解算→控制→下发）
 *   REMOTE   1ms   优先级 8   SBUS 解析、目标速度
 *   INS      1ms   优先级 7   hi14 解析、姿态
 *   LINK    10ms   优先级 4   RS485 板间通信
 *   SHELL    5ms   优先级 3   命令行
 *   DEFAULT 500ms  优先级 2   心跳 / 栈水位
 *
 * 为什么 CTRL 优先级最高：它是最硬的实时约束（1ms 内必须完成一拍），
 * 其它任务都可以被它抢占；INS/REMOTE 被推迟几拍不会破坏闭环。
 */
#ifndef APP_RTOS_H
#define APP_RTOS_H

#include <stdint.H>

#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_TASK_CTRL = 0,
    APP_TASK_REMOTE,
    APP_TASK_INS,
    APP_TASK_LINK,
    APP_TASK_SHELL,
    APP_TASK_DEFAULT,
    APP_TASK_ID_COUNT
} App_Task_Id_t;

/** 创建全部任务并启动调度器（不返回） */
void App_Rtos_Start(void) __attribute__((noreturn));

TaskHandle_t App_Rtos_Task(App_Task_Id_t Id);
const char  *App_Rtos_Task_Name(App_Task_Id_t Id);

/** 距上个控制周期的抖动统计（us），用于判断调度是否稳定 */
uint32_t App_Rtos_Ctrl_Jitter_Us(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_RTOS_H */
