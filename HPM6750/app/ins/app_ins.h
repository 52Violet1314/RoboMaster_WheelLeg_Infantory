/*
 * app_ins.H —— 惯导采集任务层（HiPNUC HI14 → g_App.Imu）
 *
 * 数据流：
 *   UART10 RX 中断 -> Bsp_Uart 环形缓冲 -> App_Ins_Poll()（1ms 任务）
 *     -> hi14 状态机 -> 单位换算（deg→rad, dps→rad/s, G→M/s²）-> g_App.Imu
 *
 * 与 STM32 工程 APP_Task/app_INSTask.cpp 的对应：
 *   STM32 把 DMA 块通过队列交给 INS 任务；HPM6750 侧 UART 用 FIFO 中断 +
 *   环形缓冲，语义等价，少一次拷贝。
 */
#ifndef APP_INS_H
#define APP_INS_H

#include <stdint.H>
#include <stdbool.H>

#include "bsp_uart.h"
#include "hi14.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 UART10（460800 8N1，RS232-A 座）并复位解析器 */
Bsp_Status_t App_Ins_Init(void);

/** 1ms 周期调用：排空串口、解析、刷新 g_App.Imu、判超时 */
void App_Ins_Poll(void);

/** 最近一帧原始数据（调试用，可能为 NULL 之前全 0） */
const Hi14_Data_t *App_Ins_Data(void);

/** 记录当前姿态为零点（shell: ins zero） */
void App_Ins_Zero(void);

bool     App_Ins_Online(void);
uint32_t App_Ins_Frames(void);
uint32_t App_Ins_Crc_Errors(void);
const Bsp_Uart_t *App_Ins_Uart(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_INS_H */
