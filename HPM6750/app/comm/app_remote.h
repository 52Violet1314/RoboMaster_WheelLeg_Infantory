/*
 * app_remote.H —— 遥控接收（SBUS）
 *
 * 通道映射沿用 STM32 工程 APP_Task/app_Remote_Task.cpp：
 *   CH0  右手 X     -> 底盘转向角速度（±4.0 rad/s）
 *   CH1  右手 Y     -> 底盘前进速度（±4.0 M/s，叠加 0.24 M 转向耦合）
 *   CH3  左摇杆 X   -> 云台 yaw 角速度（本工程只转发，不驱动）
 *   CH4  拨杆       -> 拨弹（本工程只转发）
 *   CH5  旋钮       -> 目标腿长（140~380 mm 标尺）
 *   CH9  三档开关下 -> 紧急停车
 */
#ifndef APP_REMOTE_H
#define APP_REMOTE_H

#include <stdint.H>
#include <stdbool.H>

#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

Bsp_Status_t App_Remote_Init(void);

/** 1ms 周期调用：解析帧、刷新 g_App.Remote / g_App.Target、判超时 */
void App_Remote_Poll(void);

bool App_Remote_Online(void);

/** 原始 16 通道（已减 1024，范围 ±1024） */
const int16_t *App_Remote_Channels(void);

/** 把当前摇杆位置记为中位（shell: Remote cal） */
void App_Remote_Calibrate(void);

uint32_t App_Remote_Frames(void);
uint32_t App_Remote_Errors(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_REMOTE_H */
