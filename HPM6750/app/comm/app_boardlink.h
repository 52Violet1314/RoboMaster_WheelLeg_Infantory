/*
 * app_boardlink.H —— 底盘 <-> 云台 板间 RS485 通信（10ms 双向）
 *
 * 物理层：UART1 + MAX3485（野火底板 J15），DE 由 PB20 控制，2 Mbps 8N1。
 * 协议：仓库根目录 Common/board_link_protocol.H（与 STM32 底盘/云台工程共用同一份，
 *       改协议只改那一个头文件，三块板一起重新编译）。
 *
 * 发送：BoardLink_ChassisState_t（姿态 / 腿长 / 轮速 / 目标速度 / 状态字）
 * 接收：BoardLink_GimbalState_t（云台姿态 / 目标 pitch）
 */
#ifndef APP_BOARDLINK_H
#define APP_BOARDLINK_H

#include <stdint.H>
#include <stdbool.H>

#include "bsp_uart.h"
#include "board_link_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

Bsp_Status_t App_Boardlink_Init(void);

/** 10ms 周期调用：收帧解析 + 发一帧底盘状态 */
void App_Boardlink_Step(void);

/** 主动立即发一帧（调试用） */
void App_Boardlink_Send_Now(void);

bool App_Boardlink_Online(void);

/** 最近一帧有效的云台状态（永不为 NULL） */
const BoardLink_GimbalState_t *App_Boardlink_Gimbal(void);

uint32_t App_Boardlink_Rx_Frames(void);
uint32_t App_Boardlink_Crc_Errors(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_BOARDLINK_H */
