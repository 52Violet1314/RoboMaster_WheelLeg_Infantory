/*
 * app_shell.H —— 调试命令行（共用 UART0 控制台）
 *
 * 控制台 TX 由 SDK 的 printf 负责（阻塞轮询），RX 由本模块的 UART0 中断接收，
 * 两者互不干扰。命令按行解析，支持常用调试：状态、电机、总线、腿、姿态、
 * 遥控、板间链路、任务栈水位。
 *
 * 用法：USB 线插核心板 USB2UART0 口，115200 8N1。
 */
#ifndef APP_SHELL_H
#define APP_SHELL_H

#include <stdbool.H>

#ifdef __cplusplus
extern "C" {
#endif

/** 打开 UART0 接收中断（在 board_init() 之后调用） */
void App_Shell_Init(void);

/** 5ms 周期调用：取字节、行编辑、执行命令 */
void App_Shell_Poll(void);

/** 打印 banner 与命令列表 */
void App_Shell_Print_Banner(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SHELL_H */
