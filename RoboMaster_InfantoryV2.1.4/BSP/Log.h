#ifndef __BSP_LOG_H__
#define __BSP_LOG_H__

#include <stdbool.h>
#include <stdint.h>
#include "stm32h7xx_hal.h"
#include "app_Data_Task.hpp"

#define UART_BUFFER_SIZE 512
#define BLOCKING_PRINT_BUF_SIZE 256

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化串口日志（DMA 发送完成信号量 + stdio 串口输出）。 */
void Log_Init(void);

/* 非阻塞 DMA 日志：等待上一次发送完成后立即返回。 */
void uart_print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/* 调试数据非阻塞发送；忙时返回 0。 */
int uart_try_print(const char *data, uint16_t len);
/* 阻塞式轮询打印：适用于调度器启动前、临界区或断言失败后。 */
void uart_print_blocking(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* 诊断计数锁存；由 CalculateTask 写入，Log 打印函数读取。 */
void Log_DiagLatchFault(uint32_t bits);
void Log_DiagLatchTimeout(uint32_t mask);
void Log_DiagLatchDriver(uint32_t mask);
void Log_DiagNoteLqrRevoke(uint32_t reason);

/* 调试数据打印：实现统一放在 Log.cpp，任务文件只负责调用。 */
void Log_StepClimbDataPrint(const Classic_Data_t *data, bool lqr_enabled,
                            bool lqr_startup_qualified, bool motor_fault,
                            bool lqr_switch, bool ch6, bool stale, bool landing_soft,
                            uint32_t timeout_mask, uint32_t driver_mask);
void Log_StepClimbLegLengthTestDataPrint(const Classic_Data_t *data, float target_m);
void Log_StepClimbSwingTestDataPrint(const Classic_Data_t *data, float target_rad);
void Log_GroundDetectionDataPrint(const Classic_Data_t *data, bool active);
void Log_ControlHealthDataPrint(bool imu_snapshot_updated,
                                bool remote_snapshot_updated,
                                bool motor_snapshot_updated,
                                bool motor_feedback_fault,
                                bool hip_driver_fault,
                                const Motor_ControlSnapshot_t *motor_snapshot);
void Log_LegDataPrint(Classic_Data_t *pClassicData);
void Log_MotorDataPrint(Classic_Data_t *pClassicData);
void Log_ImuDataPrint(Classic_Data_t *pClassicData);
void Log_LegLengthPidDataPrint(Classic_Data_t *pClassicData);
void Log_LqrStateDataPrint(Classic_Data_t *pClassicData);
void Log_KalmanDataPrint(Classic_Data_t *pClassicData, float cal_dt);
void Log_StateDataPrint(Classic_Data_t *pClassicData);
void Log_GimbalLinkRemoteDiag(const Remote_ControlSnapshot_t *remote,
                              uint8_t remote_received, uint8_t enabled,
                              uint8_t vision, uint8_t send_result,
                              const uint8_t data[8]);

#ifdef __cplusplus
}
#endif

#endif
