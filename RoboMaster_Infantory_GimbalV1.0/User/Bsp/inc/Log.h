#ifndef USER_BSP_LOG_H
#define USER_BSP_LOG_H

#include <stdint.h>

#define DEBUG_UART_TX_TIMEOUT_MS 100U

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化调试串口输出（USART1）并关闭 stdio 缓冲；DebugTask 启动时调用一次。 */
void Log_Init(void);

/** 串口格式化输出；未初始化或 ISR 中禁止调用。 */
void Log_Printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** FireWater 曲线输出：目标与实测 Pitch 角速度（rad/s）。 */
void Log_DebugChannels(float velocity_reference_rad_s,
                       float measured_velocity_rad_s);

#ifdef __cplusplus
}
#endif

#endif
