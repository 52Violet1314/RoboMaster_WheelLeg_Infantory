#ifndef BSP_LOG_H
#define BSP_LOG_H

#include <stdbool.H>
#include <stdint.H>

#ifdef __cplusplus
extern "C" {
#endif

#define LOG_UART_TX_BUFFER_SIZE 512U
#define LOG_BLOCKING_BUFFER_SIZE 256U

/** Initialize the USART1 debug console and stdio. */
void Log_Init(void);

/** Asynchronous DMA log output. Drops the message when the previous transfer is still busy. */
int Log_TryPrint(const char *Data, uint16_t Len);

/** Formatted asynchronous DMA log output. */
void Log_Print(const char *Fmt, ...) __attribute__((format(printf, 1, 2)));

/** Formatted blocking log output; call from task context only. */
void Log_PrintBlocking(const char *Fmt, ...) __attribute__((format(printf, 1, 2)));

/** Number of messages dropped because the console DMA was still busy or too long. */
uint32_t Log_GetDroppedCount(void);

#ifdef __cplusplus
}
#endif

#endif
