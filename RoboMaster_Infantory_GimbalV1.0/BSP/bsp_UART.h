#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_UART10_RX_BUFFER_SIZE 128U

/** USART10 referee system link (115200 8N1, DMA receive-to-idle). */
void Bsp_UART10_Init(void);
void Bsp_UART10_StartReceive(void);
void Bsp_UART10_RxEvent(uint16_t Size);
void Bsp_UART10_ErrorRecover(void);

/** Weak callback overridden by APP (Referee_Regular + VTM keyboard parser). */
void Bsp_UART10_RxCallback(const uint8_t *Data, uint16_t Length);

#ifdef __cplusplus
}
#endif

#endif
