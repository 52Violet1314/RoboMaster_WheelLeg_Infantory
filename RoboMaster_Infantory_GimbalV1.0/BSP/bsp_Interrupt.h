#ifndef BSP_INTERRUPT_H
#define BSP_INTERRUPT_H

#include <stdint.h>
#include "main.h"
#include "fdcan.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COMM_UART_FAULT_REMOTE  (1U << 1)
#define COMM_UART_FAULT_REFEREE (1U << 2)
#define COMM_UART_FAULT_HI14    (1U << 3)

typedef struct {
  uint32_t fifo0_callback_count;
  uint32_t fifo1_callback_count;
  uint32_t fifo0_read_entry_count;
  uint32_t fifo1_read_entry_count;
  uint32_t fifo0_message_count;
  uint32_t fifo1_message_count;
  uint32_t fifo0_unhandled_standard_count;
  uint32_t last_fifo0_unhandled_standard_id;
  uint32_t last_fifo0_unhandled_data_length;
  uint32_t fifo0_fill_level;
  uint32_t fifo1_fill_level;
  uint32_t tx_fifo_free_level;
  uint32_t tx_error_count;
  uint32_t rx_error_count;
  uint32_t error_logging_count;
  uint32_t last_error_code;
  uint32_t error_passive;
  uint32_t warning;
  uint32_t bus_off;
  uint32_t hal_error_code;
} Fdcan_Rx_Diagnostic_t;

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *Huart, uint16_t Size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *Huart);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *Hfdcan, uint32_t RxFifo0ITs);
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *Hfdcan, uint32_t RxFifo1ITs);

void Remote_Uart5_Start_Receive(void);
void Hi14_Uart7_Start_Receive(void);
void Communication_Uart_Service(void);
uint32_t Communication_UartGetRecoveryFlags(void);
void Fdcan_GetRxDiagnostic(Fdcan_Rx_Diagnostic_t *Diagnostic);

#ifdef __cplusplus
}
#endif

#endif
