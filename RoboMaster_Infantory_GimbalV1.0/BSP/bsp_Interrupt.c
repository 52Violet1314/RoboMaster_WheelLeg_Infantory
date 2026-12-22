#include "bsp_Interrupt.h"

#include <string.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "bsp_UART.h"
#include "usart.h"
#include "Remote.h"
#include "Can_Motor.h"
#include "Hipnuv_hi14.h"

extern QueueHandle_t HI14_RxQueueHandle;

extern void GimbalTransport_OnCanRxFromISR(uint32_t Id, const uint8_t *Data, uint8_t Length);
extern void GimbalTransport_OnCanErrorFromISR(void);

#define REMOTE_UART5_FRAME_SIZE 25U

static uint8_t S_RemoteUart5DmaRxBuffer[REMOTE_UART5_FRAME_SIZE]
    __attribute__((aligned(32), section(".RAM_D2")));

static volatile uint8_t S_RemoteUart5RestartPending = 0U;
static volatile uint8_t S_Hi14Uart7RestartPending = 0U;
static volatile uint32_t S_UartRecoveryFlags = 0U;

/* ---------------- USART10: Referee system / VTM keyboard ---------------- */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *Huart, uint16_t Size)
{
  if (Huart == NULL)
  {
    return;
  }
  if (Huart->Instance == USART10)
  {
    Bsp_UART10_RxEvent(Size);
    return;
  }
  if (Huart->Instance == UART5)
  {
    if (Size == 0U)
    {
      Remote_Uart5_Start_Receive();
      return;
    }
    if (Size > sizeof(S_RemoteUart5DmaRxBuffer))
    {
      Size = (uint16_t)sizeof(S_RemoteUart5DmaRxBuffer);
    }
    SCB_InvalidateDCache_by_Addr((uint32_t *)S_RemoteUart5DmaRxBuffer,
                                 ((uint32_t)Size + 31U) & ~31U);
    Remote_RxDmaEvent(S_RemoteUart5DmaRxBuffer, Size);
    Remote_Uart5_Start_Receive();
    return;
  }
  if (Huart->Instance == UART7)
  {
    if (Size == 0U)
    {
      Hi14_Uart7_Start_Receive();
      return;
    }
    if (Size > UART_RX_BUF_SIZE)
    {
      Size = UART_RX_BUF_SIZE;
    }
    SCB_InvalidateDCache_by_Addr((uint32_t *)hi14_dma_rx_buf,
                                 ((uint32_t)Size + 31U) & ~31U);
    if (HI14_RxQueueHandle != NULL)
    {
      static Hi14_RxBlock_t RxBlock;
      static Hi14_RxBlock_t DiscardedBlock;
      BaseType_t HigherPriorityTaskWoken = pdFALSE;
      RxBlock.length = Size;
      memcpy(RxBlock.data, hi14_dma_rx_buf, Size);
      if (xQueueSendFromISR(HI14_RxQueueHandle, &RxBlock,
                            &HigherPriorityTaskWoken) != pdPASS)
      {
        (void)xQueueReceiveFromISR(HI14_RxQueueHandle, &DiscardedBlock,
                                   &HigherPriorityTaskWoken);
        (void)xQueueSendFromISR(HI14_RxQueueHandle, &RxBlock,
                                &HigherPriorityTaskWoken);
      }
      portYIELD_FROM_ISR(HigherPriorityTaskWoken);
    }
    Hi14_Uart7_Start_Receive();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *Huart)
{
  if (Huart == NULL)
  {
    return;
  }
  if (Huart->Instance == USART10)
  {
    S_UartRecoveryFlags |= COMM_UART_FAULT_REFEREE;
    Bsp_UART10_ErrorRecover();
    S_UartRecoveryFlags &= ~COMM_UART_FAULT_REFEREE;
    return;
  }
  if (Huart->Instance == UART5)
  {
    S_UartRecoveryFlags |= COMM_UART_FAULT_REMOTE;
    Remote_Uart5_Start_Receive();
    return;
  }
  if (Huart->Instance == UART7)
  {
    S_UartRecoveryFlags |= COMM_UART_FAULT_HI14;
    Hi14_Uart7_Start_Receive();
  }
}

void Remote_Uart5_Start_Receive(void)
{
  const HAL_StatusTypeDef Status = HAL_UARTEx_ReceiveToIdle_DMA(
      &huart5, S_RemoteUart5DmaRxBuffer, sizeof(S_RemoteUart5DmaRxBuffer));
  if (huart5.hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
  }
  S_RemoteUart5RestartPending = (Status == HAL_OK) ? 0U : 1U;
  if (Status == HAL_OK)
  {
    S_UartRecoveryFlags &= ~COMM_UART_FAULT_REMOTE;
  }
  else
  {
    S_UartRecoveryFlags |= COMM_UART_FAULT_REMOTE;
  }
}

void Hi14_Uart7_Start_Receive(void)
{
  SCB_InvalidateDCache_by_Addr((uint32_t *)hi14_dma_rx_buf,
                               sizeof(hi14_dma_rx_buf));
  const HAL_StatusTypeDef Status = HAL_UARTEx_ReceiveToIdle_DMA(
      &huart7, hi14_dma_rx_buf, UART_RX_BUF_SIZE);
  if (huart7.hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(huart7.hdmarx, DMA_IT_HT);
  }
  S_Hi14Uart7RestartPending = (Status == HAL_OK) ? 0U : 1U;
  if (Status == HAL_OK)
  {
    S_UartRecoveryFlags &= ~COMM_UART_FAULT_HI14;
  }
  else
  {
    S_UartRecoveryFlags |= COMM_UART_FAULT_HI14;
  }
}

void Communication_Uart_Service(void)
{
  if ((S_RemoteUart5RestartPending != 0U))
  {
    Remote_Uart5_Start_Receive();
  }
  if ((S_Hi14Uart7RestartPending != 0U))
  {
    Hi14_Uart7_Start_Receive();
  }
}

uint32_t Communication_UartGetRecoveryFlags(void)
{
  return S_UartRecoveryFlags;
}


static volatile uint32_t S_FdcanFifo0CallbackCount;
static volatile uint32_t S_FdcanFifo1CallbackCount;
static volatile uint32_t S_FdcanFifo0ReadEntryCount;
static volatile uint32_t S_FdcanFifo1ReadEntryCount;
static volatile uint32_t S_FdcanFifo0MessageCount;
static volatile uint32_t S_FdcanFifo1MessageCount;
static volatile uint32_t S_FdcanFifo0UnhandledStandardCount;
static volatile uint32_t S_FdcanLastFifo0UnhandledStandardId;
static volatile uint32_t S_FdcanLastFifo0UnhandledDataLength;

/**
 * @brief 读取指定 FDCAN FIFO 中的全部待处理消息并分发解析。
 * @param hfdcan FDCAN 外设句柄。
 * @param fifo   FIFO0 或 FIFO1 标识。
 * @details 该函数运行在 FDCAN 中断回调上下文，只做快速取帧和数据更新，
 *          不执行 PID、阻塞等待或复杂业务逻辑。
 */
static void read_fifo(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
  FDCAN_RxHeaderTypeDef header;
  uint8_t data[8];
  if (fifo == FDCAN_RX_FIFO0) S_FdcanFifo0ReadEntryCount++;
  else if (fifo == FDCAN_RX_FIFO1) S_FdcanFifo1ReadEntryCount++;
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo) != 0U) {
    if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &header, data) != HAL_OK) break;
    if (fifo == FDCAN_RX_FIFO0) S_FdcanFifo0MessageCount++;
    else if (fifo == FDCAN_RX_FIFO1) S_FdcanFifo1MessageCount++;
    /* ISR 只识别标准反馈 ID 并投递轻量事件。三台电机的时间戳、超时判断、
     * 驱动器状态机和重使能全部由 CanTask 的 Can_Motor_Process() 统一处理。 */
    /* HAL 已经将 Message RAM 的 DLC 字段右移 16 位，DataLength 此时就是
     * DLC 值（经典 CAN 的 8 字节帧为 8），不能再右移，否则会错误变为 0。 */
    if (hfdcan == &hfdcan2) {
      if (header.IdType == FDCAN_STANDARD_ID && header.DataLength == FDCAN_DLC_BYTES_8)
        GimbalTransport_OnCanRxFromISR(header.Identifier, data, 8U);
      continue;
    }
    if (header.Identifier == DM_MOTOR_LEFT_FB_ID)
      Can_Motor_OnFeedbackFrame(DM_MOTOR_LEFT, data, (uint8_t)header.DataLength);
    else if (header.Identifier == DM_MOTOR_RIGHT_FB_ID)
      Can_Motor_OnFeedbackFrame(DM_MOTOR_RIGHT, data, (uint8_t)header.DataLength);
    else if (header.Identifier == DM_MOTOR_PITCH_FB_ID)
      Can_Motor_OnFeedbackFrame(DM_MOTOR_PITCH, data, (uint8_t)header.DataLength);
    else if (fifo == FDCAN_RX_FIFO0 && header.IdType == FDCAN_STANDARD_ID) {
      S_FdcanFifo0UnhandledStandardCount++;
      S_FdcanLastFifo0UnhandledStandardId = header.Identifier;
      S_FdcanLastFifo0UnhandledDataLength = header.DataLength;
    }
  }
}

/**
 * @brief FDCAN FIFO0 新消息 HAL 回调。
 * @param hfdcan    触发回调的 FDCAN 句柄。
 * @param RxFifo0ITs HAL 提供的 FIFO0 中断原因位。
 * @details FIFO0 接收两个摩擦轮反馈帧。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  (void)RxFifo0ITs;
  if (hfdcan == &hfdcan1) {
    S_FdcanFifo0CallbackCount++;
    read_fifo(hfdcan, FDCAN_RX_FIFO0);
  } else if (hfdcan == &hfdcan2) {
    read_fifo(hfdcan, FDCAN_RX_FIFO0);
  }
}

/**
 * @brief FDCAN FIFO1 新消息 HAL 回调。
 * @param hfdcan    触发回调的 FDCAN 句柄。
 * @param RxFifo1ITs HAL 提供的 FIFO1 中断原因位。
 * @details FIFO1 接收 Pitch 的反馈帧。
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  (void)RxFifo1ITs;
  if (hfdcan == &hfdcan1) {
    S_FdcanFifo1CallbackCount++;
    read_fifo(hfdcan, FDCAN_RX_FIFO1);
  }
}

void Fdcan_GetRxDiagnostic(Fdcan_Rx_Diagnostic_t *diagnostic)
{
  FDCAN_ProtocolStatusTypeDef protocol_status = {0};
  FDCAN_ErrorCountersTypeDef error_counters = {0};
  /* 临时调试读取：只复制 ISR 计数，绝不影响 FIFO、解析或电机控制。 */
  if (diagnostic == NULL) return;
  /* Cortex-M7 对齐的 32 位读写是原子的；统计值允许与 ISR 同时更新。 */
  diagnostic->fifo0_callback_count = S_FdcanFifo0CallbackCount;
  diagnostic->fifo1_callback_count = S_FdcanFifo1CallbackCount;
  diagnostic->fifo0_read_entry_count = S_FdcanFifo0ReadEntryCount;
  diagnostic->fifo1_read_entry_count = S_FdcanFifo1ReadEntryCount;
  diagnostic->fifo0_message_count = S_FdcanFifo0MessageCount;
  diagnostic->fifo1_message_count = S_FdcanFifo1MessageCount;
  diagnostic->fifo0_unhandled_standard_count = S_FdcanFifo0UnhandledStandardCount;
  diagnostic->last_fifo0_unhandled_standard_id = S_FdcanLastFifo0UnhandledStandardId;
  diagnostic->last_fifo0_unhandled_data_length = S_FdcanLastFifo0UnhandledDataLength;
  diagnostic->fifo0_fill_level = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0);
  diagnostic->fifo1_fill_level = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1);
  diagnostic->tx_fifo_free_level = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);
  diagnostic->hal_error_code = hfdcan1.ErrorCode;
  if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &protocol_status) == HAL_OK) {
    diagnostic->last_error_code = protocol_status.LastErrorCode;
    diagnostic->error_passive = protocol_status.ErrorPassive;
    diagnostic->warning = protocol_status.Warning;
    diagnostic->bus_off = protocol_status.BusOff;
  }
  if (HAL_FDCAN_GetErrorCounters(&hfdcan1, &error_counters) == HAL_OK) {
    diagnostic->tx_error_count = error_counters.TxErrorCnt;
    diagnostic->rx_error_count = error_counters.RxErrorCnt;
    diagnostic->error_logging_count = error_counters.ErrorLogging;
  }
}

/** 仅 Bus-Off 请求恢复；普通帧错误不停止、不重启 FDCAN。 */
void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
  FDCAN_ProtocolStatusTypeDef protocol_status;
  if (hfdcan == &hfdcan2) {
    if (HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status) == HAL_OK &&
        protocol_status.BusOff != 0U)
      GimbalTransport_OnCanErrorFromISR();
    return;
  }
  if (hfdcan != &hfdcan1) return;
  if (HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status) == HAL_OK &&
      protocol_status.BusOff != 0U)
    Can_Motor_RequestBusOffRecovery(hfdcan);
}
