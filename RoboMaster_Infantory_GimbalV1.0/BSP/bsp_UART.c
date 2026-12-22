#include "bsp_UART.h"
#include "usart.h"

static uint8_t S_Uart10RxBuffer[BSP_UART10_RX_BUFFER_SIZE]
    __attribute__((aligned(32), section(".RAM_D2")));

static void StartReceiveInternal(void)
{
  SCB_InvalidateDCache_by_Addr((uint32_t *)S_Uart10RxBuffer,
                               sizeof(S_Uart10RxBuffer));
  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart10, S_Uart10RxBuffer,
                                     sizeof(S_Uart10RxBuffer));
  if (huart10.hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(huart10.hdmarx, DMA_IT_HT);
  }
}

void Bsp_UART10_Init(void)
{
  StartReceiveInternal();
}

void Bsp_UART10_StartReceive(void)
{
  StartReceiveInternal();
}

__attribute__((weak)) void Bsp_UART10_RxCallback(const uint8_t *Data,
                                                 uint16_t Length)
{
  (void)Data;
  (void)Length;
}

void Bsp_UART10_RxEvent(uint16_t Size)
{
  if (Size == 0U)
  {
    StartReceiveInternal();
    return;
  }
  if (Size > sizeof(S_Uart10RxBuffer))
  {
    Size = (uint16_t)sizeof(S_Uart10RxBuffer);
  }
  SCB_InvalidateDCache_by_Addr((uint32_t *)S_Uart10RxBuffer,
                               ((uint32_t)Size + 31U) & ~31U);
  Bsp_UART10_RxCallback(S_Uart10RxBuffer, Size);
  StartReceiveInternal();
}

void Bsp_UART10_ErrorRecover(void)
{
  SCB_InvalidateDCache_by_Addr((uint32_t *)S_Uart10RxBuffer,
                               sizeof(S_Uart10RxBuffer));
  StartReceiveInternal();
}
