#include "Log.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "stm32h7xx_hal.h"
#include "usart.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace
{
SemaphoreHandle_t UartDmaDone = nullptr;
volatile uint8_t SConsoleReady = 0U;
volatile uint32_t SDropped = 0U;
/* DMA1 cannot reach DTCM, keep the double buffer in D2 SRAM. */
char UartDmaBuf[2][LOG_UART_TX_BUFFER_SIZE]
    __attribute__((aligned(32), section(".RAM_D2")));
uint8_t UartDmaBufIdx = 0U;

void LogGiveDmaDoneFromISR()
{
  if (UartDmaDone != nullptr)
  {
    BaseType_t HigherWoken = pdFALSE;
    xSemaphoreGiveFromISR(UartDmaDone, &HigherWoken);
    portYIELD_FROM_ISR(HigherWoken);
  }
}
} // namespace

extern "C" void Log_Init(void)
{
  if (UartDmaDone == nullptr)
  {
    UartDmaDone = xSemaphoreCreateBinary();
  }
  if (UartDmaDone != nullptr)
  {
    (void)xSemaphoreGive(UartDmaDone);
  }
  SConsoleReady = 1U;
  (void)setvbuf(stdout, nullptr, _IONBF, 0);
}

extern "C" int _write(int File, char *Ptr, int Len)
{
  (void)File;
  if ((SConsoleReady == 0U) || (Ptr == nullptr) || (Len <= 0))
  {
    return 0;
  }
  return (HAL_UART_Transmit(&huart1, (uint8_t *)Ptr, (uint16_t)Len,
                            10U) == HAL_OK) ? Len : 0;
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *Huart)
{
  if ((Huart != nullptr) && (Huart->Instance == USART1))
  {
    LogGiveDmaDoneFromISR();
  }
}

extern "C" int Log_TryPrint(const char *Data, uint16_t Len)
{
  if ((Data == nullptr) || (Len == 0U) || (Len >= LOG_UART_TX_BUFFER_SIZE) ||
      (UartDmaDone == nullptr) || (SConsoleReady == 0U))
  {
    SDropped++;
    return 0;
  }
  if (xSemaphoreTake(UartDmaDone, 0U) != pdTRUE)
  {
    SDropped++;
    return 0;
  }

  UartDmaBufIdx ^= 1U;
  char *Buf = UartDmaBuf[UartDmaBufIdx];
  memcpy(Buf, Data, Len);
  SCB_CleanDCache_by_Addr((uint32_t *)Buf,
                          (int32_t)((Len + 31U) & ~31U));
  if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)Buf, Len) != HAL_OK)
  {
    (void)xSemaphoreGive(UartDmaDone);
    SDropped++;
    return 0;
  }
  return 1;
}

extern "C" void Log_Print(const char *Fmt, ...)
{
  if ((Fmt == nullptr) || (SConsoleReady == 0U))
  {
    return;
  }
  char Buf[LOG_UART_TX_BUFFER_SIZE];
  va_list Args;
  va_start(Args, Fmt);
  int Len = vsnprintf(Buf, sizeof(Buf), Fmt, Args);
  va_end(Args);
  if (Len <= 0)
  {
    SDropped++;
    return;
  }
  if ((size_t)Len >= sizeof(Buf))
  {
    Len = (int)(sizeof(Buf) - 1U);
  }
  (void)Log_TryPrint(Buf, (uint16_t)Len);
}

extern "C" void Log_PrintBlocking(const char *Fmt, ...)
{
  if (Fmt == nullptr)
  {
    return;
  }
  char Buf[LOG_BLOCKING_BUFFER_SIZE];
  va_list Args;
  va_start(Args, Fmt);
  int Len = vsnprintf(Buf, sizeof(Buf), Fmt, Args);
  va_end(Args);
  if (Len <= 0)
  {
    return;
  }
  if ((size_t)Len >= sizeof(Buf))
  {
    Len = (int)(sizeof(Buf) - 1U);
  }
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)Buf, (uint16_t)Len,
                          pdMS_TO_TICKS(100U));
}

extern "C" uint32_t Log_GetDroppedCount(void)
{
  return SDropped;
}
