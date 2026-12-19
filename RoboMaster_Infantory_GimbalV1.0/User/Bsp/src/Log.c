#include "Log.h"
#include "usart.h"

#include <stdarg.h>
#include <stdio.h>

/* 强符号覆盖 Core/syscalls.c 的弱 _write。仅 Log_Init 后允许向 USART1
 * 输出，避免调度器启动早期的库输出意外占用调试串口。禁止从 ISR 调用 printf。 */
static volatile uint8_t s_log_console_ready;

int _write(int file, char *ptr, int len)
{
  (void)file;
  if ((s_log_console_ready == 0U) || (ptr == NULL) || (len <= 0)) return 0;
  return (HAL_UART_Transmit(&huart1, (uint8_t *)ptr, (uint16_t)len,
                            DEBUG_UART_TX_TIMEOUT_MS) == HAL_OK) ? len : 0;
}

void Log_Init(void)
{
  s_log_console_ready = 1U;
  /* 关闭 stdio 缓冲，printf 每次调用立即送往 USART1。浮点格式由链接选项
   * -Wl,-u,_printf_float 启用，不能只靠本文件的 _write 实现。 */
  (void)setvbuf(stdout, NULL, _IONBF, 0);
}

void Log_Printf(const char *fmt, ...)
{
  if ((s_log_console_ready == 0U) || (fmt == NULL)) return;
  va_list args;
  va_start(args, fmt);
  (void)vprintf(fmt, args);
  va_end(args);
}

void Log_DebugChannels(float velocity_reference_rad_s,
                       float measured_velocity_rad_s)
{
  Log_Printf("channels:%.6f,%.6f\r\n",
             (double)velocity_reference_rad_s,
             (double)measured_velocity_rad_s);
}
