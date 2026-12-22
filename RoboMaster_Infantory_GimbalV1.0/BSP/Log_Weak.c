#include "Log.h"

/* Weak defaults so modules and host tests can link without a UART console. */
__attribute__((weak)) void Log_Init(void) {}
__attribute__((weak)) int Log_TryPrint(const char *Data, uint16_t Len)
{
  (void)Data;
  (void)Len;
  return 0;
}
__attribute__((weak)) void Log_Print(const char *Fmt, ...) { (void)Fmt; }
__attribute__((weak)) void Log_PrintBlocking(const char *Fmt, ...) { (void)Fmt; }
__attribute__((weak)) uint32_t Log_GetDroppedCount(void) { return 0U; }
