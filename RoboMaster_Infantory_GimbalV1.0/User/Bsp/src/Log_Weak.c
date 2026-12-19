#include "Log.h"

/* 弱默认实现：不链接 Log.c 时仍可编译，打印退化为空操作。
 * STM32 工程链接 Log.c 后，其中的强符号会覆盖这里的定义。 */

__attribute__((weak)) void Log_Init(void) {}
__attribute__((weak)) void Log_Printf(const char *fmt, ...) { (void)fmt; }
__attribute__((weak)) void Log_DebugChannels(float velocity_reference_rad_s,
                                             float measured_velocity_rad_s)
{
  (void)velocity_reference_rad_s;
  (void)measured_velocity_rad_s;
}
