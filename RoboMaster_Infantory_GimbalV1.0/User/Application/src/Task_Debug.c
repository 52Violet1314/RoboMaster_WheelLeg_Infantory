#include "Task.h"
#include "Debug.h"
#include "Log.h"
#include "Pid.h"
#include "cmsis_os2.h"

/* FireWater 临时曲线输出：
 * channels[0] = 当前模式下送入速度环的目标 Pitch 角速度(rad/s)
 * channels[1] = HI91 gyr[X] 的实际 Pitch 角速度(rad/s)
 * 仅只读 PID 诊断快照；打印实现统一放在 User/Bsp/src/Log.c。 */
void Task_DebugTask(void *argument)
{
  (void)argument;
  Log_Init();
  for (;;) {
    Pitch_Control_Diagnostic_t diagnostic;
    Pitch_Control_GetDiagnostic(&diagnostic);
    Log_DebugChannels(diagnostic.velocity_reference_rad_s,
                      diagnostic.measured_velocity_rad_s);
    osDelay(TASK_DEBUG_PERIOD_MS);
  }
}
