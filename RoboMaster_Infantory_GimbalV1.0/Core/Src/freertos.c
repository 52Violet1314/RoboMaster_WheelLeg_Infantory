/* FreeRTOS SMP/static-allocation helpers.
 * All application tasks and queues are created in APP/APP_Task/src/app_Task.cpp.
 */
#include "FreeRTOS.h"
#include "task.h"

#if (configSUPPORT_STATIC_ALLOCATION == 1)
static StaticTask_t IdleTaskTcb;
static StackType_t IdleTaskStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **PpxIdleTaskTcbBuffer,
                                   StackType_t **PpxIdleTaskStackBuffer,
                                   uint32_t *PulIdleTaskStackSize)
{
  *PpxIdleTaskTcbBuffer = &IdleTaskTcb;
  *PpxIdleTaskStackBuffer = &IdleTaskStack[0];
  *PulIdleTaskStackSize = (uint32_t)configMINIMAL_STACK_SIZE;
}

#if (configUSE_TIMERS == 1)
static StaticTask_t TimerTaskTcb;
static StackType_t TimerTaskStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory(StaticTask_t **PpxTimerTaskTcbBuffer,
                                    StackType_t **PpxTimerTaskStackBuffer,
                                    uint32_t *PulTimerTaskStackSize)
{
  *PpxTimerTaskTcbBuffer = &TimerTaskTcb;
  *PpxTimerTaskStackBuffer = &TimerTaskStack[0];
  *PulTimerTaskStackSize = (uint32_t)configTIMER_TASK_STACK_DEPTH;
}
#endif
#endif
