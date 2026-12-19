#ifndef USER_APPLICATION_DEBUG_H
#define USER_APPLICATION_DEBUG_H

#define TASK_DEBUG_PERIOD_MS            (10U)

/** DebugTask 主循环。串口输出初始化与打印实现见 Log.h / Log.c。 */
void Task_DebugTask(void *argument);

#endif
