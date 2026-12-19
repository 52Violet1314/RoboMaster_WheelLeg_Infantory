/*
 * App_Log.c —— 串口日志实现
 *
 * 逐行加锁：一把普通互斥量（不带优先级继承也可以，日志不会造成优先级反转死锁
 * 因为持锁时间上限就是一个 printf）。调度器启动前后都能用：未初始化锁时退化为
 * 直出。
 */
#include "app_log.h"

#include <stdarg.H>
#include <stdio.H>

#include "FreeRTOS.h"
#include "semphr.h"

static SemaphoreHandle_t s_Log_Mutex;

void App_Log_Init(void)
{
    if (s_Log_Mutex == NULL) {
        s_Log_Mutex = xSemaphoreCreateMutex();
    }
}

static void Log_Lock(void)
{
    if ((s_Log_Mutex != NULL) && (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)) {
        (void)xSemaphoreTake(s_Log_Mutex, portMAX_DELAY);
    }
}

static void Log_Unlock(void)
{
    if ((s_Log_Mutex != NULL) && (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)) {
        (void)xSemaphoreGive(s_Log_Mutex);
    }
}

void App_Log(const char *Tag, const char *fmt, ...)
{
    va_list Ap;

    Log_Lock();
    printf("[%s] ", (Tag != NULL) ? Tag : "?");
    va_start(Ap, fmt);
    vprintf(fmt, Ap);
    va_end(Ap);
    printf("\r\n");
    Log_Unlock();
}

void App_Log_Raw(const char *fmt, ...)
{
    va_list Ap;

    Log_Lock();
    va_start(Ap, fmt);
    vprintf(fmt, Ap);
    va_end(Ap);
    Log_Unlock();
}
