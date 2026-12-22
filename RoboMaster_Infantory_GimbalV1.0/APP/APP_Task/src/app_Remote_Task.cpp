#include "app_Remote_Task.hpp"
#include "app_input.hpp"
#include "FreeRTOS.h"
#include "task.h"

void App_RemoteTask(void *Argument)
{
    (void)Argument;
    TickType_t LastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        GInputService.Update();
        vTaskDelayUntil(&LastWakeTime, pdMS_TO_TICKS(1U));
    }
}
