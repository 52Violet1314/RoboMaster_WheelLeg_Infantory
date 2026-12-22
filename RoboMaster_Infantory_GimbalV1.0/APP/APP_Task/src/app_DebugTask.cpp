#include "app_DebugTask.hpp"
#include "app_debug.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

extern "C" { volatile uint32_t GDebugModeRequest = 0xFFFFFFFFU; }

void App_DebugTask(void *Argument)
{
    (void)Argument;
    for (;;)
    {
        const uint32_t Requested = GDebugModeRequest;
        if (Requested <= static_cast<uint32_t>(DebugMode::FireWater))
        {
            if (Requested != static_cast<uint32_t>(DebugLogger::Instance().Mode()))
            {
                DebugLogger::Instance().SetMode(static_cast<DebugMode>(Requested));
            }
        }
        DebugSnapshot Snapshot{};
        if (DebugSnapshot_Read(Snapshot))
        {
            DebugLogger::Instance().Run(HAL_GetTick(), Snapshot);
        }
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
}
