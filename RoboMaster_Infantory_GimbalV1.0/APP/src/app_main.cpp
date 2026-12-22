#include "app_main.hpp"
#include "app_Task.hpp"
#include "app_debug.hpp"
#include "Log.h"
#include "bsp_UART.h"
#include "bsp_Interrupt.h"
#include "Referee_Regular.h"
#include "Referee_VTM.h"
#include "Remote.h"
#include "Can_Motor.h"

#include "FreeRTOS.h"
#include "task.h"

/* Strong callback: USART10 carries both the 2027 referee protocol and the
 * VTM 0x0302/0x0304 keyboard/mouse stream on the same physical link. */
extern "C" void Bsp_UART10_RxCallback(const uint8_t *Data, uint16_t Length)
{
    Referee_Regular_FeedBytes(Data, Length);
    Referee_VTM_FeedBytes(Data, Length);
}

extern "C" void app_main(void)
{
    Log_Init();
    DebugLogger::Instance().Init(
        static_cast<DebugMode>(APP_DEBUG_DEFAULT_MODE));
    DebugLogger::Instance().SetPeriod(APP_DEBUG_PERIOD_MS);

    Referee_Regular_Init();
    Referee_VTM_Init();
    Remote_Init();
    Bsp_UART10_Init();

    Task_Init();
    vTaskStartScheduler();
    for (;;)
    {
    }
}
