#include "app_Task.hpp"
#include "app_INSTask.hpp"
#include "app_Remote_Task.hpp"
#include "ControlTask.hpp"
#include "app_DebugTask.hpp"
#include "app_Data_Task.hpp"
#include "app_debug.hpp"
#include "Referee_VTM.h"
#include "Remote.h"
#include "Can_Motor.h"
#include "Log.h"
#include "main.h"


TaskHandle_t InsTaskHandle = NULL;
TaskHandle_t RemoteTaskHandle = NULL;
TaskHandle_t CanTaskHandle = NULL;
TaskHandle_t GimbalControlTaskHandle = NULL;
TaskHandle_t DebugTaskHandle = NULL;

extern "C" {
QueueHandle_t HI14_RxQueueHandle = NULL;
QueueHandle_t IMU_ControlQueueHandle = NULL;
QueueHandle_t Mode_Remote_QueueHandle = NULL;
QueueHandle_t Mode_Referee_QueueHandle = NULL;
QueueHandle_t Referee_Data_QueueHandle = NULL;
QueueHandle_t Can_Motor_Rx_QueueHandle = NULL;
}

#define TASK_PRIORITY_DEBUG      (24U)
#define TASK_PRIORITY_CONTROL    (47U)
#define TASK_PRIORITY_REMOTE     (48U)
#define TASK_PRIORITY_CAN        (48U)
#define TASK_PRIORITY_INS        (49U)

#define TASK_STACK_DEBUG_WORDS   (2048U)
#define TASK_STACK_INS_WORDS     (1024U)
#define TASK_STACK_REMOTE_WORDS  (1024U)
#define TASK_STACK_CAN_WORDS     (512U)
#define TASK_STACK_CONTROL_WORDS (1536U)

static void CreateQueues(void)
{
    HI14_RxQueueHandle = xQueueCreate(2U, sizeof(Hi14_RxBlock_t));
    IMU_ControlQueueHandle = xQueueCreate(1U, sizeof(INS_ControlSnapshot_t));
    Mode_Remote_QueueHandle = xQueueCreate(1U, sizeof(Remote_Mode_Input_t));
    Mode_Referee_QueueHandle = xQueueCreate(1U, sizeof(Referee_VtmInput_t));
    Referee_Data_QueueHandle = xQueueCreate(10U, sizeof(Referee_Event_t));
    Can_Motor_Rx_QueueHandle = xQueueCreate(1U, sizeof(Can_Motor_Rx_Snapshot_t));

    if ((HI14_RxQueueHandle == NULL) || (IMU_ControlQueueHandle == NULL) ||
        (Mode_Remote_QueueHandle == NULL) || (Mode_Referee_QueueHandle == NULL) ||
        (Referee_Data_QueueHandle == NULL) || (Can_Motor_Rx_QueueHandle == NULL))
    {
        Log_PrintBlocking("FreeRTOS queue create failed\r\n");
        Error_Handler();
    }
}

static void CreateTasks(void)
{
    BaseType_t Result;
    Result = xTaskCreate(App_InstTask, "INS", TASK_STACK_INS_WORDS, NULL,
                         TASK_PRIORITY_INS, &InsTaskHandle);
    if (Result != pdPASS) Error_Handler();

    Result = xTaskCreate(App_RemoteTask, "Remote", TASK_STACK_REMOTE_WORDS, NULL,
                         TASK_PRIORITY_REMOTE, &RemoteTaskHandle);
    if (Result != pdPASS) Error_Handler();

    Result = xTaskCreate(App_CanTask, "Can", TASK_STACK_CAN_WORDS, NULL,
                         TASK_PRIORITY_CAN, &CanTaskHandle);
    if (Result != pdPASS) Error_Handler();

    Result = xTaskCreate(App_GimbalControlTask, "Control", TASK_STACK_CONTROL_WORDS, NULL,
                         TASK_PRIORITY_CONTROL, &GimbalControlTaskHandle);
    if (Result != pdPASS) Error_Handler();

    Result = xTaskCreate(App_DebugTask, "Debug", TASK_STACK_DEBUG_WORDS, NULL,
                         TASK_PRIORITY_DEBUG, &DebugTaskHandle);
    if (Result != pdPASS) Error_Handler();
}

extern "C" void Task_Init(void)
{
    CreateQueues();
    CreateTasks();
}
