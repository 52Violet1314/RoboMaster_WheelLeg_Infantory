#ifndef APP_TASK_HPP
#define APP_TASK_HPP

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "app_Data_Task.hpp"
#include "Hipnuv_hi14.h"

extern TaskHandle_t InsTaskHandle;
extern TaskHandle_t RemoteTaskHandle;
extern TaskHandle_t CanTaskHandle;
extern TaskHandle_t GimbalControlTaskHandle;
extern TaskHandle_t DebugTaskHandle;

#ifdef __cplusplus
extern "C" {
#endif

extern QueueHandle_t HI14_RxQueueHandle;
extern QueueHandle_t IMU_ControlQueueHandle;
extern QueueHandle_t Mode_Remote_QueueHandle;
extern QueueHandle_t Mode_Referee_QueueHandle;
extern QueueHandle_t Referee_Data_QueueHandle;
extern QueueHandle_t Can_Motor_Rx_QueueHandle;

void Task_Init(void);

#ifdef __cplusplus
}
#endif

#endif
