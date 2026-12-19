#include "ControlTask.hpp"
#include "CalculateTask.hpp"
#include "FreeRTOS.h"
#include "SBUS.h"
#include "WS2812.h"
#include "app_Task.hpp"
#include "app_main.hpp"
#include "app_motor.h"
#include "bsp_UART.h"
#include "bsp_fdcan.h"
#include "fdcan.h"
#include "main.h"
#include "queue.h"
#include "stm32h7xx_hal_tim.h"
#include "task.h"
#include "tim.h"
#include "usart.h"
#include <cstddef>

namespace {

class MotorControlTaskController {
public:
    explicit MotorControlTaskController(Classic_Data_t *data) : data_(data) {}
    void Run();

private:
    static void SendZeroOutput();
    static void SendActiveOutput(const Classic_Data_t &data);

    /* LQR 的前两路输入实际是轮端力矩 Twl/Twr (N·m)，Fw_L/R 沿用旧字段名。
     * 当前机械标定：wheel_speed = motor_speed * 19.2 / 15.76；理想传动下
     * motor_torque = wheel_torque * 19.2 / 15.76。轮径只用于速度换算，不参与这里。 */
    static constexpr float kWheelTorqueToMotorTorque = 19.2f / 15.76f;

    Classic_Data_t *data_;
    TickType_t x_last_wake_time_ = 0;
};

void MotorControlTaskController::SendZeroOutput() {
    DM_Motor_MIT_Control(&DM_8009P1, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    DM_Motor_MIT_Control(&DM_8009P2, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    DM_Motor_MIT_Control(&DM_8009P4, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    DM_Motor_MIT_Control(&DM_8009P3, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    DM_Motor_MIT_Control(&DM_3519L, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    DM_Motor_MIT_Control(&DM_3519R, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    DM_Motor_Speed_Control(&DM_3507, 0.0f);
}

void MotorControlTaskController::SendActiveOutput(const Classic_Data_t &data) {
    DM_Motor_MIT_Control(&DM_8009P1, 0.0f, 0.0f, 0.0f, 0.0f, data.Contronller_Data.T1_L);
    DM_Motor_MIT_Control(&DM_8009P2, 0.0f, 0.0f, 0.0f, 0.0f, data.Contronller_Data.T2_L);
    DM_Motor_MIT_Control(&DM_8009P4, 0.0f, 0.0f, 0.0f, 0.0f, -data.Contronller_Data.T1_R);
    DM_Motor_MIT_Control(&DM_8009P3, 0.0f, 0.0f, 0.0f, 0.0f, -data.Contronller_Data.T2_R);
    DM_Motor_MIT_Control(
        &DM_3519L, 0.0f, 0.0f, 0.0f, 0.0f,
        data.Contronller_Data.Fw_L * kWheelTorqueToMotorTorque);
    DM_Motor_MIT_Control(
        &DM_3519R, 0.0f, 0.0f, 0.0f, 0.0f,
        -(data.Contronller_Data.Fw_R * kWheelTorqueToMotorTorque));
    DM_Motor_Speed_Control(&DM_3507, data.Contronller_Data.Feeder_Speed_Command_Rad_S);
}

void MotorControlTaskController::Run() {
    x_last_wake_time_ = xTaskGetTickCount();
    while (1) {
        xEventGroupWaitBits(ControlEventGroup, Calculate_OK_BIT, pdTRUE, pdTRUE, portMAX_DELAY);
        if (dm_motor_recovery_active != 0U) {
            DM_Motor_Speed_Control(&DM_3507, 0.0f);
            vTaskDelayUntil(&x_last_wake_time_, pdMS_TO_TICKS(1));
            continue;
        }
        if (data_->Contronller_Data.total_enable == 0U) {
            SendZeroOutput();
        } else {
            SendActiveOutput(*data_);
        }
        vTaskDelayUntil(&x_last_wake_time_, pdMS_TO_TICKS(1));
    }
}

} // namespace

void MotorControlTask(void *pvParameters) {
    MotorControlTaskController controller(static_cast<Classic_Data_t *>(pvParameters));
    controller.Run();
}
