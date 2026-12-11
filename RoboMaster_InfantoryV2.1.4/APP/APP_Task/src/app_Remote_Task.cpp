#include "app_Remote_Task.hpp"
#include "app_Data_Task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_UART.h"
#include <cstdint>

static int16_t Remote_ApplyStickDeadzone(int16_t channel) {
    return (channel > 5 || channel < -5) ? channel : 0;
}

static uint8_t Remote_ThreePositionSwitch(int16_t channel) {
    // SBUS解析后已减1024；以中点两侧400计数区分三个档位。
    if (channel < -400) return 0U;
    if (channel > 400) return 2U;
    return 1U;
}

static void Remote_ParseControlSnapshot(Remote_ControlSnapshot_t *snapshot,
                                        const SBUS_Data_t *sbus) {
    constexpr float kRemoteChannelFullScale = 783.0f;
    constexpr float kCommandFullScale = 4.0f;
    /* 新减速比下 3519 额定轮端转速对应约 2.92 m/s；2.5 m/s 留有持续
     * 输出余量，同时仍允许遥控满杆获得足够的行驶速度。 */
    constexpr float kLongitudinalVelocityFullScaleMps = 2.5f;

    snapshot->target_yaw_vel =
            Remote_ApplyStickDeadzone(sbus->Channel[0]) /
            kRemoteChannelFullScale * kCommandFullScale;
    snapshot->target_gimbal_pitch_vel =
            Remote_ApplyStickDeadzone(sbus->Channel[1]) /
            kRemoteChannelFullScale * kCommandFullScale;
    snapshot->target_x_vel =
            Remote_ApplyStickDeadzone(sbus->Channel[2]) /
            kRemoteChannelFullScale * kLongitudinalVelocityFullScaleMps;
    snapshot->target_y_vel =
            Remote_ApplyStickDeadzone(sbus->Channel[3]) /
            kRemoteChannelFullScale * kCommandFullScale;
    snapshot->target_gyro_speed =
            Remote_ApplyStickDeadzone(sbus->Channel[4]) /
            kRemoteChannelFullScale * kCommandFullScale;
    snapshot->leg_length_channel = sbus->Channel[5];
    snapshot->step_climb_enable = (sbus->Channel[6] >= 100) ? 1U : 0U;
    snapshot->lqr_enable = (sbus->Channel[7] > 100) ? 1U : 0U;
    snapshot->gyro_mode_enable = (sbus->Channel[8] > 100) ? 1U : 0U;
    snapshot->total_enable = (sbus->Channel[9] >= 100) ? 1U : 0U;
    snapshot->autoaim_switch_channel = sbus->Channel[8];
    snapshot->autoaim_switch_position = Remote_ThreePositionSwitch(sbus->Channel[8]);
    snapshot->autoaim_requested = snapshot->autoaim_switch_position == 2U ? 1U : 0U;
}

void app_Remote_Task(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    Remote_ControlSnapshot_t remote_snapshot = {};
    (void)pvParameters;
    while (1) {
        /* 本任务周期性取出 UART 环形缓冲中的完整 SBUS 帧；无新帧时保留
         * 上一次有效遥控数据。 */
        bool remote_updated = false;
        while (SBUS_Frame_Parse_From_Buffer(&sbus_ring_buffer, &SBUS_Data) != 0U) {
            remote_updated = true;
        }
        /* 此任务将 SBUS 帧解包成四摇杆、两旋钮、四开关的成品命令快照；
         * CalculateTask 只消费快照并决定这些指令是否接入实际控制。 */
        if (remote_updated) {
            Remote_ParseControlSnapshot(&remote_snapshot, &SBUS_Data);
            if ((Remote_ControlQueueHandle != NULL) &&
                (xQueueOverwrite(Remote_ControlQueueHandle, &remote_snapshot) == pdPASS)) {
                DataTimeout_MarkRemoteValid();
            }
            if (Remote_GimbalQueueHandle != NULL) {
                xQueueOverwrite(Remote_GimbalQueueHandle, &remote_snapshot);
            }
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
