#include "app_GimbalLink_Task.h"
#include "app_Task.hpp"
#include "bsp_fdcan.h"
#include "bsp_UART.h"

#include <cstdio>

#ifndef GIMBAL_LINK_REMOTE_DIAGNOSTICS
#define GIMBAL_LINK_REMOTE_DIAGNOSTICS 1
#endif

struct GimbalLink_RxSequence {
    TickType_t last_valid_tick;
    uint8_t last_sequence;
    bool initialized;
};

static bool GimbalLink_AcceptSequence(GimbalLink_RxSequence &state,
                                     uint8_t sequence, TickType_t now) {
    const uint8_t advance = static_cast<uint8_t>(sequence - state.last_sequence);
    const bool accepted = !state.initialized ||
                          now - state.last_valid_tick > pdMS_TO_TICKS(100) ||
                          (advance > 0U && advance < 128U);
    state.last_valid_tick = now;
    if (accepted) {
        state.initialized = true;
        state.last_sequence = sequence;
    }
    return accepted;
}

void GimbalLink_RxFromISR(uint32_t id, const uint8_t data[8]) {
    if (Gimbal_RxQueueHandle == NULL) {
        return;
    }
    /* 仅由 FDCAN3 ISR 更新，各类型保留各自最后一帧和接收时间。 */
    static Gimbal_ControlSnapshot_t snapshot = {};
    static GimbalLink_RxSequence chassis_sequence = {};
    static GimbalLink_RxSequence mouse_sequence = {};
    const TickType_t now = xTaskGetTickCountFromISR();

    if (id == GIMBAL_LINK_YAW_ID) {
        if (!GimbalLink_DecodeYaw(data, &snapshot.yaw)) {
            return;
        }
        snapshot.yaw_received_tick = now;
        snapshot.yaw_received = true;
    } else if (id == GIMBAL_LINK_COMMAND_ID) {
        GimbalChassisCommand_t command;
        uint8_t action;
        if (GimbalLink_DecodeChassis(data, &command) &&
            GimbalLink_AcceptSequence(chassis_sequence, data[0], now)) {
            snapshot.chassis = command;
            snapshot.chassis_received_tick = now;
            snapshot.chassis_received = true;
        } else if (GimbalLink_DecodeMouse(data, &action) &&
                   GimbalLink_AcceptSequence(mouse_sequence, data[0], now)) {
            snapshot.mouse_action = action;
            snapshot.mouse_received_tick = now;
            snapshot.mouse_received = true;
        } else {
            return;
        }
    } else {
        return;
    }
    BaseType_t higher_priority_task_woken = pdFALSE;
    xQueueOverwriteFromISR(Gimbal_RxQueueHandle, &snapshot, &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

void app_GimbalLink_Task(void *pvParameters) {
    (void)pvParameters;
    const TickType_t send_period = pdMS_TO_TICKS(10);
    TickType_t xLastWakeTime = xTaskGetTickCount();
    TickType_t last_send_tick = xLastWakeTime - send_period;
    Remote_ControlSnapshot_t remote = {};
    Gimbal_ControlSnapshot_t gimbal;
    uint8_t sequence = 0U;
#if GIMBAL_LINK_REMOTE_DIAGNOSTICS
    TickType_t last_print_tick = xLastWakeTime;
    bool remote_received = false;
#endif

    while (1) {
        if (Remote_GimbalQueueHandle != NULL) {
            const BaseType_t received = xQueueReceive(Remote_GimbalQueueHandle, &remote, 0);
#if GIMBAL_LINK_REMOTE_DIAGNOSTICS
            if (received == pdPASS) remote_received = true;
#else
            (void)received;
#endif
        }
        if ((Gimbal_RxQueueHandle != NULL) && (Gimbal_ControlQueueHandle != NULL) &&
            (xQueueReceive(Gimbal_RxQueueHandle, &gimbal, 0) == pdPASS)) {
            xQueueOverwrite(Gimbal_ControlQueueHandle, &gimbal);
        }

        const TickType_t now = xTaskGetTickCount();
        if (now - last_send_tick >= send_period) {
            last_send_tick = now;
            const bool enabled = remote_data_timeout_flag == 0U && remote.total_enable != 0U;
            uint8_t data[GIMBAL_LINK_FRAME_SIZE];
            /* 底盘遥控 yaw 与左转为正的 IMU 方向相反。Pitch 暂沿用摇杆符号。 */
            GimbalLink_EncodeRemote(-remote.target_yaw_vel, remote.target_gimbal_pitch_vel,
                                    enabled, remote.autoaim_requested != 0U, sequence, data,
                                    remote.autoaim_switch_position != 0U);
            const uint8_t send_result = fdcanx_send_data(&hfdcan3, GIMBAL_LINK_REMOTE_ID, data, sizeof(data));
            if (send_result == 0U) {
                ++sequence;
            }
#if GIMBAL_LINK_REMOTE_DIAGNOSTICS
            if (now - last_print_tick >= pdMS_TO_TICKS(500)) {
                last_print_tick = now;
                char line[192];
                const int length = std::snprintf(line, sizeof(line),
                    "REMOTE ch9_raw=%d ch9=%d pos=%u seen=%u timeout=%u total=%u vision=%u tx_result=%u data=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                    static_cast<int>(remote.autoaim_switch_channel) + 1024,
                    static_cast<int>(remote.autoaim_switch_channel),
                    static_cast<unsigned>(remote.autoaim_switch_position), remote_received ? 1U : 0U,
                    static_cast<unsigned>(remote_data_timeout_flag), enabled ? 1U : 0U,
                    remote.autoaim_requested != 0U ? 1U : 0U, static_cast<unsigned>(send_result),
                    static_cast<unsigned>(data[0]), static_cast<unsigned>(data[1]),
                    static_cast<unsigned>(data[2]), static_cast<unsigned>(data[3]),
                    static_cast<unsigned>(data[4]), static_cast<unsigned>(data[5]),
                    static_cast<unsigned>(data[6]), static_cast<unsigned>(data[7]));
                if (length > 0 && static_cast<size_t>(length) < sizeof(line)) {
                    (void)uart_try_print(line, static_cast<uint16_t>(length));
                }
            }
#endif
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
