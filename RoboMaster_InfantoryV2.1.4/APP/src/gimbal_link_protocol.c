#include "gimbal_link_protocol.h"

#include <math.h>
#include <string.h>

static void EncodeRate(float rate, uint8_t data[2]) {
    const uint16_t encoded = (uint16_t)(int16_t)lroundf(rate * 1000.0f);
    data[0] = (uint8_t)encoded;
    data[1] = (uint8_t)(encoded >> 8);
}

static float DecodeRate(const uint8_t data[2]) {
    const int32_t raw = data[0] | ((int32_t)data[1] << 8);
    return (raw < 32768 ? raw : raw - 65536) * 0.001f;
}

static float DecodeFloat(const uint8_t data[4]) {
    const uint32_t bits = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                          ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

void GimbalLink_EncodeRemote(float yaw_rate, float pitch_rate, bool enabled, bool autoaim_requested,
                            uint8_t sequence, uint8_t data[8], bool friction_requested) {
    /* 失能或非法输入统一发送失能零速帧。 */
    enabled = enabled && isfinite(yaw_rate) && isfinite(pitch_rate) &&
              yaw_rate >= -32.768f && yaw_rate <= 32.767f &&
              pitch_rate >= -32.768f && pitch_rate <= 32.767f;
    data[0] = sequence;
    data[1] = enabled ? (autoaim_requested ? 0x1BU : 0x19U) : 0x18U;
    EncodeRate(enabled ? yaw_rate : 0.0f, data + 2);
    EncodeRate(enabled ? pitch_rate : 0.0f, data + 4);
    data[6] = enabled && friction_requested ? 1U : 0U;
    data[7] = 0U;
}

bool GimbalLink_DecodeYaw(const uint8_t data[8], GimbalYaw_Data_t *yaw) {
    const GimbalYaw_Data_t decoded = {DecodeFloat(data), DecodeFloat(data + 4)};
    if (!isfinite(decoded.yaw) || !isfinite(decoded.delta_yaw)) {
        return false;
    }
    *yaw = decoded;
    return true;
}

bool GimbalLink_DecodeChassis(const uint8_t data[8], GimbalChassisCommand_t *command) {
    if ((data[1] & 0xFCU) != 0x10U) {
        return false;
    }
    command->mode = data[1] & 0x03U;
    command->vx = DecodeRate(data + 2);
    command->vy = DecodeRate(data + 4);
    command->wz = DecodeRate(data + 6);
    return true;
}

bool GimbalLink_DecodeMouse(const uint8_t data[8], uint8_t *action) {
    if (data[1] != 0x1CU || data[2] > 2U ||
        (data[3] | data[4] | data[5] | data[6] | data[7]) != 0U) {
        return false;
    }
    *action = data[2];
    return true;
}
