#ifndef GIMBAL_LINK_PROTOCOL_H
#define GIMBAL_LINK_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define GIMBAL_LINK_REMOTE_ID 0x80U
#define GIMBAL_LINK_COMMAND_ID 0x81U
#define GIMBAL_LINK_YAW_ID 0x82U
#define GIMBAL_LINK_FRAME_SIZE 8U

typedef struct {
    float yaw;        /* rad，云台相对底盘角度，左转为正 */
    float delta_yaw;  /* rad/s，云台 IMU Z 轴角速度 */
} GimbalYaw_Data_t;

typedef struct {
    float vx;
    float vy;
    float wz;
    uint8_t mode;
} GimbalChassisCommand_t;

#ifdef __cplusplus
extern "C" {
#endif

/* CH9总使能、CH8视觉请求；通道编号沿用零基Channel下标。
 * 字节1为0x18加bit0使能、bit1视觉请求；失能时清请求与两轴速度。 */
void GimbalLink_EncodeRemote(float yaw_rate, float pitch_rate, bool enabled, bool autoaim_requested,
                            uint8_t sequence, uint8_t data[8]);
bool GimbalLink_DecodeYaw(const uint8_t data[8], GimbalYaw_Data_t *yaw);
bool GimbalLink_DecodeChassis(const uint8_t data[8], GimbalChassisCommand_t *command);
bool GimbalLink_DecodeMouse(const uint8_t data[8], uint8_t *action);

#ifdef __cplusplus
}
#endif
#endif
