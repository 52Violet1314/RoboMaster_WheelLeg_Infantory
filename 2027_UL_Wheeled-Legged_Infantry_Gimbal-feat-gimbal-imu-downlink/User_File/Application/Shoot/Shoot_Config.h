#ifndef SHOOT_CONFIG_H
#define SHOOT_CONFIG_H

#include "../physical_units.h"
#include "board_can_config.h"
#include "dmmotor.h"

#include <cstdint>

// 发射机构与控制参数；总线归属由 BoardConfig 提供。
struct ShootPidConfig
{
    float kp;
    float ki;
    float kd;
    float integral_limit; // 积分项输出上限，与该环输出同单位。
    float output_limit; // 角度环为 rad/s；其余环按驱动级联契约配置。
};

struct ShootConfig
{
    float default_friction_speed_rad_s = 872.352408f; // 24V手册空载482rpm×3591/187，拆箱转子转速的90%，约8330rpm。
    float friction_ready_start_ratio = 0.80f; // 双轮达到目标速度80%后允许开始拨弹。
    float friction_ready_hold_ratio = 0.70f; // 已许可时允许负载降速，低于目标70%撤销许可。
    uint8_t gimbal_friction_left_id = 2U; // 正式上板左摩擦轮节点。
    uint8_t gimbal_friction_right_id = 4U; // 正式上板右摩擦轮节点。
    float default_rate_hz = 10.0f; // 连发未提供正射速时的备用弹数/s。
    float one_bullet_angle_rad = DegToRad(36.0f); // 拨弹盘输出轴每个弹位的机械角，用于事件和射速换算。
    float reverse_speed_rad_s = DegToRad(-360.0f); // 反转模式未提供非零速度时的备用角速度。
    float friction_gear_ratio = 1.0f; // 摩擦轮直驱，不使用 M3508 默认减速比 19。
    uint8_t friction_left_id = 3U; // 左摩擦轮 DJI 节点编号。
    uint8_t friction_right_id = 2U; // 右摩擦轮 DJI 节点编号，初始化中配置 reverse=true。
    uint8_t loader_id = 8U; // 拨弹电机 DJI 节点编号，必须与总线其他设备兼容。
    // 与已设置的3507电机端PMAX/VMAX/TMAX同步；上电仍保持ShootMode::OFF。
    bool dm_loader_control_enabled = true;
    uint8_t dm_loader_id = 0x02U;
    uint16_t dm_loader_feedback_id = BOARD_GIMBAL_LOADER_FEEDBACK_ID;
    bool dm_loader_reverse = false;
    Enum_DMMotor_Mode dm_loader_mode = Enum_DMMotor_Mode::SPEED;
    float dm_loader_position_max_rad = DegToRad(360.0f); // PMAX=2pi rad，协议正负量程。
    float dm_loader_velocity_max_rad_s = DegToRad(150.0f * 6.0f); // VMAX=150rpm。
    float dm_loader_torque_max_nm = 0.8f; // TMAX=0.8N·m。
    float dm_loader_speed_limit_rad_s = dm_loader_velocity_max_rad_s; // 应用速度目标不超过150rpm。
    float dm_loader_torque_limit_nm = dm_loader_torque_max_nm; // MIT发送转矩不超过0.8N·m。
    float dm_loader_one_bullet_angle_rad = DegToRad(120.0f);     // 输出轴一圈三发。
    float dm_loader_mit_kd = 0.0f;                               // MIT速度阻尼须经实机整定；0保持该模式禁止输出。
    ShootPidConfig friction_speed_pid{7.5f, 5.0f, 0.0f, 16000.0f, 16000.0f};
    ShootPidConfig loader_current_pid{1.0f, 50.0f, 0.0f, 12000.0f, 12000.0f};
    ShootPidConfig loader_speed_pid{7.5f, 20.0f, 0.0f, 12000.0f, 12000.0f};
    ShootPidConfig loader_angle_pid{10.0f, 0.0f, 0.0f,
                                    0.0f, DegToRad(360.0f)};
};

constexpr ShootConfig kShootConfig{};

#endif
