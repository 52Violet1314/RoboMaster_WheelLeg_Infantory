#include "CalculateTask.hpp"
#include "ControlTask.hpp"
#include "app_INSTask.hpp"
#include "FreeRTOS.h"
#include "POWER.h"
#include "Power.h"
#include "SBUS.h"
#include "WS2812.h"
#include "app_Task.hpp"
#include "app_Data_Task.hpp"
#include "app_leg_angle_target.hpp"
#include "app_leg_gravity_compensation.hpp"
#include "app_motor.h"
#include "arm_math.h"
#include "bsp_UART.h"
#include "event_groups.h"
#include "fdcan.h"
#include "main.h"
#include "math.h"
#include "queue.h"
#include "stm32h7xx_hal_tim.h"
#include "task.h"
#include "tim.h"
#include "usart.h"
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <stdint.h>
#include <type_traits>
#include "wheel_kalman_fliter.h"
#include "Ground_clearance_detection.h"
#include "app_K_value.hpp"
#include "app_vmc.hpp"
#include "app_leg_control.hpp"
#include "app_lqr_startup.hpp"
#include "app_startup_swing.hpp"
#include "app_step_climb_demo.hpp"
#include "app_stand_state.hpp"
#include "app_chassis_position_hold.hpp"
#include "app_chassis_yaw_state.hpp"

// 定义参考值（根据实际需求调整）
float theta_ref = 0.0f; // 期望整体角度
float d_theta_ref = 0.0f; // 期望整体角速度
float d_theta_L_ref = 0.0f; // 期望左腿角速度
float d_theta_R_ref = 0.0f; // 期望右腿角速度
float theta_L_ref = 0.0f; // 由左右各自腿长目标表实时更新，默认 0 rad
float theta_R_ref = 0.0f; // 由左右各自腿长目标表实时更新，默认 0 rad

static constexpr float kStateDerivativeFilterAlpha = 0.2f;


/* 仅限制速度绝对值增大的过程；减小绝对速度（含回零）立即进入 LQR 制动。
 * 换向时先直接减速到零，再从零按相同加速度限制建立反向速度。 */
static constexpr bool kRemoteXVelocityAccelLimitEnabled = true;
static constexpr float kRemoteXVelocityAccelLimitMps2 = 1.0f;

float angle_to_rad(float degrees);

void LEG_Data_Print(Classic_Data_t *pClassicData);

void Motor_Data_Print(Classic_Data_t *pClassicData);

void IMU_Data_Print(Classic_Data_t *pClassicData);
static void GroundDetection_Data_Print(const Classic_Data_t *data, bool active);

void State_Data_Print(Classic_Data_t *pClassicData);

/* 健康诊断：放在安全早退之前，只打印状态，不参与放行或输出决策。 */
static void ControlHealth_Data_Print(bool imu_snapshot_updated,
                                     bool remote_snapshot_updated,
                                     bool motor_snapshot_updated,
                                     bool motor_feedback_fault,
                                     bool hip_driver_fault,
                                     const Motor_ControlSnapshot_t &motor_snapshot);

/* VMC 正运动学输出的车身系虚拟腿角（后摆正）与 IMU pitch（低头正）
 * 合成为 LQR 使用的地面系腿状态（前摆正、后摆负）。 */
static void VMC_ConvertLegFeedbackToWorldState(Classic_Data_t *data,
                                                float cal_dt);

static float Chassis_RateLimitRemoteXVelocity(float requested_velocity_m_s,
                                               float previous_velocity_m_s,
                                               float dt_s) {
    if (!isfinite(requested_velocity_m_s) ||
        !isfinite(previous_velocity_m_s) || !isfinite(dt_s) || dt_s <= 0.0f) {
        return 0.0f;
    }

    const float max_step_m_s = kRemoteXVelocityAccelLimitMps2 * dt_s;
    const float requested_speed_m_s = fabsf(requested_velocity_m_s);
    const float previous_speed_m_s = fabsf(previous_velocity_m_s);
    const bool reversing =
            (requested_velocity_m_s * previous_velocity_m_s) < 0.0f;

    /* 换向包含“无斜率限制地减速到零”和“从零受限加速”两个阶段。 */
    if (reversing) {
        const float limited_speed_m_s = fminf(requested_speed_m_s, max_step_m_s);
        return copysignf(limited_speed_m_s, requested_velocity_m_s);
    }

    /* 绝对速度减小不限制，保证松杆和主动减速的响应。 */
    if (requested_speed_m_s <= previous_speed_m_s) {
        return requested_velocity_m_s;
    }

    const float limited_speed_m_s =
            fminf(requested_speed_m_s, previous_speed_m_s + max_step_m_s);
    return copysignf(limited_speed_m_s, requested_velocity_m_s);
}

/* FireWater CSV：目标L0、左L0、右L0、左误差、右误差、左F0、右F0。 */
void LegLengthPID_Data_Print(Classic_Data_t *pClassicData);

/* FireWater CSV：LQR 十维误差 + 双轮转速原始反馈 + 双 Fw 输出 + KF 速度对比，共 16 列：
 * X, dX, yaw, dyaw, thetaL, dthetaL, thetaR, dthetaR, -pitch, -dpitch,
 * wheelVEL_L/R(轮轴rad/s原始), Fw_L/R(N), zV_avg, vKF_avg。
 * 末两列依次为 KF 实际速度观测和后验速度，用于同 dX 误差对比。 */
void LQR_State_Data_Print(Classic_Data_t *pClassicData);

/* FireWater CSV，专门检查 KF 输入、输出与进入 K 的纵向两列，顺序见函数实现。 */
void Kalman_Data_Print(Classic_Data_t *pClassicData, float cal_dt);

typedef struct {
    bool motor_feedback_fault;
    bool hip_driver_fault;
} MotorFeedbackHealth_t;

/* 初始化六台底盘电机和拨弹 3507，并按原有启动顺序发送安全零指令。 */
static void ChassisMotors_InitAndSendZero(void) {
    DM_Motor_Init(&DM_8009P1, DM_MOTOR_MODEL_8009, 0x051, DM_MOTOR_MODE_MIT, &hfdcan1);
    DM_Motor_Init(&DM_8009P2, DM_MOTOR_MODEL_8009, 0x052, DM_MOTOR_MODE_MIT, &hfdcan1);
    DM_Motor_Init(&DM_8009P3, DM_MOTOR_MODEL_8009, 0x053, DM_MOTOR_MODE_MIT, &hfdcan1);
    DM_Motor_Init(&DM_8009P4, DM_MOTOR_MODEL_8009, 0x054, DM_MOTOR_MODE_MIT, &hfdcan1);
    DM_Motor_Init(&DM_3519L, DM_MOTOR_MODEL_3519, 0x055, DM_MOTOR_MODE_MIT, &hfdcan2);
    DM_Motor_Init(&DM_3519R, DM_MOTOR_MODEL_3519, 0x056, DM_MOTOR_MODE_MIT, &hfdcan2);
    DM_Motor_Init(&DM_3507, DM_MOTOR_MODEL_3507, 0x057, DM_MOTOR_MODE_SPEED, &hfdcan2);

    DM_Motor_MIT_Control(&DM_8009P1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_MIT_Control(&DM_8009P2, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_MIT_Control(&DM_8009P4, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_MIT_Control(&DM_8009P3, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_MIT_Control(&DM_3519L, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_MIT_Control(&DM_3519R, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_Speed_Control(&DM_3507, 0.0f);
}

/* 电机故障恢复的单个阶段：发送零扭矩或发送使能。 */
static void ChassisMotors_RecoveryStep(uint32_t i) {
    static DM_Motor_t *const motors[] = {
        &DM_8009P1, &DM_8009P2, &DM_8009P3, &DM_8009P4,
        &DM_3519L, &DM_3519R,
    };
    /* 正常模式只恢复四关节和两轮毂；3507/4310属于独立上装。 */
    uint32_t monitored_count = 6U;
#if DM_FOUR_HIP_COMMISSIONING_BYPASS
    /* 四髋接线调试只触及已接的 P1~P4，绝不向未接电机反复广播使能。 */
    monitored_count = 4U;
#endif
    if (i < monitored_count) {
        if (dm_motor_feedback_is_timeout(i) || dm_motor_driver_fault_state[i]) {
            DM_Motor_Enable(motors[i]);
        } else {
            DM_Motor_MIT_Control(motors[i], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
    }
}

static MotorFeedbackHealth_t MotorFeedback_EvaluateHealth(
        const Motor_ControlSnapshot_t &snapshot) {
    MotorFeedbackHealth_t health = {};
    for (uint32_t i = 0; i < 4U; ++i) {
        if (snapshot.driver_fault_state[i] != 0U) {
            health.hip_driver_fault = true;
            break;
        }
    }

    bool chassis_driver_fault = health.hip_driver_fault;
    for (uint32_t i = 4U; i < 6U && !chassis_driver_fault; ++i) {
        if (snapshot.driver_fault_state[i] != 0U) {
            chassis_driver_fault = true;
        }
    }
#if DM_FOUR_HIP_COMMISSIONING_BYPASS
    health.motor_feedback_fault =
            (dm_motor_feedback_timeout_flag != 0U) || health.hip_driver_fault;
#else
    health.motor_feedback_fault =
            (dm_motor_feedback_timeout_flag != 0U) || chassis_driver_fault;
#endif
    return health;
}

static bool ControlInputs_HaveTimeout(void) {
    return (imu_data_timeout_flag != 0U) || (remote_data_timeout_flag != 0U);
}

static void ChassisControl_ClearOutputs(Classic_Data_t *data) {
    data->Contronller_Data.Fw_L = 0.0f;
    data->Contronller_Data.Fw_R = 0.0f;
    data->Contronller_Data.Tp_L = 0.0f;
    data->Contronller_Data.Tp_R = 0.0f;
    data->Contronller_Data.T1_L = 0.0f;
    data->Contronller_Data.T2_L = 0.0f;
    data->Contronller_Data.T1_R = 0.0f;
    data->Contronller_Data.T2_R = 0.0f;
    data->Contronller_Data.Feeder_Speed_Command_Rad_S = 0.0f;
}

/* 故障位锁存至复位：bit0电机、bit1 IMU、bit2遥控。 */
static uint32_t s_diag_fault_latched = 0U;
static uint32_t s_diag_timeout_latched = 0U;
static uint32_t s_diag_driver_latched = 0U;
static uint32_t s_diag_uart_dropped = 0U;
static uint32_t s_diag_lqr_revoke_reason = 0U;
static uint32_t s_diag_lqr_revoke_count = 0U;

static void StepClimb_Data_Print(const Classic_Data_t *data, bool lqr_enabled,
                                 bool lqr_startup_qualified, bool motor_fault,
                                 bool lqr_switch, bool ch6, bool stale, bool landing_soft,
                                 uint32_t timeout_mask, uint32_t driver_mask) {
    const bool stand = StandState_IsUp();
    const bool gate = !stale && data->Contronller_Data.total_enable && lqr_enabled && stand &&
            fabsf(data->States_Data.theta_L) < STAND_UP_ENTER_ANGLE_ABS_RAD &&
            fabsf(data->States_Data.theta_R) < STAND_UP_ENTER_ANGLE_ABS_RAD;
    float leg_target_l_m = 0.0f;
    float leg_target_r_m = 0.0f;
    if (!stale) {
        LegControl_GetLengthTargets(&leg_target_l_m, &leg_target_r_m);
    }
    const int v[] = {
        (int)xTaskGetTickCount(), (int)gate, (int)stand, (int)lqr_enabled,
        (int)GroundDetection_IsOffGround(GD_SIDE_LEFT),
        (int)GroundDetection_IsOffGround(GD_SIDE_RIGHT), (int)GroundDetection_IsAirborne(),
        (int)lroundf(GroundDetection_GetFn(GD_SIDE_LEFT) * 1000.0f),
        (int)lroundf(GroundDetection_GetFn(GD_SIDE_RIGHT) * 1000.0f),
        (int)lroundf(GroundDetection_GetRawFn(GD_SIDE_LEFT) * 1000.0f),
        (int)lroundf(GroundDetection_GetRawFn(GD_SIDE_RIGHT) * 1000.0f),
        (int)lroundf(GroundDetection_GetWheelAccel(GD_SIDE_LEFT) * 1000.0f),
        (int)lroundf(GroundDetection_GetWheelAccel(GD_SIDE_RIGHT) * 1000.0f),
        (int)lroundf(data->IMU_Data.accel_v * 1000.0f),
        (int)lroundf(data->States_Data.theta_L * 57295.7795f),
        (int)lroundf(data->States_Data.theta_R * 57295.7795f),
        (int)GroundDetection_IsValid(GD_SIDE_LEFT), (int)GroundDetection_IsValid(GD_SIDE_RIGHT),
        (int)landing_soft, (int)stale, (int)s_diag_uart_dropped,
        (int)lqr_startup_qualified, (int)lqr_switch,
        (int)data->Contronller_Data.total_enable, (int)ch6,
        (int)s_diag_lqr_revoke_reason, (int)s_diag_lqr_revoke_count,
        (int)motor_fault, (int)imu_data_timeout_flag, (int)remote_data_timeout_flag,
        (int)s_diag_fault_latched, (int)s_diag_timeout_latched,
        (int)s_diag_driver_latched, (int)StepClimb_GetState(),
        /* I34~I44：纵向速度/加速度、腿长反馈/目标、F0、轮端力矩、pitch。 */
        (int)lroundf((stale ? 0.0f : data->States_Data.d_X) * 1000.0f),
        (int)lroundf(data->IMU_Data.accel_x * 1000.0f),
        (int)lroundf(data->Leg_Data.L0_L * 1000.0f),
        (int)lroundf(data->Leg_Data.L0_R * 1000.0f),
        (int)lroundf(leg_target_l_m * 1000.0f),
        (int)lroundf(leg_target_r_m * 1000.0f),
        (int)lroundf((stale ? 0.0f : data->Contronller_Data.F0_L) * 1000.0f),
        (int)lroundf((stale ? 0.0f : data->Contronller_Data.F0_R) * 1000.0f),
        (int)lroundf((stale ? 0.0f : data->Contronller_Data.Fw_L) * 1000.0f),
        (int)lroundf((stale ? 0.0f : data->Contronller_Data.Fw_R) * 1000.0f),
        (int)lroundf(data->IMU_Data.pitch * 57295.7795f),
        /* I45~I52：实时超时/驱动故障位图、超时总标志、最近一次反馈故障记录。 */
        (int)timeout_mask, (int)driver_mask, (int)dm_motor_feedback_timeout_flag,
        (int)dm_motor_fault_record.count, (int)dm_motor_fault_record.feedback_id,
        (int)dm_motor_fault_record.motor_id, (int)dm_motor_fault_record.status,
        (int)dm_motor_fault_record.reason,
    };
    char line[512];
    size_t used = 0;
    for (size_t i = 0; i < sizeof(v) / sizeof(v[0]); ++i) {
        const int n = snprintf(line + used, sizeof(line) - used, "%s%d", i ? "," : "", v[i]);
        if (n < 0 || (size_t)n >= sizeof(line) - used - 2U) {
            ++s_diag_uart_dropped;
            return;
        }
        used += (size_t)n;
    }
    line[used++] = '\r'; line[used++] = '\n'; line[used] = '\0';
    if (!uart_try_print(line, (uint16_t)used)) ++s_diag_uart_dropped;
}

[[maybe_unused]] static void StepClimbLegLengthTest_Data_Print(
        const Classic_Data_t *data, float target_m) {
    /* CSV：左腿目标、左腿实际、右腿实际（mm）。 */
    uart_print("%d,%d,%d\r\n",
               (int)lroundf(target_m * 1000.0f),
               (int)lroundf(data->Leg_Data.L0_L * 1000.0f),
               (int)lroundf(data->Leg_Data.L0_R * 1000.0f));
}

[[maybe_unused]] static void StepClimbSwingTest_Data_Print(
        const Classic_Data_t *data, float target_rad) {
    /* CSV：后摆目标角、左腿实际角（°）。 */
    constexpr float kMilliDegreesPerRad = 57295.7795f;
    const int target_mdeg = (int)lroundf(target_rad * kMilliDegreesPerRad);
    const int actual_mdeg = (int)lroundf(data->States_Data.theta_L * kMilliDegreesPerRad);
    uart_print("%c%d.%03d,%c%d.%03d\r\n",
               target_mdeg < 0 ? '-' : ' ', abs(target_mdeg) / 1000, abs(target_mdeg) % 1000,
               actual_mdeg < 0 ? '-' : ' ', abs(actual_mdeg) / 1000, abs(actual_mdeg) % 1000);
}

static void VMC_ConvertLegFeedbackToWorldState(Classic_Data_t *data,
                                                float cal_dt) {
    /* phi0 是车身系“后摆正”。合成为地面系后 theta_L/R 为“前摆正、
     * 后摆负”，进入 LQR 时再由调用处按 current - reference 构造误差。 */
    /* 地面系角度统一归一化，避免 phi0 跨越 atan2 边界时在后摆处跳变。 */
    constexpr float kTwoPi = 6.283185307179586f;
    data->States_Data.theta_L = remainderf(
            1.5708f - data->Leg_Data.phi_0_L - data->IMU_Data.pitch, kTwoPi);
    data->States_Data.d_theta_L = -data->Leg_Data.delta_phi_0_L -
                                  data->IMU_Data.delta_pitch;
    data->States_Data.theta_R = remainderf(
            1.5708f - data->Leg_Data.phi_0_R - data->IMU_Data.pitch, kTwoPi);
    data->States_Data.d_theta_R = -data->Leg_Data.delta_phi_0_R -
                                  data->IMU_Data.delta_pitch;
    data->States_Data.theta = data->IMU_Data.pitch;
    data->States_Data.d_theta = data->IMU_Data.delta_pitch;

    /* theta_L / theta_R 二阶导：后向差分 + 一阶低通，使用定时器 dt。 */
    const float inv_dt = 1.0f / cal_dt;
    const float raw_dd_theta_L =
            (data->States_Data.d_theta_L - data->States_Data.d_last_d_theta_L) * inv_dt;
    data->States_Data.dd_theta_L =
            kStateDerivativeFilterAlpha * raw_dd_theta_L +
            (1.0f - kStateDerivativeFilterAlpha) * data->States_Data.dd_theta_L;
    data->States_Data.d_last_d_theta_L = data->States_Data.d_theta_L;

    const float raw_dd_theta_R =
            (data->States_Data.d_theta_R - data->States_Data.d_last_d_theta_R) * inv_dt;
    data->States_Data.dd_theta_R =
            kStateDerivativeFilterAlpha * raw_dd_theta_R +
            (1.0f - kStateDerivativeFilterAlpha) * data->States_Data.dd_theta_R;
    data->States_Data.d_last_d_theta_R = data->States_Data.d_theta_R;
}

void CaculateTask(void *pvParameters) {
    bool lqr_startup_qualified = false;
    VMC_Kinematics_t vmc_kinematics;
    Classic_Data_t *pClassicData = (Classic_Data_t *) pvParameters;
    LegControl_Init();
    StandState_Init();
    LqrStartup_Init();
    StepClimb_Init();
    ChassisMotors_InitAndSendZero();
#if HI14_APPLY_URFR24_ON_BOOT
    HI14_ApplyURFR24Configuration();
#endif
    
    WheelKalman_Init(&Wheel_Kalman_L, 0.001f, 0.0f, 0.0f);
    WheelKalman_Init(&Wheel_Kalman_R, 0.001f, 0.0f, 0.0f);
    ChassisPositionHold_Init(0.0f);

    // 串口 DMA 接收初始化（从 Data Task 移入）
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
    if (huart5.hdmarx != nullptr) {
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
    }

    // uart_print("CaculateTask start\r\n");
    TickType_t xLastWakeTime = xTaskGetTickCount();
    bool landing_was_airborne = false;
    bool landing_soft_active = false;
    TickType_t landing_soft_start = 0;
    uint32_t last_cal_tick = 0;  // 使用 htim5 微秒计数器跟踪真实 dt
    /* Calculate 只读取队列快照，不直接读取 ISR/解析任务正在写的
     * 成品数据。队列均为深度 1；本轮没有新快照时继续使用上一次完整副本。 */
    IMU_ControlSnapshot_t imu_snapshot = {};
    Remote_ControlSnapshot_t remote_snapshot = {};
    Motor_ControlSnapshot_t motor_snapshot = {};
    constexpr TickType_t kMotorRecoveryStepPeriod = pdMS_TO_TICKS(1);
    [[maybe_unused]] constexpr TickType_t kDiagnosticPrintPeriod = pdMS_TO_TICKS(10);
    [[maybe_unused]] TickType_t last_diagnostic_print_tick = 0;
    bool motor_recovery_started = false;
    uint32_t motor_recovery_index = 0U;
    TickType_t motor_recovery_tick = 0;
    float shaped_target_x_vel = 0.0f;
    while (1) {
        IMU_ControlSnapshot_t received_imu;
        Remote_ControlSnapshot_t received_remote;
        Motor_ControlSnapshot_t received_motor;
        bool imu_snapshot_updated = false;
        bool remote_snapshot_updated = false;
        bool motor_snapshot_updated = false;

        if ((IMU_ControlQueueHandle != NULL) &&
            (xQueueReceive(IMU_ControlQueueHandle, &received_imu, 0) == pdPASS)) {
            imu_snapshot = received_imu;
            imu_snapshot_updated = true;
        }
        if ((Remote_ControlQueueHandle != NULL) &&
            (xQueueReceive(Remote_ControlQueueHandle, &received_remote, 0) == pdPASS)) {
            remote_snapshot = received_remote;
            remote_snapshot_updated = true;
        }
        if ((Motor_ControlQueueHandle != NULL) &&
            (xQueueReceive(Motor_ControlQueueHandle, &received_motor, 0) == pdPASS)) {
            motor_snapshot = received_motor;
            motor_snapshot_updated = true;
        }

        /* Classic_Data 从这里起由 Calculate 持有并使用本周期输入快照。 */
        pClassicData->IMU_Data = imu_snapshot.data;
        if (Gimbal_ControlQueueHandle != NULL) {
            xQueueReceive(Gimbal_ControlQueueHandle, &pClassicData->Gimbal_Data, 0);
        }
        pClassicData->Target_Data.Target_X_vel = remote_snapshot.target_x_vel;
        pClassicData->Target_Data.Target_Y_vel = remote_snapshot.target_y_vel;
        pClassicData->Target_Data.Target_yaw_vel = remote_snapshot.target_yaw_vel;
        pClassicData->Target_Data.Target_Gimbal_Pitch_vel =
                remote_snapshot.target_gimbal_pitch_vel;
        pClassicData->Target_Data.Target_Gyro_Speed = remote_snapshot.target_gyro_speed;
        pClassicData->Target_Data.gyro_mode_enable = remote_snapshot.gyro_mode_enable;
        pClassicData->Contronller_Data.total_enable = remote_snapshot.total_enable;
        const bool lqr_switch_now = remote_snapshot.lqr_enable != 0U;
        if (!lqr_switch_now || pClassicData->Contronller_Data.total_enable == 0U) {
            if (lqr_startup_qualified) {
                s_diag_lqr_revoke_reason = (!lqr_switch_now ? 8U : 0U) |
                        (pClassicData->Contronller_Data.total_enable == 0U ? 16U : 0U);
                ++s_diag_lqr_revoke_count;
            }
            lqr_startup_qualified = false;
        }
        /*
         * 对前向命令先做统一死区，再供速度环与位置保持共同使用。只在
         * PositionHold 内判断会造成 X_pos 已锁定、d_x_err 却继续追逐
         * 遥控器/转向耦合残余速度，从而松杆后缓慢爬行。
         */
        float effective_target_x_vel = pClassicData->Target_Data.Target_X_vel;
        if (fabsf(effective_target_x_vel) <
            CHASSIS_POSITION_HOLD_VELOCITY_EPS_M_S) {
            effective_target_x_vel = 0.0f;
        }
        pClassicData->Target_Data.Target_X_vel = effective_target_x_vel;

        /* 总使能关闭时，无论本轮随后等到完整反馈或超时，
         * F0 状态都不能保留上一拍的值。 */
        if (pClassicData->Contronller_Data.total_enable == 0U) {
            pClassicData->Contronller_Data.F0_L = 0.0f;
            pClassicData->Contronller_Data.F0_R = 0.0f;
        }
        /* 可选任务心跳调试串口输出，默认关闭。 */
        // static TickType_t xLastAlivePrint = 0;
        // TickType_t xAliveNow = xTaskGetTickCount();
        // if ((xAliveNow - xLastAlivePrint) > pdMS_TO_TICKS(1000)) {
        //     uart_print_blocking("CAL_ALIVE\r\n");
        //     xLastAlivePrint = xAliveNow;
        // }
        /* 固定 1 ms 调度：不等待反馈事件。正常版本中，八电机反馈超时、
         * 任一驱动状态码故障、IMU 超时或遥控超时都会令底盘输出清零。
         * 四髋接线调试配置只将电机健康范围收窄为 P1~P4；这四台的超时/故障
         * 仍会清零，IMU、遥控以及遥控总使能的保护不变。 */
        const MotorFeedbackHealth_t motor_health =
                MotorFeedback_EvaluateHealth(motor_snapshot);
        uint32_t timeout_mask = 0U, driver_mask = 0U;
        for (uint32_t i = 0; i < 6U; ++i) {
            if (dm_motor_feedback_is_timeout(i)) timeout_mask |= 1U << i;
            if (motor_snapshot.driver_fault_state[i]) driver_mask |= 1U << i;
        }
        s_diag_timeout_latched |= timeout_mask;
        s_diag_driver_latched |= driver_mask;
        const uint32_t fault_bits = (motor_health.motor_feedback_fault ? 1U : 0U) |
                (imu_data_timeout_flag ? 2U : 0U) | (remote_data_timeout_flag ? 4U : 0U);
        s_diag_fault_latched |= fault_bits;
        // ControlHealth_Data_Print(imu_snapshot_updated, remote_snapshot_updated,
        //                          motor_snapshot_updated, motor_health.motor_feedback_fault,
        //                          motor_health.hip_driver_fault, motor_snapshot);
        (void)imu_snapshot_updated;
        (void)remote_snapshot_updated;
        (void)motor_snapshot_updated;
        if (motor_health.motor_feedback_fault || ControlInputs_HaveTimeout()) {
            landing_was_airborne = false;
            landing_soft_active = false;
            if (lqr_startup_qualified) {
                s_diag_lqr_revoke_reason = fault_bits;
                ++s_diag_lqr_revoke_count;
            }
            lqr_startup_qualified = false;
            LqrStartup_Cancel(lqr_switch_now);
            if (motor_health.motor_feedback_fault) {
                dm_motor_recovery_active = 1U;
                const TickType_t now = xTaskGetTickCount();
                /* 每拍处理一台：异常发使能，正常发零扭矩。 */
                if (!motor_recovery_started ||
                    now - motor_recovery_tick >= kMotorRecoveryStepPeriod) {
                    ChassisMotors_RecoveryStep(motor_recovery_index);
                    motor_recovery_tick = now;
                    motor_recovery_started = true;
#if DM_FOUR_HIP_COMMISSIONING_BYPASS
                    motor_recovery_index = (motor_recovery_index + 1U) % 4U;
#else
                    motor_recovery_index = (motor_recovery_index + 1U) % 6U;
#endif
                }
            } else {
                dm_motor_recovery_active = 0U;
                motor_recovery_started = false;
                motor_recovery_index = 0U;
            }
            shaped_target_x_vel = 0.0f;
            ChassisControl_ClearOutputs(pClassicData);
            // const TickType_t fault_now = xTaskGetTickCount();
            // if (fault_now - last_diagnostic_print_tick >= kDiagnosticPrintPeriod) {
            //     StepClimb_Data_Print(pClassicData, false, false, motor_health.motor_feedback_fault,
            //                          lqr_switch_now, remote_snapshot.step_climb_enable != 0U,
            //                          true, false, timeout_mask, driver_mask);
            //     last_diagnostic_print_tick = fault_now;
            // }
            xEventGroupSetBits(ControlEventGroup, Calculate_OK_BIT);
            vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
            continue;
        }
        motor_recovery_started = false;
        motor_recovery_index = 0U;
        dm_motor_recovery_active = 0U;

        // ====== 计算本周期真实时间步长 (s) ======
        uint32_t now_tick = __HAL_TIM_GET_COUNTER(&htim5);
        float cal_dt = (float)(now_tick - last_cal_tick) * 1e-6f;
        if (cal_dt <= 0.0f || cal_dt > 0.1f) cal_dt = 0.001f;  // 1ms 默认值
        last_cal_tick = now_tick;

        /* 仅绝对速度增大使用斜率限制；减速不限制，总使能关闭时清零状态。 */
        if (pClassicData->Contronller_Data.total_enable == 0U) {
            shaped_target_x_vel = 0.0f;
        } else if (kRemoteXVelocityAccelLimitEnabled) {
            shaped_target_x_vel = Chassis_RateLimitRemoteXVelocity(
                    effective_target_x_vel, shaped_target_x_vel, cal_dt);
        } else {
            shaped_target_x_vel = effective_target_x_vel;
        }
        pClassicData->Target_Data.Target_X_vel = shaped_target_x_vel;
        
        /* CAN 电机反馈解算已完成安装坐标、零位和轮毂减速比换算；本周期
         * 只取同一份队列快照，不重复整理，后续 VMC/KF 使用的值不变。 */
        pClassicData->Motor_Data = motor_snapshot.chassis_motor_data;

        /* 本轮四个髋电机反馈已经就绪。先完成正运动学并写入 Leg_Data，
         * 后面的 Kalman、起身判断、LQR、PID 与补偿都只使用本轮同一套腿状态。 */
        VMC_UpdateLegFeedback(pClassicData, &vmc_kinematics, cal_dt);

        VMC_ConvertLegFeedbackToWorldState(pClassicData, cal_dt);
#if STARTUP_SWING_SPEED_TEST_ENABLE
        ChassisControl_ClearOutputs(pClassicData);
        pClassicData->Contronller_Data.F0_L = 0.0f;
        pClassicData->Contronller_Data.F0_R = 0.0f;
        if (remote_snapshot.total_enable != 0U && lqr_switch_now) {
            /* Channel[3] 已在遥控快照中映射到约 ±4，台架模式只取左摇杆横轴。 */
            const float target_rate = StartupSwing_TestTargetRate(remote_snapshot.target_y_vel / 4.0f);
            const float rate_l = pClassicData->States_Data.d_theta_L;
            if (isfinite(pClassicData->Leg_Data.L0_L) &&
                isfinite(pClassicData->States_Data.theta_L) && isfinite(rate_l)) {
                const float gravity_l = LegGravity_GetTp(pClassicData->Leg_Data.L0_L,
                                                        pClassicData->States_Data.theta_L);
                pClassicData->Contronller_Data.Tp_L = LEG_SWING_PID_OUTPUT_SIGN *
                        StartupSwing_TestTorque(target_rate, rate_l);
                VMC_LimitVirtualPitchTorqueByJointCapacity(
                        pClassicData, &vmc_kinematics, 0.0f, 0.0f, gravity_l, 0.0f);
                VMC_MapForceToJointTorques(pClassicData, &vmc_kinematics, 0.0f, 0.0f,
                        pClassicData->Contronller_Data.Tp_L + gravity_l, 0.0f);
                VMC_LimitJointTorques(pClassicData);
                pClassicData->Contronller_Data.T1_R = 0.0f;
                pClassicData->Contronller_Data.T2_R = 0.0f;
                const TickType_t now = xTaskGetTickCount();
                if (now - last_diagnostic_print_tick >= kDiagnosticPrintPeriod) {
                    /* CSV：左腿目标/实际摆速（mrad/s），左腿总 Tp（mN·m）。 */
                    uart_print("%d,%d,%d\r\n",
                               (int)lroundf(target_rate * 1000.0f),
                               (int)lroundf(rate_l * 1000.0f),
                               (int)lroundf(pClassicData->Contronller_Data.Tp_L * 1000.0f));
                    last_diagnostic_print_tick = now;
                }
            }
        }
        xEventGroupSetBits(ControlEventGroup, Calculate_OK_BIT);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
        continue;
#endif
        //二阶导腿角加速度使用于离地检测
        
        /* Kalman 的控制输入必须是带方向的前向加速度；accel_h 是幅值，
         * 会在静止/转向时持续向位置状态注入正向偏置。 */
        /* KF 使用上方刚合成的地面系腿角（前摆正、后摆负）、腿长、轮端
         * 速度和 IMU 前向加速度。theta 已含 pitch，因此不可再额外叠加
         * pitch 或 pitch 角速度。 */
        WheelKalman_Update(&Wheel_Kalman_L, pClassicData->IMU_Data.accel_x, cal_dt,
                           pClassicData->States_Data.theta_L,
                           pClassicData->States_Data.d_theta_L,
                           pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.d_L0_L,
                           pClassicData->Motor_Data.Left_Wheel_Motor_VEL);
        WheelKalman_Update(&Wheel_Kalman_R, pClassicData->IMU_Data.accel_x, cal_dt,
                           pClassicData->States_Data.theta_R,
                           pClassicData->States_Data.d_theta_R,
                           pClassicData->Leg_Data.L0_R, pClassicData->Leg_Data.d_L0_R,
                           pClassicData->Motor_Data.Right_Wheel_Motor_VEL);
        // ====== 起身状态机（左右腿共用一个状态）======
        StandState_Update(cal_dt,
                          pClassicData->States_Data.theta_L,
                          pClassicData->States_Data.theta_R);
        const bool total_enable = (remote_snapshot.total_enable != 0U);
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
        const bool left_length_test_active = remote_snapshot.step_climb_enable && total_enable;
        const float left_length_test_target = 0.340f - 0.200f *
                fminf(fmaxf(remote_snapshot.target_y_vel / 4.0f, 0.0f), 1.0f);
#else
        constexpr bool left_length_test_active = false;
#endif
        const LqrStartupCommand_t startup_cmd = LqrStartup_Update(
                cal_dt, lqr_switch_now, total_enable && !LEG_CONTROL_TEST_MODE && !left_length_test_active,
                pClassicData->IMU_Data.pitch, pClassicData->IMU_Data.roll,
                pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.L0_R,
                pClassicData->States_Data.theta_L, pClassicData->States_Data.theta_R);
        lqr_startup_qualified = startup_cmd.allow_lqr;
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
        StepClimbCommand_t step_cmd = {};
        step_cmd.allow_lqr = !left_length_test_active;
        step_cmd.force_not_up = left_length_test_active;
#elif STEP_CLIMB_SWING_TEST_ENABLE || STEP_CLIMB_CONTROL_ENABLE
        const bool step_detection_enabled = (remote_snapshot.step_climb_enable != 0U);
        const StepClimbCommand_t step_cmd = StepClimb_Update(
                cal_dt, step_detection_enabled, total_enable,
                startup_cmd.allow_lqr && !startup_cmd.hold_short_length,
                StandState_IsUp(),
                pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.L0_R,
                pClassicData->States_Data.theta_L, pClassicData->States_Data.theta_R,
                pClassicData->Target_Data.Target_LegLong,
                STEP_CLIMB_SWING_TEST_ENABLE != 0,
                STEP_CLIMB_NO_LQR_TEST_ENABLE != 0);
#else
        StepClimbCommand_t step_cmd = {};
        step_cmd.allow_lqr = true;
#endif
        const bool startup_holds_length = startup_cmd.hold_short_length;
        const bool startup_before_lqr = startup_holds_length && !startup_cmd.allow_lqr;
        if (startup_before_lqr || step_cmd.force_not_up) {
            StandState_ForceNotUp();
        }
#if LEG_CONTROL_TEST_MODE
        const bool stand_up = true;
#else
        const bool stand_up = StandState_IsUp();
#endif

        // ====== LQR 与腿部控制输出 ======
        /* LQR 仅在遥控器开关打开时运行；关闭时清零，避免沿用旧输出。 */
        pClassicData->Contronller_Data.Fw_L = 0.0f;
        pClassicData->Contronller_Data.Fw_R = 0.0f;
        pClassicData->Contronller_Data.Tp_L = 0.0f;
        pClassicData->Contronller_Data.Tp_R = 0.0f;

        /* 左右腿按各自实际 L0 查询实车定义下的角度目标（rad）。 */
        theta_L_ref = LegAngleTarget_GetTheta(pClassicData->Leg_Data.L0_L);
        theta_R_ref = LegAngleTarget_GetTheta(pClassicData->Leg_Data.L0_R);

        const bool lqr_enabled = lqr_switch_now && startup_cmd.allow_lqr && step_cmd.allow_lqr;
        /* CH7 关闭时旋钮直接控制腿长。CH7 打开后，等待姿态门限或起身被
         * 拦截时不给腿输出，防止旋钮在起身尚未获准时驱动腿。 */
        const bool leg_pid_enabled = total_enable &&
                (!lqr_switch_now || startup_holds_length || startup_cmd.allow_lqr ||
                 LEG_CONTROL_TEST_MODE || left_length_test_active);
#if GROUND_DETECTION_ENABLE || GROUND_DETECTION_OBSERVE_ENABLE
        /* 离地检测只在正常起身工作角内运行。角度仅作为运行门限；真正的
         * 离地判据仍是左右腿各自的法向力 Fn 及原有连续确认时间。 */
        const bool ground_detection_active =
                total_enable && lqr_enabled && stand_up &&
                (fabsf(pClassicData->States_Data.theta_L) <
                 STAND_UP_ENTER_ANGLE_ABS_RAD) &&
                (fabsf(pClassicData->States_Data.theta_R) <
                 STAND_UP_ENTER_ANGLE_ABS_RAD);
#if GROUND_DETECTION_ENABLE
        const bool airborne_control_active =
                ground_detection_active &&
                (GroundDetection_IsAirborne() != 0U);
#else
        const bool airborne_control_active = false;
#endif
        /* 仅在有效检测门控下识别双离地到接地，避免失能误触发。 */
#if GROUND_DETECTION_ENABLE && !LEG_CONTROL_TEST_MODE
        if (!ground_detection_active) {
            landing_was_airborne = false;
            landing_soft_active = false;
        } else if (airborne_control_active) {
            landing_was_airborne = true;
            landing_soft_active = false;
        } else if (landing_was_airborne) {
            landing_was_airborne = false;
            landing_soft_active = true;
            landing_soft_start = xTaskGetTickCount();
        }
        if (landing_soft_active &&
            xTaskGetTickCount() - landing_soft_start >= pdMS_TO_TICKS(GROUND_LANDING_SOFT_TIME_MS)) {
            landing_soft_active = false;
        }
#endif
#else
        const bool airborne_control_active = false;
#endif
        /* 空中腿角目标为地面系竖直；接地使用腿长偏置表。 */
        if (airborne_control_active) {
            theta_L_ref = 0.0f;
            theta_R_ref = 0.0f;
        }
        const bool position_hold_enable =
                leg_pid_enabled && lqr_enabled && stand_up &&
                !airborne_control_active;
        ChassisLongitudinalState_Update(
                pClassicData, Wheel_Kalman_L.x[0], Wheel_Kalman_R.x[0],
                Wheel_Kalman_L.x[1], Wheel_Kalman_R.x[1],
                position_hold_enable);
        ChassisYawState_Update(pClassicData, position_hold_enable);

        /* LQR 使能需满足腿长启动保护，并用左右实际腿长均值查表。 */
        if (lqr_enabled) {
            const float average_leg_length =
                    (pClassicData->Leg_Data.L0_L + pClassicData->Leg_Data.L0_R) * 0.5f;
            const float scheduled_leg_length = average_leg_length;
            K_Fixed_Leg_t scheduled_gain;
            LQR_K_GetInterpolated(scheduled_leg_length, scheduled_gain);
            LQR_K_CalculateWithGain(pClassicData, scheduled_gain,
                                    theta_ref, d_theta_ref,
                                    theta_L_ref, d_theta_L_ref,
                                    theta_R_ref, d_theta_R_ref,
                                    airborne_control_active);
        }
        /* LQR 自己负责不经 VMC 的轮端虚拟力 Fw 限幅。 */
        LQR_LimitWheelForces(pClassicData);
        const bool step_swing_enable = !LEG_CONTROL_TEST_MODE && step_cmd.swing_pid_enable;
        /* 从自动收腿开始，两侧按当前腿形持续补偿自重。
         * 补偿是前馈，起身摆腿速度环仍由各自的短腿到位条件独立放行。 */
        float gravity_tp_l = 0.0f;
        float gravity_tp_r = 0.0f;
#if LEG_GRAVITY_COMPENSATION_ENABLE
#if LEG_CONTROL_TEST_MODE
        if (leg_pid_enabled) {
            gravity_tp_r = LegGravity_GetTp(pClassicData->Leg_Data.L0_R,
                                            pClassicData->States_Data.theta_R);
        }
#else
        if (leg_pid_enabled && (stand_up || startup_holds_length || step_swing_enable)) {
            gravity_tp_l = LegGravity_GetTp(pClassicData->Leg_Data.L0_L,
                                            pClassicData->States_Data.theta_L);
        }
        if (leg_pid_enabled && (stand_up || startup_holds_length || step_swing_enable)) {
            gravity_tp_r = LegGravity_GetTp(pClassicData->Leg_Data.L0_R,
                                            pClassicData->States_Data.theta_R);
        }
#endif
#endif

        const bool hold_leg_target = startup_holds_length || step_cmd.override_leg_length;
#if LEG_CONTROL_TEST_MODE
        const bool override_leg_target = false;
        const float override_leg_target_m = 0.0f;
        const float swing_error_l_rad = 0.0f;
        const float swing_error_r_rad = 0.0f;
#else
        /* 离地是并行控制覆盖：不关闭 LQR 或任何补偿，只将腿长目标设为
         * 0.340 m。该状态来自上一拍在起身工作角内完成确认的 Fn 结果。 */
        const bool override_leg_target =
                airborne_control_active || hold_leg_target;
        float override_leg_target_m = GROUND_DETECTION_LEG_TARGET_M;
        if (startup_holds_length) {
            override_leg_target_m = startup_cmd.leg_length_target_m;
        } else if (step_cmd.override_leg_length) {
            override_leg_target_m = step_cmd.leg_length_target_m;
        }
        constexpr float kTwoPi = 6.283185307179586f;
        const float swing_error_l_rad =
                remainderf(step_cmd.swing_target_rad - pClassicData->States_Data.theta_L, kTwoPi);
        const float swing_error_r_rad =
                remainderf(step_cmd.swing_target_rad - pClassicData->States_Data.theta_R, kTwoPi);
#endif
        LegControl_Update(pClassicData, cal_dt, stand_up, leg_pid_enabled, lqr_enabled,
                          airborne_control_active,
                          remote_snapshot.leg_length_channel,
                          override_leg_target, override_leg_target_m, hold_leg_target,
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
                          left_length_test_active, left_length_test_target,
#else
                          false, 0.0f,
#endif
                          startup_before_lqr || step_cmd.step_length_pid,
                          step_swing_enable, step_swing_enable, step_swing_enable,
                          swing_error_l_rad, swing_error_r_rad,
                          landing_soft_active ? -GROUND_LANDING_SOFT_OFFSET_M : 0.0f);

        pClassicData->Contronller_Data.Tp_L += LEG_SWING_PID_OUTPUT_SIGN * StartupSwing_CalculateTorque(
                leg_pid_enabled && startup_cmd.swing_left_enable, startup_cmd.swing_error_l_rad,
                pClassicData->States_Data.d_theta_L);
        pClassicData->Contronller_Data.Tp_R += LEG_SWING_PID_OUTPUT_SIGN * StartupSwing_CalculateTorque(
                leg_pid_enabled && startup_cmd.swing_right_enable, startup_cmd.swing_error_r_rad,
                pClassicData->States_Data.d_theta_R);

        /* 以当前腿形的雅可比、F0 和重力补偿计算 Tp 可用范围，保证任一
         * 髋关节不因 Tp 而超过额定 20 Nm。 */
        VMC_LimitVirtualPitchTorqueByJointCapacity(
                pClassicData, &vmc_kinematics,
                pClassicData->Contronller_Data.F0_L,
                pClassicData->Contronller_Data.F0_R,
                gravity_tp_l, gravity_tp_r);
        // ====== VMC 力矩分配 ======
        VMC_MapForceToJointTorques(
                pClassicData, &vmc_kinematics,
                pClassicData->Contronller_Data.F0_L,
                pClassicData->Contronller_Data.F0_R,
                pClassicData->Contronller_Data.Tp_L + gravity_tp_l,
                pClassicData->Contronller_Data.Tp_R + gravity_tp_r);

        /* VMC 后只限髋关节实际扭矩；轮力 Fw 不属于 VMC。 */
        VMC_LimitJointTorques(pClassicData);
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
        if (left_length_test_active) {
            pClassicData->Contronller_Data.T1_R = 0.0f;
            pClassicData->Contronller_Data.T2_R = 0.0f;
            pClassicData->Contronller_Data.Fw_L = 0.0f;
            pClassicData->Contronller_Data.Fw_R = 0.0f;
        }
#endif
#if LEG_CONTROL_TEST_MODE
        pClassicData->Contronller_Data.T1_L = 0.0f;
        pClassicData->Contronller_Data.T2_L = 0.0f;
#endif

        /* 离地检测使用本轮最终 F0 与真正送入 VMC 的 Tp。
         * GroundDetection_Update 内部只剔除弹簧内部抵消项，并完成滤波、
         * 迟滞及连续拍确认；不再用上一轮命令或重复叠加重力补偿。 */
#if GROUND_DETECTION_ENABLE || GROUND_DETECTION_OBSERVE_ENABLE
        if (ground_detection_active) {
            const float fn_left = GroundDetection_Update(
                    GD_SIDE_LEFT,
                    pClassicData->Contronller_Data.F0_L,
                    pClassicData->Contronller_Data.Tp_L,
                    pClassicData->Leg_Data.L0_L,
                    pClassicData->Leg_Data.d_L0_L,
                    pClassicData->Leg_Data.dd_L0_L,
                    pClassicData->IMU_Data.accel_v,
                    pClassicData->States_Data.theta_L,
                    pClassicData->States_Data.d_theta_L,
                    pClassicData->States_Data.dd_theta_L);
            const float fn_right = GroundDetection_Update(
                    GD_SIDE_RIGHT,
                    pClassicData->Contronller_Data.F0_R,
                    pClassicData->Contronller_Data.Tp_R,
                    pClassicData->Leg_Data.L0_R,
                    pClassicData->Leg_Data.d_L0_R,
                    pClassicData->Leg_Data.dd_L0_R,
                    pClassicData->IMU_Data.accel_v,
                    pClassicData->States_Data.theta_R,
                    pClassicData->States_Data.d_theta_R,
                    pClassicData->States_Data.dd_theta_R);
            (void)fn_left;
            (void)fn_right;
        } else {
            /* 工作角外不运行、不累计确认时间，也不保留旧离地状态。 */
            GroundDetection_Reset();
        }

        /* 确认离地当拍立即禁止轮毂；下一拍 LQR 仅使用腿角及角速度误差。 */
#if GROUND_DETECTION_ENABLE
        if (ground_detection_active && GroundDetection_IsAirborne()) {
            pClassicData->Contronller_Data.Fw_L = 0.0f;
            pClassicData->Contronller_Data.Fw_R = 0.0f;
        }
#endif
#endif

        /* 周期末尾诊断入口。取消注释时每次只选一种 CSV。 */
        // const TickType_t now = xTaskGetTickCount();
        // if (now - last_diagnostic_print_tick >= kDiagnosticPrintPeriod) {
        //     Motor_Data_Print(pClassicData);        // 四髋电机与轮速，14 列
        //     LEG_Data_Print(pClassicData);          // 腿长、腿角和导数，10 列
        //     LegLengthPID_Data_Print(pClassicData); // 腿长跟踪及力输出，7 列
        //     IMU_Data_Print(pClassicData);          // 底盘 IMU 和云台 Yaw，12 列
        //     GroundDetection_Data_Print(pClassicData, ground_detection_active); // 15 列
        //     State_Data_Print(pClassicData);        // 底盘状态和轮端力矩，12 列
        //     LQR_State_Data_Print(pClassicData);    // LQR 输入输出，17 列
        //     Kalman_Data_Print(pClassicData, cal_dt); // 轮腿速度估计，21 列
        //     StepClimbLegLengthTest_Data_Print(pClassicData, left_length_test_target); // 3 列
        //     StepClimbSwingTest_Data_Print(pClassicData, step_cmd.swing_target_rad); // 2 列
        //     StepClimb_Data_Print(pClassicData, lqr_enabled, lqr_startup_qualified,
        //                          motor_health.motor_feedback_fault, lqr_switch_now,
        //                          remote_snapshot.step_climb_enable != 0U, false, landing_soft_active,
        //                          timeout_mask, driver_mask); // 综合诊断，53 列
        //     last_diagnostic_print_tick = now;
        // }
        /* 拨弹固定速度测试：单位为输出轴 rad/s，直接修改此数值即可。 */
        pClassicData->Contronller_Data.Feeder_Speed_Command_Rad_S = 0.0f;

        xEventGroupSetBits(ControlEventGroup, Calculate_OK_BIT);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

/**
 * @brief 将角度（度）转换为弧度
 * @param degrees 输入角度值（度）
 * @return float 转换后的弧度值
 */
float angle_to_rad(float degrees) { return degrees * (PI / 180.0f); }

static void GroundDetection_Data_Print(const Classic_Data_t *data, bool active) {
    /* CSV: 检测门控, 左右样本有效, 左右离地, 双离地,
     * 车身竖直加速度, 左右轮心加速度, 左右原始 Fn, 左右滤波 Fn, 左右实际腿长(m)。
     * 加速度 m/s²（向下为正），力 N（地面对轮向上为正）。 */
    const float values[] = {
        data->IMU_Data.accel_v,
        GroundDetection_GetWheelAccel(GD_SIDE_LEFT),
        GroundDetection_GetWheelAccel(GD_SIDE_RIGHT),
        GroundDetection_GetRawFn(GD_SIDE_LEFT),
        GroundDetection_GetRawFn(GD_SIDE_RIGHT),
        GroundDetection_GetFn(GD_SIDE_LEFT),
        GroundDetection_GetFn(GD_SIDE_RIGHT),
        data->Leg_Data.L0_L,
        data->Leg_Data.L0_R,
    };
    int milli[9];
    for (uint32_t index = 0; index < 9U; ++index) {
        milli[index] = (int)lroundf(values[index] * 1000.0f);
    }
    uart_print("%u,%u,%u,%u,%u,%u,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
               (unsigned)active,
               (unsigned)GroundDetection_IsValid(GD_SIDE_LEFT),
               (unsigned)GroundDetection_IsValid(GD_SIDE_RIGHT),
               (unsigned)GroundDetection_IsOffGround(GD_SIDE_LEFT),
               (unsigned)GroundDetection_IsOffGround(GD_SIDE_RIGHT),
               (unsigned)GroundDetection_IsAirborne(),
               milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
               milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
               milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
               milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
               milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
               milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
               milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
               milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
               milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000);
}

static void ControlHealth_Data_Print(bool imu_snapshot_updated,
                                     bool remote_snapshot_updated,
                                     bool motor_snapshot_updated,
                                     bool motor_feedback_fault,
                                     bool hip_driver_fault,
                                     const Motor_ControlSnapshot_t &motor_snapshot) {
    static TickType_t last_print_tick = 0;
    const TickType_t now = xTaskGetTickCount();
    if ((now - last_print_tick) < pdMS_TO_TICKS(200)) return;
    last_print_tick = now;
    /* 电机顺序：P1,P2,P3,P4,3519L,3519R,3507,4310。
     * st=驱动器反馈高四位原始状态码；sw=软件故障位。
     * last_* 是最近一条非法帧/驱动状态故障记录。 */
    uart_print("FAULT,st=%X/%X/%X/%X/%X/%X/%X/%X,"
               "sw=%u/%u/%u/%u/%u/%u/%u/%u,"
               "to=%u/%u/%u,mf=%u,hf=%u,q=%u/%u/%u,"
               "last=%lu/%03X/%u/%X/%u,"
               "txf=%lu/%lu/%lu,bo=%lu/%lu/%lu,"
               "ep=%lu/%lu/%lu,ew=%lu/%lu/%lu,rst=%lu/%lu/%lu\r\n",
               (unsigned)motor_snapshot.data[0].err,
               (unsigned)motor_snapshot.data[1].err,
               (unsigned)motor_snapshot.data[2].err,
               (unsigned)motor_snapshot.data[3].err,
               (unsigned)motor_snapshot.data[4].err,
               (unsigned)motor_snapshot.data[5].err,
               (unsigned)motor_snapshot.data[6].err,
               (unsigned)motor_snapshot.data[7].err,
               (unsigned)motor_snapshot.driver_fault_state[0],
               (unsigned)motor_snapshot.driver_fault_state[1],
               (unsigned)motor_snapshot.driver_fault_state[2],
               (unsigned)motor_snapshot.driver_fault_state[3],
               (unsigned)motor_snapshot.driver_fault_state[4],
               (unsigned)motor_snapshot.driver_fault_state[5],
               (unsigned)motor_snapshot.driver_fault_state[6],
               (unsigned)motor_snapshot.driver_fault_state[7],
               (unsigned)imu_data_timeout_flag,
               (unsigned)remote_data_timeout_flag,
               (unsigned)dm_motor_feedback_timeout_flag,
               (unsigned)motor_feedback_fault,
               (unsigned)hip_driver_fault,
               (unsigned)imu_snapshot_updated,
               (unsigned)remote_snapshot_updated,
               (unsigned)motor_snapshot_updated,
               (unsigned long)dm_motor_fault_record.count,
               (unsigned)dm_motor_fault_record.feedback_id,
               (unsigned)dm_motor_fault_record.motor_id,
               (unsigned)dm_motor_fault_record.status,
               (unsigned)dm_motor_fault_record.reason,
               (unsigned long)fdcan1_tx_fifo_full_count,
               (unsigned long)fdcan2_tx_fifo_full_count,
               (unsigned long)fdcan3_tx_fifo_full_count,
               (unsigned long)fdcan1_bus_off_count,
               (unsigned long)fdcan2_bus_off_count,
               (unsigned long)fdcan3_bus_off_count,
               (unsigned long)fdcan1_error_passive_count,
               (unsigned long)fdcan2_error_passive_count,
               (unsigned long)fdcan3_error_passive_count,
               (unsigned long)fdcan1_error_warning_count,
               (unsigned long)fdcan2_error_warning_count,
               (unsigned long)fdcan3_error_warning_count,
               (unsigned long)fdcan1_restart_count,
               (unsigned long)fdcan2_restart_count,
               (unsigned long)fdcan3_restart_count);
}

void LEG_Data_Print(Classic_Data_t *pClassicData) {
    /* FireWater 纯 CSV，依次为：
     * L0_L,L0_R,dL0_L,dL0_R,phi0_L,phi0_R,
     * rawDphi0_L,rawDphi0_R,kfDphi0_L,kfDphi0_R。
     * phi0、rawDphi0、kfDphi0 均为 VMC 车身系量，后摆为正，尚未合成
     * 地面系 theta。rawDphi0 是两髋 CAN 速度平均值；kfDphi0 是独立腿摆
     * 卡尔曼输出，也是当前真正进入 KF 和 LQR 的 delta_phi_0。
     * 单位依次为 m,m,m/s,m/s,rad,rad,rad/s,rad/s,rad/s,rad/s。 */
    const float values[10] = {
        pClassicData->Leg_Data.L0_L,
        pClassicData->Leg_Data.L0_R,
        pClassicData->Leg_Data.d_L0_L,
        pClassicData->Leg_Data.d_L0_R,
        pClassicData->Leg_Data.phi_0_L,
        pClassicData->Leg_Data.phi_0_R,
        pClassicData->Leg_Data.raw_delta_phi_0_L,
        pClassicData->Leg_Data.raw_delta_phi_0_R,
        pClassicData->Leg_Data.delta_phi_0_L,
        pClassicData->Leg_Data.delta_phi_0_R,
    };
    int milli[10];
    for (uint32_t index = 0; index < 10U; ++index)
        milli[index] = (int)lroundf(values[index] * 1000.0f);

    uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d\r\n",
               milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
               milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
               milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
               milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
               milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
               milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
               milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
               milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
               milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000,
               milli[9] < 0 ? '-' : ' ', abs(milli[9]) / 1000, abs(milli[9]) % 1000);
}



void Motor_Data_Print(Classic_Data_t *pClassicData) {
    /* FireWater 纯 CSV，依次为：
     * phi1_L,phi4_L,phi1_R,phi4_R,
     * dphi1_L,dphi4_L,dphi1_R,dphi4_R,wheelVel_L,wheelVel_R,
     * rawP1,rawP2,rawP4,rawP3。
     * 前四列为送入 VMC 的映射角 rad；第 5~8 列为髋电机原始速度
     * rad/s；第 9~10 列为处理后的轮速 rad/s；最后四列为达妙直接
     * 回传的原始髋电机角度 rad。所有髋电机均按左后、左前、右后、
     * 右前顺序排列。 */
    const float values[14] = {
        pClassicData->Motor_Data.L1_Motor_POS,
        pClassicData->Motor_Data.L2_Motor_POS,
        pClassicData->Motor_Data.R1_Motor_POS,
        pClassicData->Motor_Data.R2_Motor_POS,
        pClassicData->Motor_Data.L1_Motor_VEL,
        pClassicData->Motor_Data.L2_Motor_VEL,
        pClassicData->Motor_Data.R1_Motor_VEL,
        pClassicData->Motor_Data.R2_Motor_VEL,
        pClassicData->Motor_Data.Left_Wheel_Motor_VEL,
        pClassicData->Motor_Data.Right_Wheel_Motor_VEL,
        pClassicData->Motor_Data.L1_Motor_POS - 3.1415926f,
        pClassicData->Motor_Data.L2_Motor_POS - 6.2831853f,
        -pClassicData->Motor_Data.R1_Motor_POS - 3.1415926f,
        -pClassicData->Motor_Data.R2_Motor_POS,
    };
    int milli[14];
    for (uint32_t index = 0; index < 14U; ++index)
        milli[index] = (int)lroundf(values[index] * 1000.0f);

    uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d\r\n",
               milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
               milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
               milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
               milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
               milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
               milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
               milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
               milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
               milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000,
               milli[9] < 0 ? '-' : ' ', abs(milli[9]) / 1000, abs(milli[9]) % 1000,
               milli[10] < 0 ? '-' : ' ', abs(milli[10]) / 1000, abs(milli[10]) % 1000,
               milli[11] < 0 ? '-' : ' ', abs(milli[11]) / 1000, abs(milli[11]) % 1000,
               milli[12] < 0 ? '-' : ' ', abs(milli[12]) / 1000, abs(milli[12]) % 1000,
               milli[13] < 0 ? '-' : ' ', abs(milli[13]) / 1000, abs(milli[13]) % 1000);
}

void IMU_Data_Print(Classic_Data_t *pClassicData) {
    /* FireWater CSV: roll,pitch,yaw,droll,dpitch,dyaw,ax,ay,az,accel_v,gimbal_yaw,gimbal_dyaw。
     * 这是安装轴映射后的控制数据，不是 HI14 原始字段：pitch/ dpitch
     * 为低头正；yaw/dyaw 不取反，实车左转正。
     * ax/ay/az 为 HI91 原始三轴加速度（g）；accel_v 为旋转并减重力后的竖直加速度（m/s²）。
     * 第 11 列 gimbal_yaw 为 0x82 回传的云台相对底盘角度（rad，左转为正）。
     * 未收到或角度超出协议范围时打印 0.000；有效时显示最近一次收到的角度。 */
    const auto &gimbal = pClassicData->Gimbal_Data;
    const int gimbal_yaw_milli = gimbal.yaw_received && fabsf(gimbal.yaw.yaw) <= 3.141593f
        ? (int)lroundf(gimbal.yaw.yaw * 1000.0f) : 0;
    const int value_milli[12] = {
        (int)lroundf(pClassicData->IMU_Data.roll * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.pitch * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.yaw * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.delta_roll * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.delta_pitch * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.delta_yaw * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.accel[0] * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.accel[1] * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.accel[2] * 1000.0f),
        (int)lroundf(pClassicData->IMU_Data.accel_v * 1000.0f),
        gimbal_yaw_milli,
        gimbal.yaw_received ? (int)lroundf(gimbal.yaw.delta_yaw * 1000.0f) : 0,
    };
    uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
               value_milli[0] < 0 ? '-' : ' ', abs(value_milli[0]) / 1000, abs(value_milli[0]) % 1000,
               value_milli[1] < 0 ? '-' : ' ', abs(value_milli[1]) / 1000, abs(value_milli[1]) % 1000,
               value_milli[2] < 0 ? '-' : ' ', abs(value_milli[2]) / 1000, abs(value_milli[2]) % 1000,
               value_milli[3] < 0 ? '-' : ' ', abs(value_milli[3]) / 1000, abs(value_milli[3]) % 1000,
               value_milli[4] < 0 ? '-' : ' ', abs(value_milli[4]) / 1000, abs(value_milli[4]) % 1000,
               value_milli[5] < 0 ? '-' : ' ', abs(value_milli[5]) / 1000, abs(value_milli[5]) % 1000,
               value_milli[6] < 0 ? '-' : ' ', abs(value_milli[6]) / 1000, abs(value_milli[6]) % 1000,
               value_milli[7] < 0 ? '-' : ' ', abs(value_milli[7]) / 1000, abs(value_milli[7]) % 1000,
               value_milli[8] < 0 ? '-' : ' ', abs(value_milli[8]) / 1000, abs(value_milli[8]) % 1000,
               value_milli[9] < 0 ? '-' : ' ', abs(value_milli[9]) / 1000, abs(value_milli[9]) % 1000,
               value_milli[10] < 0 ? '-' : ' ', abs(value_milli[10]) / 1000, abs(value_milli[10]) % 1000,
               value_milli[11] < 0 ? '-' : ' ', abs(value_milli[11]) / 1000, abs(value_milli[11]) % 1000);
}

void LegLengthPID_Data_Print(Classic_Data_t *pClassicData) {
    /* FireWater CSV：目标L0、左L0、右L0、左F0、右F0、左纯PID、右纯PID。前3列 m，其余 N。 */
    float pid_left_n, pid_right_n;
    LegControl_GetLengthPidForce(&pid_left_n, &pid_right_n);
    const float values[] = {
        pClassicData->Target_Data.Target_LegLong,
        pClassicData->Leg_Data.L0_L,
        pClassicData->Leg_Data.L0_R,
        pClassicData->Contronller_Data.F0_L,
        pClassicData->Contronller_Data.F0_R,
        pid_left_n,
        pid_right_n,
    };
    int milli[7];
    for (uint32_t index = 0; index < 7U; ++index)
        milli[index] = (int)lroundf(values[index] * 1000.0f);

    uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
               milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
               milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
               milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
               milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
               milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
               milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
               milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000);
}

void LQR_State_Data_Print(Classic_Data_t *pClassicData) {
    /* 与 LQR_K_CalculateWithGain 内的 state[10] 完全一致的构造：
     * 只读状态、不改变任何控制量。
     * 末尾两列用于与第 1 列 d_x_err 对比：KF 实际速度观测 z[1] 的
     * 双侧平均值，以及 KF 后验速度状态 x[1] 的双侧平均值；最后一列为
     * 原始车身 pitch（IMU_Data.pitch），便于和第 9 列的带符号误差对照。 */
    const float x_pos_lqr = fminf(fmaxf(pClassicData->States_Data.X_pos, -4.00f), 4.00f);
    const float values[17] = {
        x_pos_lqr,
        pClassicData->States_Data.d_x_err,
        pClassicData->States_Data.yaw_err,
        pClassicData->States_Data.d_yaw_err,
        pClassicData->States_Data.theta_L - theta_L_ref,
        pClassicData->States_Data.d_theta_L - d_theta_L_ref,
        pClassicData->States_Data.theta_R - theta_R_ref,
        pClassicData->States_Data.d_theta_R - d_theta_R_ref,
        -(pClassicData->States_Data.theta - theta_ref),
        -(pClassicData->States_Data.d_theta - d_theta_ref),
        pClassicData->Motor_Data.Left_Wheel_Motor_VEL,
        pClassicData->Motor_Data.Right_Wheel_Motor_VEL,
        pClassicData->Contronller_Data.Fw_L,
        pClassicData->Contronller_Data.Fw_R,
        (Wheel_Kalman_L.z[1] + Wheel_Kalman_R.z[1]) * 0.5f,
        (Wheel_Kalman_L.x[1] + Wheel_Kalman_R.x[1]) * 0.5f,
        pClassicData->IMU_Data.pitch,
    };
    int milli[17];
    for (uint32_t index = 0; index < 17U; ++index)
        milli[index] = (int)lroundf(values[index] * 1000.0f);

    uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,"
               "%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
               milli[0] < 0 ? '-' : ' ', abs(milli[0]) / 1000, abs(milli[0]) % 1000,
               milli[1] < 0 ? '-' : ' ', abs(milli[1]) / 1000, abs(milli[1]) % 1000,
               milli[2] < 0 ? '-' : ' ', abs(milli[2]) / 1000, abs(milli[2]) % 1000,
               milli[3] < 0 ? '-' : ' ', abs(milli[3]) / 1000, abs(milli[3]) % 1000,
               milli[4] < 0 ? '-' : ' ', abs(milli[4]) / 1000, abs(milli[4]) % 1000,
               milli[5] < 0 ? '-' : ' ', abs(milli[5]) / 1000, abs(milli[5]) % 1000,
               milli[6] < 0 ? '-' : ' ', abs(milli[6]) / 1000, abs(milli[6]) % 1000,
               milli[7] < 0 ? '-' : ' ', abs(milli[7]) / 1000, abs(milli[7]) % 1000,
               milli[8] < 0 ? '-' : ' ', abs(milli[8]) / 1000, abs(milli[8]) % 1000,
               milli[9] < 0 ? '-' : ' ', abs(milli[9]) / 1000, abs(milli[9]) % 1000,
               milli[10] < 0 ? '-' : ' ', abs(milli[10]) / 1000, abs(milli[10]) % 1000,
               milli[11] < 0 ? '-' : ' ', abs(milli[11]) / 1000, abs(milli[11]) % 1000,
               milli[12] < 0 ? '-' : ' ', abs(milli[12]) / 1000, abs(milli[12]) % 1000,
               milli[13] < 0 ? '-' : ' ', abs(milli[13]) / 1000, abs(milli[13]) % 1000,
               milli[14] < 0 ? '-' : ' ', abs(milli[14]) / 1000, abs(milli[14]) % 1000,
               milli[15] < 0 ? '-' : ' ', abs(milli[15]) / 1000, abs(milli[15]) % 1000,
               milli[16] < 0 ? '-' : ' ', abs(milli[16]) / 1000, abs(milli[16]) % 1000);
}

void Kalman_Data_Print(Classic_Data_t *pClassicData, float cal_dt) {
    /* FireWater 纯 CSV，所有值均为“已经实际送入/取自 KF”的数值，按列为：
     *  0 phiKF_L, 1 dphiKF_L, 2 L_L, 3 dL_L, 4 wheelVelKF_L,
     *  5 phiKF_R, 6 dphiKF_R, 7 L_R, 8 dL_R, 9 wheelVelKF_R,
     * 10 pKF_L,11 vKF_L,12 pKF_R,13 vKF_R,
     * 14 pKF_avg,15 vKF_avg,
     * 16 wheelLinear_L,17 wheelLinear_R,18 wheelLinear_avg,
     * 19 X_pos(K 实际使用的位移误差),20 d_x_err(K 实际使用的速度误差)。
     * phiKF/dphiKF 是 VMC 车身系后摆正，KF 不使用 pitch 数据。
     * wheelLinear 是仅用轮端角速度乘轮半径得到的线速度，不含腿项或 KF。 */
    const float p_kf_avg = (Wheel_Kalman_L.x[0] + Wheel_Kalman_R.x[0]) * 0.5f;
    const float v_kf_avg = (Wheel_Kalman_L.x[1] + Wheel_Kalman_R.x[1]) * 0.5f;
    const float wheel_linear_l =
            pClassicData->Motor_Data.Left_Wheel_Motor_VEL * WHEEL_RADIUS;
    const float wheel_linear_r =
            pClassicData->Motor_Data.Right_Wheel_Motor_VEL * WHEEL_RADIUS;
    const float values[21] = {
        pClassicData->Leg_Data.phi_0_L,
        pClassicData->Leg_Data.delta_phi_0_L,
        pClassicData->Leg_Data.L0_L,
        pClassicData->Leg_Data.d_L0_L,
        pClassicData->Motor_Data.Left_Wheel_Motor_VEL,
        pClassicData->Leg_Data.phi_0_R,
        pClassicData->Leg_Data.delta_phi_0_R,
        pClassicData->Leg_Data.L0_R,
        pClassicData->Leg_Data.d_L0_R,
        pClassicData->Motor_Data.Right_Wheel_Motor_VEL,
        Wheel_Kalman_L.x[0],
        Wheel_Kalman_L.x[1],
        Wheel_Kalman_R.x[0],
        Wheel_Kalman_R.x[1],
        p_kf_avg,
        v_kf_avg,
        wheel_linear_l,
        wheel_linear_r,
        (wheel_linear_l + wheel_linear_r) * 0.5f,
        pClassicData->States_Data.X_pos,
        pClassicData->States_Data.d_x_err,
    };

    char line[512];
    size_t used = 0U;
    for (uint32_t index = 0; index < 21U; ++index) {
        const int milli = (int)lroundf(values[index] * 1000.0f);
        const int written = snprintf(line + used, sizeof(line) - used,
                                     "%c%d.%03d%s",
                                     milli < 0 ? '-' : ' ', abs(milli) / 1000,
                                     abs(milli) % 1000,
                                     (index == 20U) ? "\r\n" : ",");
        if (written < 0 || (size_t)written >= (sizeof(line) - used)) {
            return;  // 行缓冲不足时宁可丢弃本帧，避免输出截断 CSV
        }
        used += (size_t)written;
    }
    uart_print("%s", line);
}

void State_Data_Print(Classic_Data_t *pClassicData) {
    // 计算缩放后的绝对值
    float x_pos_abs = 0.0f;
    float d_x_abs = 0.0f;
    float yaw_abs = 0.0f;
    float d_yaw_abs = 0.0f;
    float theta_l_abs = 0.0f;
    float d_theta_l_abs = 0.0f;
    float theta_r_abs = 0.0f;
    float d_theta_r_abs = 0.0f;
    float theta_abs = 0.0f;
    float d_theta_abs = 0.0f;
    float dx_err = pClassicData->States_Data.d_X - pClassicData->Target_Data.Target_X_vel;
    // 使用ARMmath库的绝对值函数
    arm_abs_f32(&pClassicData->States_Data.X_pos, &x_pos_abs, 1);
    arm_abs_f32(&dx_err, &d_x_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.yaw_err, &yaw_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.d_yaw_err, &d_yaw_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.theta_L, &theta_l_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.d_theta_L, &d_theta_l_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.theta_R, &theta_r_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.d_theta_R, &d_theta_r_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.theta, &theta_abs, 1);
    arm_abs_f32(&pClassicData->States_Data.d_theta, &d_theta_abs, 1);

    // 计算每个状态的整数部分
    int x_pos_int = (int) (pClassicData->States_Data.X_pos * 1000) / 1000;
    int d_x_int = (int) ((pClassicData->States_Data.d_X - pClassicData->Target_Data.Target_X_vel) * 1000) / 1000;
    int yaw_int = (int) (pClassicData->States_Data.yaw_err * 1000) / 1000;
    int d_yaw_int = (int) (pClassicData->States_Data.d_yaw_err * 1000) / 1000;
    int theta_l_int = (int) (pClassicData->States_Data.theta_L * 1000) / 1000;
    int d_theta_l_int = (int) (pClassicData->States_Data.d_theta_L * 1000) / 1000;
    int theta_r_int = (int) (pClassicData->States_Data.theta_R * 1000) / 1000;
    int d_theta_r_int = (int) (pClassicData->States_Data.d_theta_R * 1000) / 1000;
    int theta_int = (int) (pClassicData->States_Data.theta * 1000) / 1000;
    int d_theta_int = (int) (pClassicData->States_Data.d_theta * 1000) / 1000;

    // 计算每个状态的小数部分
    int x_pos_dec = (int) (x_pos_abs * 1000) % 1000;
    int d_x_dec = (int) (d_x_abs * 1000) % 1000;
    int yaw_dec = (int) (yaw_abs * 1000) % 1000;
    int d_yaw_dec = (int) (d_yaw_abs * 1000) % 1000;
    int theta_l_dec = (int) (theta_l_abs * 1000) % 1000;
    int d_theta_l_dec = (int) (d_theta_l_abs * 1000) % 1000;
    int theta_r_dec = (int) (theta_r_abs * 1000) % 1000;
    int d_theta_r_dec = (int) (d_theta_r_abs * 1000) % 1000;
    int theta_dec = (int) (theta_abs * 1000) % 1000;
    int d_theta_dec = (int) (d_theta_abs * 1000) % 1000;

    // 限幅后的轮端扭矩指令，使用底盘坐标，单位 N·m。
    const int fw_l_milli = (int)lroundf(pClassicData->Contronller_Data.Fw_L * 1000.0f);
    const int fw_r_milli = (int)lroundf(pClassicData->Contronller_Data.Fw_R * 1000.0f);

    // 处理符号：当整数部分为0但原始值为负时，手动输出负号
    char x_pos_sign =
            (x_pos_int == 0 && pClassicData->States_Data.X_pos < 0.0f) ? '-' : ' ';
    char d_x_sign =
            (d_x_int == 0 && dx_err < 0.0f) ? '-' : ' ';
    char yaw_sign =
            (yaw_int == 0 && pClassicData->States_Data.yaw_err < 0.0f) ? '-' : ' ';
    char d_yaw_sign =
            (d_yaw_int == 0 && pClassicData->States_Data.d_yaw_err < 0.0f) ? '-' : ' ';
    char theta_l_sign =
            (theta_l_int == 0 && pClassicData->States_Data.theta_L < 0.0f)
                ? '-'
                : ' ';
    char d_theta_l_sign =
            (d_theta_l_int == 0 && pClassicData->States_Data.d_theta_L < 0.0f)
                ? '-'
                : ' ';
    char theta_r_sign =
            (theta_r_int == 0 && pClassicData->States_Data.theta_R < 0.0f)
                ? '-'
                : ' ';
    char d_theta_r_sign =
            (d_theta_r_int == 0 && pClassicData->States_Data.d_theta_R < 0.0f)
                ? '-'
                : ' ';
    char theta_sign =
            (theta_int == 0 && pClassicData->States_Data.theta < 0.0f) ? '-' : ' ';
    char d_theta_sign =
            (d_theta_int == 0 && pClassicData->States_Data.d_theta < 0.0f)
                ? '-'
                : ' ';

    // 打印输出，手动处理负号
    uart_print("%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d,%"
               "c%d.%03d,%c%d.%03d,%c%d.%03d,%c%d.%03d\r\n",
               x_pos_sign, x_pos_int, x_pos_dec, d_x_sign, d_x_int, d_x_dec,
               yaw_sign, yaw_int, yaw_dec, d_yaw_sign, d_yaw_int, d_yaw_dec,
               theta_l_sign, theta_l_int, theta_l_dec, d_theta_l_sign,
               d_theta_l_int, d_theta_l_dec, theta_r_sign, theta_r_int,
               theta_r_dec, d_theta_r_sign, d_theta_r_int, d_theta_r_dec,
               theta_sign, theta_int, theta_dec, d_theta_sign, d_theta_int,
               d_theta_dec,
               fw_l_milli < 0 ? '-' : ' ', abs(fw_l_milli) / 1000, abs(fw_l_milli) % 1000,
               fw_r_milli < 0 ? '-' : ' ', abs(fw_r_milli) / 1000, abs(fw_r_milli) % 1000);
}
