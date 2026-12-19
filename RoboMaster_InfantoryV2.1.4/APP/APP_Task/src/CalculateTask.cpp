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
#include "Log.h"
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


/* 仅限制速度绝对值增大的过程；减小绝对速度（含回零）立即进入 LQR 制动。
 * 换向时先直接减速到零，再从零按相同加速度限制建立反向速度。 */
static constexpr bool kRemoteXVelocityAccelLimitEnabled = true;
static constexpr float kRemoteXVelocityAccelLimitMps2 = 1.0f;

float angle_to_rad(float degrees);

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

namespace {

constexpr TickType_t kMotorRecoveryStepPeriod = pdMS_TO_TICKS(1);
[[maybe_unused]] constexpr TickType_t kDiagnosticPrintPeriod = pdMS_TO_TICKS(10);

class CalculateTaskRunner {
public:
    explicit CalculateTaskRunner(Classic_Data_t *data) : pClassicData(data) {}

    void Init();
    void RunCycle();
    void WaitNextPeriod();

private:
    struct CycleState {
        bool imu_snapshot_updated = false;
        bool remote_snapshot_updated = false;
        bool motor_snapshot_updated = false;
        bool lqr_switch_now = false;
        float effective_target_x_vel = 0.0f;
        float cal_dt = 0.001f;
        MotorFeedbackHealth_t motor_health = {};
        uint32_t timeout_mask = 0U;
        uint32_t driver_mask = 0U;
        uint32_t fault_bits = 0U;
        bool total_enable = false;
        bool left_length_test_active = false;
        float left_length_test_target = 0.0f;
        LqrStartupCommand_t startup_cmd = {};
        StepClimbCommand_t step_cmd = {};
        bool startup_holds_length = false;
        bool startup_before_lqr = false;
        bool stand_up = false;
        bool lqr_enabled = false;
        bool leg_pid_enabled = false;
        bool ground_detection_active = false;
        bool airborne_control_active = false;
        bool position_hold_enable = false;
        bool step_swing_enable = false;
        float gravity_tp_l = 0.0f;
        float gravity_tp_r = 0.0f;
        bool step_height_mode = false;
        bool step_wait_height = false;
        bool hold_leg_target = false;
        bool override_leg_target = false;
        float override_leg_target_m = 0.0f;
    };

    void PollSnapshots();
    void ApplySnapshots();
    bool HandleHealthAndFaults();
    void UpdateTimeStepAndShaping();
    void UpdateVmcState();
#if STARTUP_SWING_SPEED_TEST_ENABLE
    void RunStartupSwingSpeedTest();
#endif
    void UpdateEstimatorsAndCommands();
    void UpdateLegAndLqrControl();
    void UpdateGroundDetection();

    Classic_Data_t *pClassicData;
    VMC_Kinematics_t vmc_kinematics = {};
    TickType_t xLastWakeTime = 0;
    bool lqr_startup_qualified = false;
    bool landing_was_airborne = false;
    bool landing_soft_active = false;
    TickType_t landing_soft_start = 0;
    uint32_t last_cal_tick = 0;  // 使用 htim5 微秒计数器跟踪真实 dt
    /* Calculate 只读取队列快照，不直接读取 ISR/解析任务正在写的
     * 成品数据。队列均为深度 1；本轮没有新快照时继续使用上一次完整副本。 */
    IMU_ControlSnapshot_t imu_snapshot = {};
    Remote_ControlSnapshot_t remote_snapshot = {};
    Motor_ControlSnapshot_t motor_snapshot = {};
    [[maybe_unused]] TickType_t last_diagnostic_print_tick = 0;
    bool motor_recovery_started = false;
    uint32_t motor_recovery_index = 0U;
    TickType_t motor_recovery_tick = 0;
    float shaped_target_x_vel = 0.0f;
    CycleState cycle = {};
};

void CalculateTaskRunner::Init() {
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

    /* 串口 DMA 接收初始化（从 Data Task 移入）。 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
    if (huart5.hdmarx != nullptr) {
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
    }

    xLastWakeTime = xTaskGetTickCount();
}

void CalculateTaskRunner::PollSnapshots() {
    IMU_ControlSnapshot_t received_imu;
    Remote_ControlSnapshot_t received_remote;
    Motor_ControlSnapshot_t received_motor;

    if ((IMU_ControlQueueHandle != NULL) &&
        (xQueueReceive(IMU_ControlQueueHandle, &received_imu, 0) == pdPASS)) {
        imu_snapshot = received_imu;
        cycle.imu_snapshot_updated = true;
    }
    if ((Remote_ControlQueueHandle != NULL) &&
        (xQueueReceive(Remote_ControlQueueHandle, &received_remote, 0) == pdPASS)) {
        remote_snapshot = received_remote;
        cycle.remote_snapshot_updated = true;
    }
    if ((Motor_ControlQueueHandle != NULL) &&
        (xQueueReceive(Motor_ControlQueueHandle, &received_motor, 0) == pdPASS)) {
        motor_snapshot = received_motor;
        cycle.motor_snapshot_updated = true;
    }
}

void CalculateTaskRunner::ApplySnapshots() {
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

    cycle.lqr_switch_now = remote_snapshot.lqr_enable != 0U;
    if (!cycle.lqr_switch_now || pClassicData->Contronller_Data.total_enable == 0U) {
        if (lqr_startup_qualified) {
            Log_DiagNoteLqrRevoke((!cycle.lqr_switch_now ? 8U : 0U) |
                    (pClassicData->Contronller_Data.total_enable == 0U ? 16U : 0U));
        }
        lqr_startup_qualified = false;
    }

    /*
     * 对前向命令先做统一死区，再供速度环与位置保持共同使用。只在
     * PositionHold 内判断会造成 X_pos 已锁定、d_x_err 却继续追逐
     * 遥控器/转向耦合残余速度，从而松杆后缓慢爬行。
     */
    cycle.effective_target_x_vel = pClassicData->Target_Data.Target_X_vel;
    if (fabsf(cycle.effective_target_x_vel) <
        CHASSIS_POSITION_HOLD_VELOCITY_EPS_M_S) {
        cycle.effective_target_x_vel = 0.0f;
    }
    pClassicData->Target_Data.Target_X_vel = cycle.effective_target_x_vel;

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
}

bool CalculateTaskRunner::HandleHealthAndFaults() {
    /* 固定 1 ms 调度：不等待反馈事件。正常版本中，八电机反馈超时、
     * 任一驱动状态码故障、IMU 超时或遥控超时都会令底盘输出清零。
     * 四髋接线调试配置只将电机健康范围收窄为 P1~P4；这四台的超时/故障
     * 仍会清零，IMU、遥控以及遥控总使能的保护不变。 */
    cycle.motor_health = MotorFeedback_EvaluateHealth(motor_snapshot);
    for (uint32_t i = 0; i < 6U; ++i) {
        if (dm_motor_feedback_is_timeout(i)) cycle.timeout_mask |= 1U << i;
        if (motor_snapshot.driver_fault_state[i]) cycle.driver_mask |= 1U << i;
    }
    Log_DiagLatchTimeout(cycle.timeout_mask);
    Log_DiagLatchDriver(cycle.driver_mask);
    cycle.fault_bits = (cycle.motor_health.motor_feedback_fault ? 1U : 0U) |
            (imu_data_timeout_flag ? 2U : 0U) | (remote_data_timeout_flag ? 4U : 0U);
    Log_DiagLatchFault(cycle.fault_bits);
    // Log_ControlHealthDataPrint(cycle.imu_snapshot_updated, cycle.remote_snapshot_updated,
    //                            cycle.motor_snapshot_updated,
    //                            cycle.motor_health.motor_feedback_fault,
    //                            cycle.motor_health.hip_driver_fault, &motor_snapshot);
    (void)cycle.imu_snapshot_updated;
    (void)cycle.remote_snapshot_updated;
    (void)cycle.motor_snapshot_updated;

    if (!(cycle.motor_health.motor_feedback_fault || ControlInputs_HaveTimeout())) {
        motor_recovery_started = false;
        motor_recovery_index = 0U;
        dm_motor_recovery_active = 0U;
        return false;
    }

    landing_was_airborne = false;
    landing_soft_active = false;
    if (lqr_startup_qualified) {
        Log_DiagNoteLqrRevoke(cycle.fault_bits);
    }
    lqr_startup_qualified = false;
    LqrStartup_Cancel(cycle.lqr_switch_now);
    if (cycle.motor_health.motor_feedback_fault) {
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
    //     Log_StepClimbDataPrint(pClassicData, false, false,
    //                            cycle.motor_health.motor_feedback_fault,
    //                            cycle.lqr_switch_now, remote_snapshot.step_climb_enable != 0U,
    //                            true, false, cycle.timeout_mask, cycle.driver_mask);
    //     last_diagnostic_print_tick = fault_now;
    // }
    return true;
}

void CalculateTaskRunner::UpdateTimeStepAndShaping() {
    /* 计算本周期真实时间步长 (s)。 */
    const uint32_t now_tick = __HAL_TIM_GET_COUNTER(&htim5);
    cycle.cal_dt = (float)(now_tick - last_cal_tick) * 1e-6f;
    if (cycle.cal_dt <= 0.0f || cycle.cal_dt > 0.1f) cycle.cal_dt = 0.001f;  // 1ms 默认值
    last_cal_tick = now_tick;

    /* 仅绝对速度增大使用斜率限制；减速不限制，总使能关闭时清零状态。 */
    if (pClassicData->Contronller_Data.total_enable == 0U) {
        shaped_target_x_vel = 0.0f;
    } else if (kRemoteXVelocityAccelLimitEnabled) {
        shaped_target_x_vel = Chassis_RateLimitRemoteXVelocity(
                cycle.effective_target_x_vel, shaped_target_x_vel, cycle.cal_dt);
    } else {
        shaped_target_x_vel = cycle.effective_target_x_vel;
    }
    pClassicData->Target_Data.Target_X_vel = shaped_target_x_vel;

    /* CAN 电机反馈解算已完成安装坐标、零位和轮毂减速比换算；本周期
     * 只取同一份队列快照，不重复整理，后续 VMC/KF 使用的值不变。 */
    pClassicData->Motor_Data = motor_snapshot.chassis_motor_data;
}

void CalculateTaskRunner::UpdateVmcState() {
    /* 本轮四个髋电机反馈已经就绪。先完成正运动学并写入 Leg_Data，
     * 后面的 Kalman、起身判断、LQR、PID 与补偿都只使用本轮同一套腿状态。 */
    VMC_UpdateLegFeedback(pClassicData, &vmc_kinematics, cycle.cal_dt);
    VMC_ConvertLegFeedbackToWorldState(pClassicData, cycle.cal_dt);
}

#if STARTUP_SWING_SPEED_TEST_ENABLE
void CalculateTaskRunner::RunStartupSwingSpeedTest() {
    ChassisControl_ClearOutputs(pClassicData);
    pClassicData->Contronller_Data.F0_L = 0.0f;
    pClassicData->Contronller_Data.F0_R = 0.0f;
    if (remote_snapshot.total_enable != 0U && cycle.lqr_switch_now) {
        /* Channel[3] 已在遥控快照中映射到约 ±4，台架模式只取左摇杆横轴。 */
        const float target_rate =
                StartupSwing_TestTargetRate(remote_snapshot.target_y_vel / 4.0f);
        const float rate_l = pClassicData->States_Data.d_theta_L;
        if (isfinite(pClassicData->Leg_Data.L0_L) &&
            isfinite(pClassicData->States_Data.theta_L) && isfinite(rate_l)) {
            const float gravity_l = LegGravity_GetTp(pClassicData->Leg_Data.L0_L,
                                                     pClassicData->States_Data.theta_L);
            pClassicData->Contronller_Data.Tp_L = StartupSwing_TestTp(target_rate, rate_l);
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
}
#endif

void CalculateTaskRunner::UpdateEstimatorsAndCommands() {
    /* 二阶导腿角加速度使用于离地检测。 */

    /* Kalman 的控制输入必须是带方向的前向加速度；accel_h 是幅值，
     * 会在静止/转向时持续向位置状态注入正向偏置。 */
    /* KF 使用上方刚合成的地面系腿角（前摆正、后摆负）、腿长、轮端
     * 速度和 IMU 前向加速度。theta 已含 pitch，因此不可再额外叠加
     * pitch 或 pitch 角速度。 */
    WheelKalman_Update(&Wheel_Kalman_L, pClassicData->IMU_Data.accel_x, cycle.cal_dt,
                       pClassicData->States_Data.theta_L,
                       pClassicData->States_Data.d_theta_L,
                       pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.d_L0_L,
                       pClassicData->Motor_Data.Left_Wheel_Motor_VEL);
    WheelKalman_Update(&Wheel_Kalman_R, pClassicData->IMU_Data.accel_x, cycle.cal_dt,
                       pClassicData->States_Data.theta_R,
                       pClassicData->States_Data.d_theta_R,
                       pClassicData->Leg_Data.L0_R, pClassicData->Leg_Data.d_L0_R,
                       pClassicData->Motor_Data.Right_Wheel_Motor_VEL);

    /* 起身状态机（左右腿共用一个状态）。 */
    StandState_Update(cycle.cal_dt,
                      pClassicData->States_Data.theta_L,
                      pClassicData->States_Data.theta_R);
    cycle.total_enable = (remote_snapshot.total_enable != 0U);
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
    cycle.left_length_test_active =
            remote_snapshot.step_climb_enable && cycle.total_enable;
    cycle.left_length_test_target = 0.340f - 0.200f *
            fminf(fmaxf(remote_snapshot.target_y_vel / 4.0f, 0.0f), 1.0f);
#else
    cycle.left_length_test_active = false;
    cycle.left_length_test_target = 0.0f;
#endif
    cycle.startup_cmd = LqrStartup_Update(
            cycle.cal_dt, cycle.lqr_switch_now,
            cycle.total_enable && !LEG_CONTROL_TEST_MODE && !cycle.left_length_test_active,
            pClassicData->IMU_Data.pitch, pClassicData->IMU_Data.roll,
            pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.L0_R,
            pClassicData->States_Data.theta_L, pClassicData->States_Data.theta_R);
    lqr_startup_qualified = cycle.startup_cmd.allow_lqr;
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
    cycle.step_cmd = {};
    cycle.step_cmd.allow_lqr = !cycle.left_length_test_active;
    cycle.step_cmd.force_not_up = cycle.left_length_test_active;
#elif STEP_CLIMB_SWING_TEST_ENABLE || STEP_CLIMB_CONTROL_ENABLE
    const bool step_detection_enabled = (remote_snapshot.step_climb_enable != 0U);
    cycle.step_cmd = StepClimb_Update(
            cycle.cal_dt, step_detection_enabled, cycle.total_enable,
            cycle.startup_cmd.allow_lqr && !cycle.startup_cmd.hold_short_length,
            StandState_IsUp(),
            pClassicData->Leg_Data.L0_L, pClassicData->Leg_Data.L0_R,
            pClassicData->States_Data.theta_L, pClassicData->States_Data.theta_R,
            pClassicData->Target_Data.Target_LegLong,
            STEP_CLIMB_SWING_TEST_ENABLE != 0,
            STEP_CLIMB_NO_LQR_TEST_ENABLE != 0);
#else
    cycle.step_cmd = {};
    cycle.step_cmd.allow_lqr = true;
#endif
    cycle.startup_holds_length = cycle.startup_cmd.hold_short_length;
    cycle.startup_before_lqr = cycle.startup_holds_length && !cycle.startup_cmd.allow_lqr;
    if (cycle.startup_before_lqr || cycle.step_cmd.force_not_up) {
        StandState_ForceNotUp();
    }
#if LEG_CONTROL_TEST_MODE
    cycle.stand_up = true;
#else
    cycle.stand_up = StandState_IsUp();
#endif
}

void CalculateTaskRunner::UpdateLegAndLqrControl() {
    /* LQR 仅在遥控器开关打开时运行；关闭时清零，避免沿用旧输出。 */
    pClassicData->Contronller_Data.Fw_L = 0.0f;
    pClassicData->Contronller_Data.Fw_R = 0.0f;
    pClassicData->Contronller_Data.Tp_L = 0.0f;
    pClassicData->Contronller_Data.Tp_R = 0.0f;

    /* 左右腿按各自实际 L0 查询实车定义下的角度目标（rad）。 */
    theta_L_ref = LegAngleTarget_GetTheta(pClassicData->Leg_Data.L0_L);
    theta_R_ref = LegAngleTarget_GetTheta(pClassicData->Leg_Data.L0_R);

    cycle.lqr_enabled =
            cycle.lqr_switch_now && cycle.startup_cmd.allow_lqr && cycle.step_cmd.allow_lqr;
    /* CH7 关闭时旋钮直接控制腿长。CH7 打开后，等待姿态门限或起身被
     * 拦截时不给腿输出，防止旋钮在起身尚未获准时驱动腿。 */
#if STARTUP_SWING_CONTROL_ENABLE
    cycle.leg_pid_enabled = cycle.total_enable &&
            (!cycle.lqr_switch_now || cycle.startup_holds_length ||
             cycle.startup_cmd.allow_lqr || LEG_CONTROL_TEST_MODE ||
             cycle.left_length_test_active);
#else
    // 非实验起身流程保留正常旋钮腿长控制，不因LQR尚未放行而关闭腿长PID。
    cycle.leg_pid_enabled = cycle.total_enable;
#endif

    cycle.ground_detection_active = false;
    cycle.airborne_control_active = false;
#if GROUND_DETECTION_ENABLE || GROUND_DETECTION_OBSERVE_ENABLE
    /* 离地检测只在正常起身工作角内运行。角度仅作为运行门限；真正的
     * 离地判据仍是左右腿各自的法向力 Fn 及原有连续确认时间。 */
    cycle.ground_detection_active =
            cycle.total_enable && cycle.lqr_enabled && cycle.stand_up &&
            (fabsf(pClassicData->States_Data.theta_L) <
             STAND_UP_ENTER_ANGLE_ABS_RAD) &&
            (fabsf(pClassicData->States_Data.theta_R) <
             STAND_UP_ENTER_ANGLE_ABS_RAD);
#if GROUND_DETECTION_ENABLE
    cycle.airborne_control_active =
            cycle.ground_detection_active &&
            (GroundDetection_IsAirborne() != 0U);
#endif
    /* 仅在有效检测门控下识别双离地到接地，避免失能误触发。 */
#if GROUND_DETECTION_ENABLE && !LEG_CONTROL_TEST_MODE
    if (!cycle.ground_detection_active) {
        landing_was_airborne = false;
        landing_soft_active = false;
    } else if (cycle.airborne_control_active) {
        landing_was_airborne = true;
        landing_soft_active = false;
    } else if (landing_was_airborne) {
        landing_was_airborne = false;
        landing_soft_active = true;
        landing_soft_start = xTaskGetTickCount();
    }
    if (landing_soft_active &&
        xTaskGetTickCount() - landing_soft_start >=
                pdMS_TO_TICKS(GROUND_LANDING_SOFT_TIME_MS)) {
        landing_soft_active = false;
    }
#endif
#endif

    /* 空中腿角目标为地面系竖直；接地使用腿长偏置表。 */
    if (cycle.airborne_control_active) {
        theta_L_ref = 0.0f;
        theta_R_ref = 0.0f;
    }
    cycle.position_hold_enable =
            cycle.leg_pid_enabled && cycle.lqr_enabled && cycle.stand_up &&
            !cycle.airborne_control_active;
    ChassisLongitudinalState_Update(
            pClassicData, Wheel_Kalman_L.x[0], Wheel_Kalman_R.x[0],
            Wheel_Kalman_L.x[1], Wheel_Kalman_R.x[1],
            cycle.position_hold_enable);
    ChassisYawState_Update(pClassicData, cycle.position_hold_enable);

    /* LQR 使能需满足腿长启动保护，并用左右实际腿长均值查表。 */
    if (cycle.lqr_enabled) {
        const float average_leg_length =
                (pClassicData->Leg_Data.L0_L + pClassicData->Leg_Data.L0_R) * 0.5f;
        const float scheduled_leg_length = average_leg_length;
        K_Fixed_Leg_t scheduled_gain;
        LQR_K_GetInterpolated(scheduled_leg_length, scheduled_gain);
        LQR_K_CalculateWithGain(pClassicData, scheduled_gain,
                                theta_ref, d_theta_ref,
                                theta_L_ref, d_theta_L_ref,
                                theta_R_ref, d_theta_R_ref,
                                cycle.airborne_control_active);
    }
    /* LQR 自己负责不经 VMC 的轮端虚拟力 Fw 限幅。 */
    LQR_LimitWheelForces(pClassicData);

    cycle.step_swing_enable = !LEG_CONTROL_TEST_MODE && cycle.step_cmd.swing_pid_enable;
    /* 从自动收腿开始，两侧按当前腿形持续补偿自重。
     * 补偿是前馈，起身摆腿速度环仍由各自的短腿到位条件独立放行。 */
#if LEG_GRAVITY_COMPENSATION_ENABLE
#if LEG_CONTROL_TEST_MODE
    if (cycle.leg_pid_enabled) {
        cycle.gravity_tp_r = LegGravity_GetTp(pClassicData->Leg_Data.L0_R,
                                              pClassicData->States_Data.theta_R);
    }
#else
    if (cycle.leg_pid_enabled &&
        (cycle.stand_up || cycle.startup_holds_length || cycle.step_swing_enable)) {
        cycle.gravity_tp_l = LegGravity_GetTp(pClassicData->Leg_Data.L0_L,
                                              pClassicData->States_Data.theta_L);
    }
    if (cycle.leg_pid_enabled &&
        (cycle.stand_up || cycle.startup_holds_length || cycle.step_swing_enable)) {
        cycle.gravity_tp_r = LegGravity_GetTp(pClassicData->Leg_Data.L0_R,
                                              pClassicData->States_Data.theta_R);
    }
#endif
#endif

    // 台阶模式仅在已起身等待检测时强制最长；动作和短腿恢复仍按原状态机。
    cycle.step_height_mode =
            STEP_CLIMB_CONTROL_ENABLE && remote_snapshot.step_climb_enable != 0U;
    cycle.step_wait_height = cycle.step_height_mode && cycle.stand_up && cycle.lqr_enabled &&
                             StepClimb_GetState() == STEP_CLIMB_ARMED;
    cycle.hold_leg_target =
            cycle.startup_holds_length || cycle.step_cmd.override_leg_length;
#if LEG_CONTROL_TEST_MODE
    cycle.override_leg_target = false;
    cycle.override_leg_target_m = 0.0f;
#else
    /* 离地是并行控制覆盖：不关闭 LQR 或任何补偿，只将腿长目标设为
     * 最长基础目标（非台阶模式再由腿控限到330mm）。该状态来自上一拍在起身工作角内完成确认的 Fn 结果。 */
    cycle.override_leg_target =
            cycle.airborne_control_active || cycle.hold_leg_target || cycle.step_wait_height;
    cycle.override_leg_target_m = GROUND_DETECTION_LEG_TARGET_M;
    if (cycle.startup_holds_length) {
        cycle.override_leg_target_m = cycle.startup_cmd.leg_length_target_m;
    } else if (cycle.step_cmd.override_leg_length) {
        cycle.override_leg_target_m = cycle.step_cmd.leg_length_target_m;
    }
#endif
    LegControl_Update(pClassicData, cycle.cal_dt, cycle.stand_up, cycle.leg_pid_enabled,
                      cycle.lqr_enabled, cycle.airborne_control_active,
                      cycle.step_height_mode, remote_snapshot.leg_length_channel,
                      cycle.override_leg_target, cycle.override_leg_target_m,
                      cycle.hold_leg_target,
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
                      cycle.left_length_test_active, cycle.left_length_test_target,
#else
                      false, 0.0f,
#endif
                      cycle.startup_before_lqr || cycle.step_cmd.step_length_pid,
                      cycle.step_swing_enable, cycle.step_swing_enable,
                      cycle.step_swing_enable, cycle.step_cmd.swing_target_rad,
                      landing_soft_active ? -GROUND_LANDING_SOFT_OFFSET_M : 0.0f);

#if STARTUP_SWING_CONTROL_ENABLE
    pClassicData->Contronller_Data.Tp_L += StartupSwing_CalculateTp(
            cycle.leg_pid_enabled && cycle.startup_cmd.swing_left_enable,
            cycle.startup_cmd.swing_error_l_rad,
            pClassicData->States_Data.d_theta_L);
    pClassicData->Contronller_Data.Tp_R += StartupSwing_CalculateTp(
            cycle.leg_pid_enabled && cycle.startup_cmd.swing_right_enable,
            cycle.startup_cmd.swing_error_r_rad,
            pClassicData->States_Data.d_theta_R);
#endif

    /* 以当前腿形的雅可比、F0 和重力补偿计算 Tp 可用范围，保证任一
     * 髋关节不因 Tp 而超过额定 20 Nm。 */
    VMC_LimitVirtualPitchTorqueByJointCapacity(
            pClassicData, &vmc_kinematics,
            pClassicData->Contronller_Data.F0_L,
            pClassicData->Contronller_Data.F0_R,
            cycle.gravity_tp_l, cycle.gravity_tp_r);
    /* VMC 力矩分配。 */
    VMC_MapForceToJointTorques(
            pClassicData, &vmc_kinematics,
            pClassicData->Contronller_Data.F0_L,
            pClassicData->Contronller_Data.F0_R,
            pClassicData->Contronller_Data.Tp_L + cycle.gravity_tp_l,
            pClassicData->Contronller_Data.Tp_R + cycle.gravity_tp_r);

    /* VMC 后只限髋关节实际扭矩；轮力 Fw 不属于 VMC。 */
    VMC_LimitJointTorques(pClassicData);
#if STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE
    if (cycle.left_length_test_active) {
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
}

void CalculateTaskRunner::UpdateGroundDetection() {
    /* 离地检测使用本轮最终 F0 与真正送入 VMC 的 Tp。
     * GroundDetection_Update 内部只剔除弹簧内部抵消项，并完成滤波、
     * 迟滞及连续拍确认；不再用上一轮命令或重复叠加重力补偿。 */
#if GROUND_DETECTION_ENABLE || GROUND_DETECTION_OBSERVE_ENABLE
    if (cycle.ground_detection_active) {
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
    if (cycle.ground_detection_active && GroundDetection_IsAirborne()) {
        pClassicData->Contronller_Data.Fw_L = 0.0f;
        pClassicData->Contronller_Data.Fw_R = 0.0f;
    }
#endif
#endif
}

void CalculateTaskRunner::RunCycle() {
    cycle = CycleState{};
    PollSnapshots();
    ApplySnapshots();
    if (HandleHealthAndFaults()) {
        return;
    }
    UpdateTimeStepAndShaping();
    UpdateVmcState();
#if STARTUP_SWING_SPEED_TEST_ENABLE
    RunStartupSwingSpeedTest();
    return;
#endif
    UpdateEstimatorsAndCommands();
    UpdateLegAndLqrControl();
    UpdateGroundDetection();

    /* 周期末尾诊断入口。取消注释时每次只选一种 CSV。 */
    // const TickType_t now = xTaskGetTickCount();
    // if (now - last_diagnostic_print_tick >= kDiagnosticPrintPeriod) {
    //     Log_MotorDataPrint(pClassicData);        // 四髋电机与轮速，14 列
    //     Log_LegDataPrint(pClassicData);          // 腿长、腿角和导数，10 列
    //     Log_LegLengthPidDataPrint(pClassicData); // 腿长跟踪及力输出，7 列
    //     Log_ImuDataPrint(pClassicData);          // 底盘 IMU 和云台 Yaw，12 列
    //     Log_GroundDetectionDataPrint(pClassicData, cycle.ground_detection_active); // 15 列
    //     Log_StateDataPrint(pClassicData);        // 底盘状态和轮端力矩，12 列
    //     Log_LqrStateDataPrint(pClassicData);     // LQR 输入输出，17 列
    //     Log_KalmanDataPrint(pClassicData, cycle.cal_dt); // 轮腿速度估计，21 列
    //     Log_StepClimbLegLengthTestDataPrint(pClassicData, cycle.left_length_test_target); // 3 列
    //     Log_StepClimbSwingTestDataPrint(pClassicData, cycle.step_cmd.swing_target_rad); // 2 列
    //     Log_StepClimbDataPrint(pClassicData, cycle.lqr_enabled, lqr_startup_qualified,
    //                            cycle.motor_health.motor_feedback_fault, cycle.lqr_switch_now,
    //                            remote_snapshot.step_climb_enable != 0U, false,
    //                            landing_soft_active, cycle.timeout_mask, cycle.driver_mask); // 综合诊断，53 列
    //     last_diagnostic_print_tick = now;
    // }

    /* 拨弹固定速度测试：单位为输出轴 rad/s，直接修改此数值即可。 */
    pClassicData->Contronller_Data.Feeder_Speed_Command_Rad_S = 0.0f;
}

void CalculateTaskRunner::WaitNextPeriod() {
    xEventGroupSetBits(ControlEventGroup, Calculate_OK_BIT);
    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
}

}  // namespace

void CaculateTask(void *pvParameters) {
    CalculateTaskRunner runner(static_cast<Classic_Data_t *>(pvParameters));
    runner.Init();
    for (;;) {
        runner.RunCycle();
        runner.WaitNextPeriod();
    }
}

/**
 * @brief 将角度（度）转换为弧度
 * @param degrees 输入角度值（度）
 * @return float 转换后的弧度值
 */
float angle_to_rad(float degrees) { return degrees * (PI / 180.0f); }
