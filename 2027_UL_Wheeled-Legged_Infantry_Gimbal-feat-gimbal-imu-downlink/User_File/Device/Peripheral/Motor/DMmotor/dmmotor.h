/**
 * @file dmmotor.h
 * @brief 达妙电机配置、控制接口与反馈数据。
 * @author Kylin-6
 * @note 原始驱动由 Kylin-6 在 PR #4 贡献，后续适配由 zzm 维护。
 */

#ifndef DMMOTOR_H
#define DMMOTOR_H

#include "bsp_can.h"
#include "daemon.h"

#include <stdint.h>

enum class Enum_DMMotor_Mode : uint8_t
{
    MIT = 1U,            ///< MIT 五参数控制
    POSITION_SPEED = 2U, ///< 位置-速度控制
    SPEED = 3U,          ///< 速度控制
    FORCE_POSITION = 4U, ///< 力位混合控制
};

struct Struct_DMMotor_Feedback
{
    uint8_t state = 0;              ///< 协议状态码，高四位解码结果。
    float position = 0.0f;          ///< 单圈位置，rad，已应用 reverse。
    float total_position = 0.0f;    ///< 按协议位置量程展开的累计位置，rad。
    float velocity = 0.0f;          ///< 速度，rad/s，已应用 reverse。
    float torque = 0.0f;            ///< 转矩，N*m，已应用 reverse。
    float mos_temperature = 0.0f;   ///< MOS 温度，摄氏度。
    float rotor_temperature = 0.0f; ///< 转子温度，摄氏度。
};

/** 同一时刻取得的运动反馈与状态；online 读取 Daemon，不等待 StatusTask。 */
struct Struct_DMMotor_Snapshot
{
    Struct_DMMotor_Feedback feedback{};
    bool online = false;
    bool requested_enabled = false;
    bool actual_enabled = false;
    bool fault = false; ///< 新鲜反馈报告非失能、非使能的协议故障状态。
    bool ready = false;
};

struct Struct_DMMotor_Diagnostics
{
    uint32_t feedback_count = 0U;
    uint32_t feedback_gap_over_5ms_count = 0U;
    uint32_t max_feedback_gap_us = 0U;
    uint32_t last_feedback_gap_ms = 0U;
    uint32_t feedback_state_change_count = 0U;
    uint32_t offline_transition_count = 0U;
    uint32_t last_offline_transition_ms = 0U;
    uint32_t enable_request_count = 0U;
    uint32_t disable_request_count = 0U;
    uint32_t enable_submit_count = 0U;
    uint32_t disable_submit_count = 0U;
};

class Class_DMMotor
{
public:
    /** @brief 初始化前显式配置失能/使能状态码，保留feedback.state原始值。
     * @param disabled 失能码。 @param enabled 使能码；其余状态仍作为故障。
     * @note 默认0/1；仅为用户明确指定的反馈编码设置，不自动推断。
     */
    void SetFeedbackStateCodes(uint8_t disabled, uint8_t enabled, uint8_t state_mask = 0U);
    /** 初始化 CAN 参数、反馈回调，并把在线守护器注册到 DaemonManager。 */
    bool Init(FDCAN_HandleTypeDef *hfdcan,
              uint8_t can_id,
              uint16_t master_id,
              Enum_DMMotor_Mode mode,
              bool reverse = false,
              float position_max = 12.5f,
              float velocity_max = 30.0f,
              float torque_max = 10.0f);
    /** 维护期望使能及故障恢复，失能先提交安全目标；1ms服务限频补交。
     *  返回软件提交状态，设备是否就绪以新反馈和恢复阶段为准。
     */
    bool RequestEnabled(bool enabled);
    /** @name 离散命令
     *  @brief true 仅表示命令已进入软件 FIFO，不代表电机执行或确认；false 时由上层决定重试。
     */
    ///@{
    bool ClearError();
    bool SetZeroPosition();
    /** 参数非法、其他模式待应答或入队失败均返回 false。 */
    bool SetMode(Enum_DMMotor_Mode mode);
    /** 仅匹配一次显式SetMode的有效应答后返回true，入队或超时均不等于确认。 */
    bool IsModeConfirmed(Enum_DMMotor_Mode mode) const;
    ///@}

    /** @name 连续控制目标
     *  @brief 更新对应 CAN 周期槽；同一总线和 ID 的旧目标会被最新值覆盖。
     *         返回值只表示软件槽是否接受目标，不代表硬件执行。
     */
    ///@{
    bool SetMIT(float position_rad,
                float velocity_rad_s,
                float kp,
                float kd,
                float torque_nm);
    bool SetPositionSpeed(float position_rad, float velocity_rad_s);
    bool SetSpeed(float speed_rad_s);
    bool SetForcePosition(float position_rad,
                          float velocity_limit_rad_s,
                          float current_limit_ratio);
    bool SetTorque(float torque_nm);

    ///@}

    /** 获取一致快照；actual_enabled 仅表示最近反馈的协议状态。 */
    Struct_DMMotor_Snapshot GetFeedbackSnapshot() const;
    Struct_DMMotor_Diagnostics GetDiagnostics() const;
    /** 由现有TIM1msTask调用，维护10ms超时和故障恢复。 */
    static void ServiceAll();

    /** 运动反馈年龄小于10ms且总线代次有效时返回true。 */
    bool IsOnline() const;
    /** 最近一帧合法反馈中的协议状态为“已使能”时返回 true。 */
    bool IsEnabled() const;
    /** 当前数据是否可用于控制；达妙驱动中等价于 IsOnline()。 */
    bool IsDataValid() const;
    /** 请求使能、在线且协议已使能时返回 true。 */
    bool IsHealthy() const;
    /** 提供只读守护器状态，供诊断层读取离线时间和状态跃迁。 */
    const Daemon &GetDaemon() const;

    Struct_DMMotor_Feedback feedback;

private:
    uint8_t disabled_state_code = 0U;
    uint8_t enabled_state_code = 1U;
    uint8_t feedback_state_mask = 0U;
    bool FeedbackHasFault(uint8_t state) const;
    static void OfflineCallback(void *context);
    static void FeedbackCallback(FDCAN_HandleTypeDef *hfdcan,
                                 uint32_t id,
                                 uint8_t *data,
                                 uint32_t len,
                                 void *context);
    bool SendModeCommand(uint8_t command);
    bool Publish(const Struct_CAN_Tx_Msg &message);
    bool PublishSafeOutput();
    void ServiceLifecycle();
    uint32_t ControlId() const;

    enum class RecoveryStage : uint8_t
    {
        IDLE,
        STOP,
        CLEAR,
        WAIT_DISABLED,
        WAIT_ENABLED,
    };

    FDCAN_HandleTypeDef *hfdcan = nullptr;
    uint8_t can_id = 0U;
    uint16_t master_id = 0U;
    volatile Enum_DMMotor_Mode mode = Enum_DMMotor_Mode::MIT;
    volatile uint32_t requested_mode = 0;
    volatile bool mode_pending = false;
    volatile bool mode_confirmed = true;
    volatile uint64_t mode_request_timestamp_us = 0;
    bool reverse = false;
    float position_max = 12.5f;
    float velocity_max = 30.0f;
    float torque_max = 10.0f;
    volatile bool requested_enabled = false;
    volatile bool lifecycle_requested = false;
    RecoveryStage recovery_stage = RecoveryStage::IDLE;
    volatile bool recovery_requested = false;
    volatile bool fault_clear_required = false;
    bool safe_output_submitted = false;
    bool lifecycle_command_submitted = false;
    uint32_t recovery_feedback_count = 0U;
    uint64_t lifecycle_retry_us = 0U;
    uint64_t lifecycle_enable_us = 0U;
    bool service_registered = false;
    Class_DMMotor *service_next = nullptr;
    static Class_DMMotor *service_head;
    bool feedback_initialized = false;
    float last_position = 0.0f;
    int32_t total_round = 0;
    volatile uint32_t feedback_count = 0U;
    volatile uint32_t feedback_gap_over_5ms_count = 0U;
    volatile uint32_t max_feedback_gap_us = 0U;
    volatile uint32_t last_feedback_gap_ms = 0U;
    volatile uint32_t feedback_state_change_count = 0U;
    volatile uint32_t offline_transition_count = 0U;
    volatile uint32_t last_offline_transition_ms = 0U;
    volatile uint32_t enable_request_count = 0U;
    volatile uint32_t disable_request_count = 0U;
    volatile uint32_t enable_submit_count = 0U;
    volatile uint32_t disable_submit_count = 0U;
    uint8_t last_feedback_state = 0U;
    bool feedback_state_seen = false;
    volatile uint64_t last_feedback_timestamp_us = 0U;
    uint32_t feedback_bus_generation = 0U;
    Daemon feedback_daemon{10U, OfflineCallback, this}; ///< 每10ms无反馈即失去控制许可。
};

#endif
