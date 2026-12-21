/**
 * @file dmmotor.cpp
 * @brief 达妙电机控制帧编码、反馈解析与模式切换。
 * @author Kylin-6
 * @note 原始驱动由 Kylin-6 在 PR #4 贡献，后续适配由 zzm 维护。
 */

/* Includes ------------------------------------------------------------------*/

#include "dmmotor.h"
#include "alg_basic.h"
#include "sys_timestamp.h"

#include <string.h>
#include <cmath>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/** 控制模式通过 CAN ID 偏移区分；参数读写使用独立的 0x7FF 标准帧。 */
static constexpr uint32_t DM_SPEED_MODE_ID_OFFSET = 0x200U;
static constexpr uint32_t DM_POSITION_SPEED_MODE_ID_OFFSET = 0x100U;
static constexpr uint32_t DM_FORCE_POSITION_MODE_ID_OFFSET = 0x300U;
static constexpr uint32_t DM_PARAMETER_ID = 0x7FFU;
static constexpr uint64_t DM_MODE_TIMEOUT_US = 250000; ///< 模式切换应答等待上限，单位 us。
static constexpr uint8_t DM_CMD_ENABLE = 0xFCU;
static constexpr uint8_t DM_CMD_DISABLE = 0xFDU;
static constexpr uint8_t DM_CMD_ZERO_POSITION = 0xFEU;
static constexpr uint8_t DM_CMD_CLEAR_ERROR = 0xFBU;
static constexpr uint32_t DM_FEEDBACK_GAP_WARNING_US = 5000U;
static constexpr float DM_KP_MIN = 0.0f;
static constexpr float DM_KP_MAX = 500.0f;
static constexpr float DM_KD_MIN = 0.0f;
static constexpr float DM_KD_MAX = 5.0f;

Class_DMMotor *Class_DMMotor::service_head = nullptr;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 在 CAN 接收中断中处理模式写入应答或运动反馈。
 * @note master_id 是主控接收 ID，数据首字节低 4 位还需匹配电机 can_id。
 */
void Class_DMMotor::FeedbackCallback(FDCAN_HandleTypeDef *callback_hfdcan,
                                     uint32_t id,
                                     uint8_t *data,
                                     uint32_t len,
                                     void *context)
{
    Class_DMMotor *motor = (Class_DMMotor *)context;
    if (motor == nullptr || data == nullptr || len != 8U ||
        motor->hfdcan != callback_hfdcan || motor->master_id != id ||
        (data[0] & 0x0FU) != (motor->can_id & 0x0FU))
    {
        return;
    }

    if (motor->mode_pending &&
        SYS_Timestamp.Get_Now_Microsecond() - motor->mode_request_timestamp_us >= DM_MODE_TIMEOUT_US)
    {
        motor->mode_pending = false;
    }

    /** 参数应答与运动反馈共用接收入口，先识别 0x55 写入操作和 0x0A 模式参数。 */
    if (motor->requested_mode != 0U &&
        data[1] == 0U && data[2] == 0x55U && data[3] == 0x0AU)
    {
        uint32_t returned_mode;
        memcpy(&returned_mode, &data[4], sizeof(returned_mode));
        if (returned_mode >= 1 && returned_mode <= 4)
        {
            /** 只有未超时且值匹配的应答才更新本地模式。 */
            if (motor->mode_pending && returned_mode == motor->requested_mode)
            {
                motor->mode = (Enum_DMMotor_Mode)returned_mode;
                motor->mode_confirmed = true;
                __DMB();
                motor->mode_pending = false;
            }
        }
        /** 参数应答无论是否过期或值合法，都不作为运动反馈解码或喂狗。 */
        return;
    }

    /** 运动反馈布局：状态/ID 各 4 位，位置 16 位，速度与转矩各 12 位，末尾为两路温度。 */
    const uint8_t state = (data[0] >> 4) & 0x0FU;
    const uint64_t now_us = SYS_Timestamp.Get_Now_Microsecond();
    if (motor->last_feedback_timestamp_us != 0U)
    {
        const uint64_t gap_us_64 = now_us - motor->last_feedback_timestamp_us;
        const uint32_t gap_us = gap_us_64 > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(gap_us_64);
        if (gap_us > motor->max_feedback_gap_us)
        {
            motor->max_feedback_gap_us = gap_us;
        }
        if (gap_us >= DM_FEEDBACK_GAP_WARNING_US)
        {
            motor->feedback_gap_over_5ms_count++;
            motor->last_feedback_gap_ms = HAL_GetTick();
        }
    }
    motor->last_feedback_timestamp_us = now_us;
    motor->feedback_bus_generation = BSP_CAN_GetRecoveryGeneration(motor->hfdcan);
    motor->feedback_count++;
    if (!motor->feedback_state_seen || motor->last_feedback_state != state)
    {
        motor->last_feedback_state = state;
        motor->feedback_state_seen = true;
        motor->feedback_state_change_count++;
    }
    motor->feedback.state = state;
    if (motor->FeedbackHasFault(state))
    {
        motor->fault_clear_required = true;
        motor->recovery_requested = true;
    }
    const float decoded_position =
        Basic_Math_Int_To_Float((data[1] << 8) | data[2], 0, 0xFFFF,
                                -motor->position_max, motor->position_max);
    const float direction = motor->reverse ? -1.0f : 1.0f;

    /**
     * 按位置协议量程展开连续位置：跨界周期为 2 * position_max，不是固定的 2π。
     * 相邻有效反馈间的真实位移需小于 position_max；首帧保留电机上报位置，不自动归零。
     */
    if (!motor->feedback_initialized)
    {
        motor->last_position = decoded_position;
        motor->feedback_initialized = true;
    }
    else if (decoded_position - motor->last_position > motor->position_max)
    {
        --motor->total_round;
    }
    else if (decoded_position - motor->last_position < -motor->position_max)
    {
        ++motor->total_round;
    }

    /** 先在电机原始方向上判断跨界，再统一位置、速度和转矩的逻辑正方向。 */
    motor->last_position = decoded_position;
    motor->feedback.position = direction * decoded_position;
    motor->feedback.total_position = direction *
                            (decoded_position +
                             motor->total_round * 2.0f * motor->position_max);
    motor->feedback.velocity = direction *
                      Basic_Math_Int_To_Float((data[3] << 4) | (data[4] >> 4), 0, 0xFFF,
                                              -motor->velocity_max, motor->velocity_max);
    motor->feedback.torque = direction *
                    Basic_Math_Int_To_Float(((data[4] & 0x0FU) << 8) | data[5], 0, 0xFFF,
                                            -motor->torque_max, motor->torque_max);
    motor->feedback.mos_temperature = data[6];
    motor->feedback.rotor_temperature = data[7];
    /* 只有完整通过 ID、长度和节点校验的反馈帧才能刷新在线状态。 */
    motor->feedback_daemon.Feed();
}

void Class_DMMotor::SetFeedbackStateCodes(uint8_t disabled, uint8_t enabled, uint8_t state_mask)
{
    disabled_state_code = disabled;
    enabled_state_code = enabled;
    feedback_state_mask = state_mask;
}

bool Class_DMMotor::FeedbackHasFault(uint8_t state) const
{
    // 保留原始反馈状态，只在故障判断时剔除旧控制ID占用的位。
    const uint8_t decoded = state & static_cast<uint8_t>(~feedback_state_mask);
    return decoded != (disabled_state_code & static_cast<uint8_t>(~feedback_state_mask)) &&
           decoded != (enabled_state_code & static_cast<uint8_t>(~feedback_state_mask));
}

void Class_DMMotor::OfflineCallback(void *context)
{
    Class_DMMotor *motor = static_cast<Class_DMMotor *>(context);
    const uint64_t now_us = SYS_Timestamp.Get_Now_Microsecond();
    if (now_us < motor->last_feedback_timestamp_us ||
        now_us - motor->last_feedback_timestamp_us < 10000U)
    {
        return;
    }
    motor->offline_transition_count++;
    motor->last_offline_transition_ms = HAL_GetTick();
    motor->recovery_requested = true;
}

void Class_DMMotor::ServiceAll()
{
    for (Class_DMMotor *motor = service_head; motor != nullptr; motor = motor->service_next)
    {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        motor->ServiceLifecycle();
        __DMB();
        __set_PRIMASK(primask);
    }
}

void Class_DMMotor::ServiceLifecycle()
{
    const uint64_t now_us = SYS_Timestamp.Get_Now_Microsecond();
    const auto snapshot = GetFeedbackSnapshot();
    const bool enable_timeout = recovery_stage == RecoveryStage::WAIT_ENABLED &&
                                lifecycle_command_submitted && !feedback_initialized &&
                                now_us - lifecycle_enable_us >= 10000U;
    if ((feedback_initialized && (!snapshot.online || snapshot.fault)) || enable_timeout)
    {
        recovery_requested = true;
        fault_clear_required = fault_clear_required || snapshot.fault;
    }
    if (recovery_requested)
    {
        if (recovery_stage == RecoveryStage::IDLE || recovery_stage == RecoveryStage::WAIT_ENABLED)
        {
            recovery_stage = RecoveryStage::STOP;
            safe_output_submitted = false;
            lifecycle_retry_us = 0U;
        }
        recovery_requested = false;
    }
    if (recovery_stage == RecoveryStage::IDLE || !BSP_CAN_IsBusReady(hfdcan))
    {
        return;
    }
    if (recovery_stage == RecoveryStage::WAIT_ENABLED && snapshot.online && !snapshot.fault &&
        snapshot.actual_enabled && feedback_count != recovery_feedback_count && lifecycle_command_submitted)
    {
        recovery_stage = RecoveryStage::IDLE;
        return;
    }
    if (recovery_stage == RecoveryStage::WAIT_DISABLED && snapshot.online && !snapshot.fault &&
        feedback_count != recovery_feedback_count && snapshot.feedback.state == disabled_state_code)
    {
        lifecycle_retry_us = 0U;
    }
    if (now_us < lifecycle_retry_us)
    {
        return;
    }
    lifecycle_retry_us = now_us + 10000U;
    switch (recovery_stage)
    {
    case RecoveryStage::STOP:
        if (!safe_output_submitted)
        {
            safe_output_submitted = PublishSafeOutput();
        }
        if (safe_output_submitted && SendModeCommand(DM_CMD_DISABLE))
        {
            lifecycle_command_submitted = true;
            recovery_feedback_count = feedback_count;
            recovery_stage = fault_clear_required ? RecoveryStage::CLEAR : RecoveryStage::WAIT_DISABLED;
            lifecycle_retry_us = 0U;
        }
        break;
    case RecoveryStage::CLEAR:
        if (SendModeCommand(DM_CMD_CLEAR_ERROR))
        {
            fault_clear_required = false;
            recovery_feedback_count = feedback_count;
            recovery_stage = RecoveryStage::WAIT_DISABLED;
            lifecycle_retry_us = now_us + 100000U;
        }
        break;
    case RecoveryStage::WAIT_DISABLED:
        if (snapshot.online && !snapshot.fault && feedback_count != recovery_feedback_count &&
            snapshot.feedback.state == disabled_state_code)
        {
            if (requested_enabled && mode_confirmed && !mode_pending && SendModeCommand(DM_CMD_ENABLE))
            {
                lifecycle_command_submitted = true;
                lifecycle_enable_us = now_us;
                recovery_feedback_count = feedback_count;
                recovery_stage = RecoveryStage::WAIT_ENABLED;
            }
        }
        else if (snapshot.fault && feedback_count != recovery_feedback_count)
        {
            recovery_stage = RecoveryStage::CLEAR;
        }
        else if (!snapshot.online || snapshot.actual_enabled)
        {
            if (SendModeCommand(DM_CMD_DISABLE))
            {
                recovery_feedback_count = feedback_count;
            }
        }
        break;
    case RecoveryStage::WAIT_ENABLED:
        if (snapshot.online && !snapshot.fault && snapshot.actual_enabled &&
            feedback_count != recovery_feedback_count)
        {
            recovery_stage = RecoveryStage::IDLE;
        }
        else if ((snapshot.online || (!feedback_initialized && !lifecycle_command_submitted)) &&
                 !snapshot.fault && requested_enabled && mode_confirmed && !mode_pending)
        {
            if (SendModeCommand(DM_CMD_ENABLE))
            {
                lifecycle_command_submitted = true;
                lifecycle_enable_us = now_us;
                recovery_feedback_count = feedback_count;
            }
        }
        break;
    case RecoveryStage::IDLE:
        break;
    }
}

/**
 * @brief 发送使能、失能、清错或置零命令：前 7 字节固定为 0xFF，末字节为命令码。
 * @return 命令是否成功入队，不代表电机已执行。
 */
bool Class_DMMotor::SendModeCommand(uint8_t command)
{
    Struct_CAN_Tx_Msg message{};
    message.hfdcan = hfdcan;
    message.id = ControlId();
    message.len = 8U;
    memset(message.data, 0xFF, 7U);
    message.data[7] = command;
    const bool submitted = CAN_Tx_Submit(&message);
    if (submitted)
    {
        if (command == DM_CMD_ENABLE)
        {
            enable_submit_count++;
        }
        else if (command == DM_CMD_DISABLE)
        {
            disable_submit_count++;
        }
    }
    return submitted;
}

/**
 * @brief 保存通信和量程配置，注册以 master_id 为接收 ID 的反馈回调。
 * @note position_max、velocity_max、torque_max 分别为 rad、rad/s、N*m 的正向量程，
 *       必须与电机端配置一致；motor_mode 只设置本地初始模式，不会向电机发送切换命令。
 * @return true 回调注册成功；false 参数非法或接收 ID 注册失败。
 */
bool Class_DMMotor::Init(FDCAN_HandleTypeDef *motor_hfdcan,
                         uint8_t motor_can_id,
                         uint16_t motor_master_id,
                         Enum_DMMotor_Mode motor_mode,
                         bool motor_reverse,
                         float motor_position_max,
                         float motor_velocity_max,
                         float motor_torque_max)
{
    if (motor_hfdcan == nullptr || motor_master_id > 0x7FFU ||
        static_cast<uint8_t>(motor_mode) < 1U || static_cast<uint8_t>(motor_mode) > 4U)
    {
        return false;
    }

    if (Basic_Math_Is_Invalid_Float(motor_position_max) || motor_position_max <= 0.0f ||
        Basic_Math_Is_Invalid_Float(motor_velocity_max) || motor_velocity_max <= 0.0f ||
        Basic_Math_Is_Invalid_Float(motor_torque_max) || motor_torque_max <= 0.0f)
    {
        return false;
    }

    hfdcan = motor_hfdcan;
    can_id = motor_can_id;
    master_id = motor_master_id;
    mode = motor_mode;
    reverse = motor_reverse;
    position_max = motor_position_max;
    velocity_max = motor_velocity_max;
    torque_max = motor_torque_max;
    if (!BSP_CAN_RegisterCallback(master_id, hfdcan, FeedbackCallback, this))
    {
        return false;
    }
    /* 对象为静态生命周期，可安全交由固定容量管理器长期保存地址。 */
    if (!DaemonManager::Register(feedback_daemon))
    {
        return false;
    }
    if (!service_registered)
    {
        service_next = service_head;
        service_head = this;
        service_registered = true;
    }
    return true;
}

Struct_DMMotor_Snapshot Class_DMMotor::GetFeedbackSnapshot() const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    Struct_DMMotor_Snapshot snapshot;
    snapshot.feedback = feedback;
    const uint64_t now_us = SYS_Timestamp.Get_Now_Microsecond();
    snapshot.online = feedback_initialized && now_us >= last_feedback_timestamp_us &&
                      now_us - last_feedback_timestamp_us < 10000U &&
                      BSP_CAN_IsBusReady(hfdcan) &&
                      feedback_bus_generation == BSP_CAN_GetRecoveryGeneration(hfdcan);
    snapshot.requested_enabled = requested_enabled;
    snapshot.actual_enabled = snapshot.feedback.state == enabled_state_code;
    snapshot.fault = snapshot.online && FeedbackHasFault(snapshot.feedback.state);
    snapshot.ready = snapshot.requested_enabled && snapshot.online &&
                     snapshot.actual_enabled && !snapshot.fault && feedback_initialized &&
                     recovery_stage == RecoveryStage::IDLE && !recovery_requested && mode_confirmed && !mode_pending;
    __DMB();
    if (primask == 0U) { __enable_irq(); }
    return snapshot;
}

Struct_DMMotor_Diagnostics Class_DMMotor::GetDiagnostics() const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    Struct_DMMotor_Diagnostics diagnostics;
    diagnostics.feedback_count = feedback_count;
    diagnostics.feedback_gap_over_5ms_count = feedback_gap_over_5ms_count;
    diagnostics.max_feedback_gap_us = max_feedback_gap_us;
    diagnostics.last_feedback_gap_ms = last_feedback_gap_ms;
    diagnostics.feedback_state_change_count = feedback_state_change_count;
    diagnostics.offline_transition_count = offline_transition_count;
    diagnostics.last_offline_transition_ms = last_offline_transition_ms;
    diagnostics.enable_request_count = enable_request_count;
    diagnostics.disable_request_count = disable_request_count;
    diagnostics.enable_submit_count = enable_submit_count;
    diagnostics.disable_submit_count = disable_submit_count;
    __DMB();
    if (primask == 0U) { __enable_irq(); }
    return diagnostics;
}

bool Class_DMMotor::IsOnline() const
{
    return GetFeedbackSnapshot().online;
}

bool Class_DMMotor::IsEnabled() const
{
    return GetFeedbackSnapshot().actual_enabled;
}

bool Class_DMMotor::IsDataValid() const
{
    return IsOnline();
}

bool Class_DMMotor::IsHealthy() const
{
    return GetFeedbackSnapshot().ready;
}

const Daemon &Class_DMMotor::GetDaemon() const
{
    return feedback_daemon;
}

/** @brief 按本地记录的模式选择管理命令的发送 ID；切换待应答期间仍使用原模式。 */
uint32_t Class_DMMotor::ControlId() const
{
    switch (mode)
    {
    case Enum_DMMotor_Mode::POSITION_SPEED:
        return DM_POSITION_SPEED_MODE_ID_OFFSET + can_id;
    case Enum_DMMotor_Mode::SPEED:
        return DM_SPEED_MODE_ID_OFFSET + can_id;
    case Enum_DMMotor_Mode::FORCE_POSITION:
        return DM_FORCE_POSITION_MODE_ID_OFFSET + can_id;
    case Enum_DMMotor_Mode::MIT:
    default:
        return can_id;
    }
}

bool Class_DMMotor::RequestEnabled(bool enabled)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!lifecycle_requested || requested_enabled != enabled)
    {
        requested_enabled = enabled;
        if (enabled)
        {
            enable_request_count++;
        }
        else
        {
            disable_request_count++;
        }
        lifecycle_requested = true;
        lifecycle_retry_us = 0U;
        if (!enabled)
        {
            recovery_stage = RecoveryStage::STOP;
            safe_output_submitted = false;
            lifecycle_command_submitted = false;
        }
        else if (recovery_stage == RecoveryStage::IDLE)
        {
            recovery_stage = RecoveryStage::WAIT_ENABLED;
            recovery_feedback_count = feedback_count;
            if (BSP_CAN_IsBusReady(hfdcan))
            {
                lifecycle_command_submitted = SendModeCommand(DM_CMD_ENABLE);
                lifecycle_enable_us = SYS_Timestamp.Get_Now_Microsecond();
            }
        }
    }
    ServiceLifecycle();
    const bool submitted = recovery_stage == RecoveryStage::IDLE ||
                           (lifecycle_command_submitted &&
                            (recovery_stage == RecoveryStage::WAIT_DISABLED ||
                             recovery_stage == RecoveryStage::WAIT_ENABLED));
    __DMB();
    __set_PRIMASK(primask);
    return submitted;
}

bool Class_DMMotor::PublishSafeOutput()
{
    switch (mode)
    {
    case Enum_DMMotor_Mode::MIT:
        return SetMIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    case Enum_DMMotor_Mode::SPEED:
        return SetSpeed(0.0f);
    case Enum_DMMotor_Mode::POSITION_SPEED:
        return SetPositionSpeed(feedback.position, 0.0f);
    case Enum_DMMotor_Mode::FORCE_POSITION:
        return SetForcePosition(feedback.position, 0.0f, 0.0f);
    }
    return false;
}

bool Class_DMMotor::ClearError()
{
    return SendModeCommand(DM_CMD_CLEAR_ERROR);
}

/**
 * @brief 提交置零命令，入队成功后清除本地位置展开状态。
 * @note 入队失败保持本地状态；成功后下一帧反馈重新建立起点，不代表电机已置零。
 */
bool Class_DMMotor::SetZeroPosition()
{
    if (!SendModeCommand(DM_CMD_ZERO_POSITION))
    {
        return false;
    }
    feedback_initialized = false;
    last_position = 0.0f;
    total_round = 0;
    feedback.total_position = 0.0f;
    return true;
}

/**
 * @brief 向 0x7FF 提交模式参数写入请求，由匹配应答确认后更新本地 mode。
 * @note 待应答期间允许重发同一模式且不延长原超时窗口；不同模式请求需等应答或超时后重试。
 */
bool Class_DMMotor::SetMode(Enum_DMMotor_Mode new_mode)
{
    const uint32_t mode_value = (uint32_t)new_mode;
    if (mode_value < 1 || mode_value > 4)
    {
        return false;
    }

    Struct_CAN_Tx_Msg message{};
    message.hfdcan = hfdcan;
    message.id = DM_PARAMETER_ID;
    message.len = 8U;
    message.data[0] = can_id;
    message.data[1] = 0U;
    message.data[2] = 0x55U;
    message.data[3] = 0x0AU;
    /** 参数值占后 4 字节，沿用 STM32 的小端内存布局。 */
    memcpy(&message.data[4], &mode_value, sizeof(mode_value));
    /** 将入队与待应答状态更新放在同一临界区，防止接收中断看到尚未登记的请求。 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint64_t now_us = SYS_Timestamp.Get_Now_Microsecond();
    if (mode_pending && now_us - mode_request_timestamp_us >= DM_MODE_TIMEOUT_US)
    {
        mode_pending = false;
    }
    const bool submitted = (!mode_pending || requested_mode == mode_value) && CAN_Tx_Submit(&message);
    if (submitted)
    {
        if (!mode_pending)
        {
            mode_request_timestamp_us = now_us;
        }
        requested_mode = mode_value;
        mode_pending = true;
        mode_confirmed = false;
    }
    __DMB();
    if (primask == 0)
    {
        __enable_irq();
    }
    return submitted;
}

bool Class_DMMotor::IsModeConfirmed(Enum_DMMotor_Mode expected) const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool confirmed = requested_mode != 0U && mode_confirmed && !mode_pending && mode == expected;
    __DMB();
    __set_PRIMASK(primask);
    return confirmed;
}

/**
 * @brief 更新 CAN 周期发送槽，同一 (总线, ID) 只保留最新控制帧。
 * @note 此处仅发布缓冲，不等待硬件发送，返回软件槽发布结果。
 */
bool Class_DMMotor::Publish(const Struct_CAN_Tx_Msg &message)
{
    return CAN_Tx_Perform(&message);
}

/**
 * @brief 将 MIT 位置、速度、增益和转矩目标限幅、量化后打包为 8 字节控制帧。
 * @note 反向配置只改变位置、速度、转矩符号，kp/kd 保持非负；量程需与电机端一致。
 *       本函数直接发布 MIT 格式报文，调用者需保证电机已处于对应模式。
 */
bool Class_DMMotor::SetMIT(float position_rad,
                           float velocity_rad_s,
                           float kp,
                           float kd,
                           float torque_nm)
{
    if (!std::isfinite(position_rad) || !std::isfinite(velocity_rad_s) ||
        !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(torque_nm))
    {
        return false;
    }
    if (!GetFeedbackSnapshot().ready)
    {
        position_rad = velocity_rad_s = kp = kd = torque_nm = 0.0f;
    }
    const float direction = reverse ? -1.0f : 1.0f;
    /** 位置量化为 16 位，速度、kp、kd、转矩各量化为 12 位，总计 64 位。 */
    const uint16_t position = (uint16_t)Basic_Math_Float_To_Int(
        Basic_Math_Constrain(direction * position_rad, -position_max, position_max),
        -position_max, position_max, 0, 0xFFFF);
    const uint16_t velocity = (uint16_t)Basic_Math_Float_To_Int(
        Basic_Math_Constrain(direction * velocity_rad_s, -velocity_max, velocity_max),
        -velocity_max, velocity_max, 0, 0xFFF);
    const uint16_t proportional = (uint16_t)Basic_Math_Float_To_Int(
        Basic_Math_Constrain(kp, DM_KP_MIN, DM_KP_MAX), DM_KP_MIN, DM_KP_MAX, 0, 0xFFF);
    const uint16_t derivative = (uint16_t)Basic_Math_Float_To_Int(
        Basic_Math_Constrain(kd, DM_KD_MIN, DM_KD_MAX), DM_KD_MIN, DM_KD_MAX, 0, 0xFFF);
    const uint16_t torque = (uint16_t)Basic_Math_Float_To_Int(
        Basic_Math_Constrain(direction * torque_nm, -torque_max, torque_max),
        -torque_max, torque_max, 0, 0xFFF);

    Struct_CAN_Tx_Msg message{};
    message.hfdcan = hfdcan;
    message.id = can_id;
    message.len = 8U;
    /** 各字段高位在前；data[3] 拼接速度/kp，data[6] 拼接 kd/转矩的半字节。 */
    message.data[0] = (uint8_t)(position >> 8);
    message.data[1] = (uint8_t)position;
    message.data[2] = (uint8_t)(velocity >> 4);
    message.data[3] = (uint8_t)(((velocity & 0x0FU) << 4) | (proportional >> 8));
    message.data[4] = (uint8_t)proportional;
    message.data[5] = (uint8_t)(derivative >> 4);
    message.data[6] = (uint8_t)(((derivative & 0x0FU) << 4) | (torque >> 8));
    message.data[7] = (uint8_t)torque;
    return Publish(message);
}

/**
 * @brief 发布位置速度模式目标，前4字节为位置rad，后4字节为最大速度幅值rad/s。
 * @note 两个 float 直接按 STM32 小端内存布局复制，不经过 MIT 整数量化；不自动切换模式。
 */
bool Class_DMMotor::SetPositionSpeed(float position_rad, float velocity_rad_s)
{
    if (!std::isfinite(position_rad) || !std::isfinite(velocity_rad_s))
    {
        return false;
    }
    if (!GetFeedbackSnapshot().ready)
    {
        position_rad = feedback.position;
        velocity_rad_s = 0.0f;
    }
    const float direction = reverse ? -1.0f : 1.0f;
    position_rad *= direction;
    velocity_rad_s = std::fabs(velocity_rad_s);

    Struct_CAN_Tx_Msg message{};
    message.hfdcan = hfdcan;
    message.id = DM_POSITION_SPEED_MODE_ID_OFFSET + can_id;
    message.len = 8U;
    memcpy(&message.data[0], &position_rad, sizeof(position_rad));
    memcpy(&message.data[4], &velocity_rad_s, sizeof(velocity_rad_s));
    return Publish(message);
}

/** @brief 发布速度模式目标：4 字节小端 float，单位 rad/s；不自动切换模式。 */
bool Class_DMMotor::SetSpeed(float speed_rad_s)
{
    if (!std::isfinite(speed_rad_s))
    {
        return false;
    }
    if (!GetFeedbackSnapshot().ready)
    {
        speed_rad_s = 0.0f;
    }
    if (reverse)
    {
        speed_rad_s = -speed_rad_s;
    }

    Struct_CAN_Tx_Msg message{};
    message.hfdcan = hfdcan;
    message.id = DM_SPEED_MODE_ID_OFFSET + can_id;
    message.len = sizeof(speed_rad_s);
    memcpy(message.data, &speed_rad_s, sizeof(speed_rad_s));
    return Publish(message);
}

/**
 * @brief 发布力位模式目标：位置 float + 速度上限 uint16 + 电流比例上限 uint16，均为小端。
 * @param position_rad 目标位置，rad，随 reverse 改变符号。
 * @param velocity_limit_rad_s 速度幅值上限，限制在 0~100 rad/s 后按 0.01 rad/s 编码。
 * @param current_limit_ratio 电流上限比例，限制在 0~1 后编码为 0~10000。
 * @note 两个上限为非负幅值，不随方向翻转；本函数不自动切换模式。
 */
bool Class_DMMotor::SetForcePosition(float position_rad,
                                     float velocity_limit_rad_s,
                                     float current_limit_ratio)
{
    if (!std::isfinite(position_rad) || !std::isfinite(velocity_limit_rad_s) ||
        !std::isfinite(current_limit_ratio))
    {
        return false;
    }
    if (!GetFeedbackSnapshot().ready)
    {
        position_rad = feedback.position;
        velocity_limit_rad_s = current_limit_ratio = 0.0f;
    }
    const float direction = reverse ? -1.0f : 1.0f;
    position_rad *= direction;
    const uint16_t velocity_limit = (uint16_t)(
        Basic_Math_Constrain(velocity_limit_rad_s, 0.0f, 100.0f) * 100.0f);
    const uint16_t current_limit = (uint16_t)(
        Basic_Math_Constrain(current_limit_ratio, 0.0f, 1.0f) * 10000.0f);

    Struct_CAN_Tx_Msg message{};
    message.hfdcan = hfdcan;
    message.id = DM_FORCE_POSITION_MODE_ID_OFFSET + can_id;
    message.len = 8U;
    memcpy(&message.data[0], &position_rad, sizeof(position_rad));
    message.data[4] = (uint8_t)velocity_limit;
    message.data[5] = (uint8_t)(velocity_limit >> 8);
    message.data[6] = (uint8_t)current_limit;
    message.data[7] = (uint8_t)(current_limit >> 8);
    return Publish(message);
}

/** @brief 复用 MIT 帧实现纯转矩目标：kp/kd 置零，仅保留转矩项，电机需处于 MIT 模式。 */
bool Class_DMMotor::SetTorque(float torque_nm)
{
    return SetMIT(0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
}
