#include "Gimbal.h"
#include "Shoot.h"
#include "Shoot_Config.h"
#include "dji_motor.h"
#include "RobotCmd.h"
#include "board_transport.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include "dmmotor.h"
#include "gimbal_input.h"
#include "input_state.h"
#include "message_center.h"
#include "referee_26.h"
#include "sbus.h"
#include "transport_protocol.h"
#include "remote_publisher.h"
#include "usb_vision.h"
#include "bsp_usb.h"

#include <array>
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>

Struct_DJIMotor_Init_Config dji_config[9];
Struct_DJIMotor_Motion_Snapshot dji_snapshot[9];
bool dji_enabled[9];
float dji_reference[9];
uint32_t test_primask;
UART_HandleTypeDef huart1, huart2, huart3, huart5, huart7, huart10;
FDCAN_HandleTypeDef hfdcan1{1}, hfdcan2{2}, hfdcan3{3};
Struct_DMMotor_Snapshot test_motors[256];
float test_torque[256];
bool test_enabled[256];
uint64_t clock_us = 1000000U;
uint32_t clock_ms = 100U; // Intentionally different origins, like the real clocks.
std::vector<Struct_CAN_Tx_Msg> queue;
std::vector<uint8_t> transmitted;
bool submit_ok = true;
uint8_t transmit_status = HAL_OK;
uint16_t robot_id;
Struct_SBUS_Frame sbus;
referee_keyboard_snapshot_t keyboard;
using Receiver = void (*)(FDCAN_HandleTypeDef*, uint32_t, uint8_t*, uint32_t, void*);
Receiver upper_rx;
Receiver lower_rx;
Receiver lower_yaw_rx;
std::vector<Struct_CAN_Tx_Msg> periodic;
bool periodic_ok = true;
UART_Callback vision_rx;
USB_Callback usb_rx;
std::vector<uint8_t> usb_transmitted;
uint8_t usb_status = USBD_OK;
unsigned usb_attempts;

void USB_Init(USB_Callback callback)
{
    usb_rx = callback;
}
uint8_t USB_Transmit_Data(uint8_t* bytes, uint16_t size)
{
    ++usb_attempts;
    if (usb_status == USBD_OK)
        usb_transmitted.assign(bytes, bytes + size);
    return usb_status;
}

uint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef*)
{
    return 0;
}

extern "C" uint32_t HAL_GetTick()
{
    return clock_ms;
}
extern "C" uint64_t SYS_Timestamp_Get_Microsecond()
{
    return clock_us;
}
int HAL_UART_Init(UART_HandleTypeDef*)
{
    return HAL_OK;
}
void UART_Init(UART_HandleTypeDef*, UART_Callback)
{
}
bool UART_InitInterruptRx(UART_HandleTypeDef*, UART_Callback cb)
{
    vision_rx = cb;
    return true;
}
uint8_t UART_Transmit_Nonblocking(UART_HandleTypeDef*, uint8_t* bytes, uint16_t size)
{
    if (transmit_status == HAL_OK)
        transmitted.assign(bytes, bytes + size);
    return transmit_status;
}
bool BSP_CAN_RegisterCallback(uint32_t id, FDCAN_HandleTypeDef* bus, Receiver receive, void*)
{
    if (bus == &hfdcan3 && id == GIMBAL_LINK_YAW_STATE_ID)
        lower_yaw_rx = receive;
    else
        (bus == &hfdcan2 ? upper_rx : lower_rx) = receive;
    return true;
}
bool CAN_Tx_Submit(Struct_CAN_Tx_Msg* frame)
{
    if (submit_ok)
        queue.push_back(*frame);
    return submit_ok;
}
bool CAN_Tx_Perform(Struct_CAN_Tx_Msg* frame)
{
    if (periodic_ok)
        periodic.push_back(*frame);
    return periodic_ok;
}
extern "C" bool SBUS_Init(UART_HandleTypeDef*)
{
    return true;
}
extern "C" bool SBUS_ReadLatest(Struct_SBUS_Frame* frame)
{
    *frame = sbus;
    return true;
}
extern "C" uint8_t RefereeReadKeyboardSnapshot(referee_keyboard_snapshot_t* state)
{
    *state = keyboard;
    return keyboard.received;
}
extern "C" uint8_t RefereeReadRobotId(uint16_t* id)
{
    *id = robot_id;
    return robot_id != 0U;
}

void Advance(uint32_t ms)
{
    clock_ms += ms;
    clock_us += static_cast<uint64_t>(ms) * 1000U;
}

void Tick()
{
    GimbalInput_Update();
    RobotCmd_Update();
    Gimbal_Update();
    Shoot_Update();
    GimbalInput_SendMouseCommand();
}

void Deliver(uint8_t* bytes)
{
    upper_rx(&hfdcan2, 0x80, bytes, 8U, nullptr);
}

void Near(float actual, float expected, float tolerance = 1.0e-5f)
{
    assert(std::fabs(actual - expected) < tolerance);
}

float WireFloat(const uint8_t* bytes)
{
    const uint32_t bits = static_cast<uint32_t>(bytes[0]) << 24U |
                          static_cast<uint32_t>(bytes[1]) << 16U |
                          static_cast<uint32_t>(bytes[2]) << 8U | bytes[3];
    float value;
    std::memcpy(&value, &bits, 4);
    return value;
}

std::array<uint8_t, 40> VisionFrame()
{
    // Independent 40-byte fixture, including wire Pitch sign and zero feedforward fields.
    return {0xFE, 1, 0x3F, 0, 0, 0, 0xBE, 0x80, 0, 0, 0x3F, 0xA0, 0, 0,
            3, 0x3E, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0D};
}

void TestUSBProtocol()
{
    USBVision_Init();
    assert(usb_rx == USBVision_Receive);
    Struct_USB_Vision_Reference reference{};
    assert(!USBVision_ReadLatest(reference));
    for (unsigned split = 0; split <= 40; ++split)
    {
        auto frame = VisionFrame();
        usb_rx(frame.data(), split);
        usb_rx(frame.data() + split, 40 - split);
        assert(USBVision_ReadLatest(reference) && reference.valid && reference.fire_advice);
        Near(reference.yaw_rad, .5f);
        Near(reference.pitch_rad, .25f);
        Near(reference.distance_m, 1.25f);
    }
    const auto sequence = reference.sequence;
    for (unsigned offset : {2U, 6U, 10U, 15U, 22U, 26U, 30U, 34U})
    {
        auto frame = VisionFrame();
        frame[offset] = 0x7F;
        frame[offset + 1] = 0xC0;
        usb_rx(frame.data(), frame.size());
    }
    assert(USBVision_ReadLatest(reference) && reference.sequence == sequence);
    std::array<uint8_t, 80> joined{};
    auto frame = VisionFrame();
    std::memcpy(joined.data(), frame.data(), 40);
    frame[19] = 0;
    std::memcpy(joined.data() + 40, frame.data(), 40);
    usb_rx(joined.data(), joined.size());
    assert(USBVision_ReadLatest(reference) && !reference.valid && !reference.fire_advice);
    assert(reference.sequence == sequence + 2);

    Struct_USB_Vision_Feedback feedback{};
    feedback.mode = 1;
    feedback.roll_rad = -.125f;
    feedback.pitch_rad = -.25f;
    feedback.yaw_rad = 1;
    feedback.bullet_speed_m_s = 16;
    feedback.sampled_ms = 0x12345678U;
    const std::vector<uint8_t> expected{
        0xFE, 1, 0xBE, 0, 0, 0, 0x3E, 0x80, 0, 0,
        0x3F, 0x80, 0, 0, 0x41, 0x80, 0, 0, 0x12, 0x34, 0x56, 0x78,
        0, 0, 0, 0, 0x80, 0, 0, 0, 0xFF, 0x0D};
    assert(USBVision_SendFeedback(feedback) == USBD_OK && usb_transmitted == expected);
    usb_status = USBD_BUSY;
    assert(USBVision_SendFeedback(feedback) == USBD_BUSY && usb_transmitted == expected);
    usb_status = USBD_OK;
    test_primask = 1;
    assert(USBVision_ReadLatest(reference) && test_primask == 1);
    test_primask = 0;
    std::cout << "PASS unchanged 40/32-byte USB fixtures, all splits, invalid floats and no-target withdrawal\n";
}

void Remote(bool enabled, bool vision = false, float yaw_speed = 0, bool friction = false)
{
    MessageCenter::Remote_Gimbal_Input_Topic.Publish(GimbalRateInput{yaw_speed, 0, enabled, vision, friction});
    MessageCenter::Gimbal_INS_State_Topic.Publish(INS_State{});
    Tick();
}

GimbalCmd Command()
{
    return MessageCenter::Gimbal_Command_Topic.ReadWithMeta().data;
}

void TestUnifiedControl()
{
    static LocalPublisher<GimbalCmd> gimbal(MessageCenter::Gimbal_Command_Topic);
    static RemotePublisher<ChassisCmd> chassis;
    static LocalPublisher<ShootCmd> shoot(MessageCenter::Shoot_Command_Topic);
    assert(RobotCmd_Init(gimbal.Bind(), chassis.Bind(), shoot.Bind(), true));
    GimbalInput_Init();
    assert(Gimbal_Init() && Shoot_Init());
    Remote(true);
    assert(Command().mode == GimbalMode::DISABLED);
    Remote(false);
    Remote(true, false, .2f);
    assert(Command().mode == GimbalMode::RATE && Command().remote_rate_active);
    Near(Command().yaw_speed_rad_s, .2f);
    assert(test_enabled[Gimbal_Default_Config().yaw.motor.id] && test_enabled[Gimbal_Default_Config().pitch.motor.id]);
    assert((g_pitch_trace.flags & 2U) == 0U);
    const auto remote_session = Command().recenter_sequence;
    Tick();
    assert(Command().recenter_sequence == remote_session && (g_pitch_trace.flags & 2U) != 0U);
    assert(test_enabled[0x02] && dji_enabled[2] && dji_enabled[4]);
    Near(test_torque[0x02], 0);

    Remote(true, false, .2f, true);
    const auto middle = MessageCenter::Shoot_Command_Topic.ReadWithMeta().data;
    assert(Command().mode == GimbalMode::RATE);
    assert(middle.shoot_mode == ShootMode::ON && middle.friction_mode == FrictionMode::ON);
    assert(middle.loader_mode == LoaderMode::BURST);
    Near(Command().yaw_speed_rad_s, .2f);
    assert(!Shoot_FrictionReady() && test_enabled[0x02]);
    Near(test_torque[0x02], 0);
    for (unsigned id : {2U, 4U})
    {
        dji_snapshot[id].online = true;
        dji_snapshot[id].output_speed = kShootConfig.default_friction_speed_rad_s;
    }
    Tick();
    Tick();
    Tick();
    assert(Shoot_FrictionReady() && Shoot_LoaderReady());
    Near(test_torque[0x02], kShootConfig.dm_loader_speed_limit_rad_s);
    assert(Command().mode == GimbalMode::RATE);
    Remote(true);
    assert(MessageCenter::Shoot_Command_Topic.ReadWithMeta().data.shoot_mode == ShootMode::ON);
    assert(test_enabled[0x02] && dji_enabled[2] && dji_enabled[4]);
    Near(test_torque[0x02], 0);
    for (unsigned id : {2U, 4U}) { dji_snapshot[id].output_speed = 0; }

    auto frame = VisionFrame();
    usb_rx(frame.data(), frame.size());
    Remote(true, true, .2f);
    assert(Command().mode == GimbalMode::LOCK && Command().yaw_speed_rad_s == 0);
    auto shoot_command = MessageCenter::Shoot_Command_Topic.ReadWithMeta().data;
    assert(shoot_command.shoot_mode == ShootMode::ON && shoot_command.friction_mode == FrictionMode::ON);
    assert(shoot_command.loader_mode == LoaderMode::BURST);
    for (unsigned id : {2U, 4U})
    {
        dji_snapshot[id].online = true;
        dji_snapshot[id].output_speed = kShootConfig.default_friction_speed_rad_s;
    }
    Advance(1);
    usb_rx(frame.data(), frame.size());
    Remote(true, true);
    assert(Command().mode == GimbalMode::IMU);
    Near(Command().yaw_angle_rad, .5f);
    Near(Command().pitch_angle_rad, .25f);
    Tick();
    Tick();
    assert(Shoot_FrictionReady() && Shoot_LoaderReady());
    Near(test_torque[0x02], kShootConfig.dm_loader_speed_limit_rad_s);
    // Each control sample remains fresh while the target ages to its exact boundary.
    for (unsigned i = 0; i < 1000; ++i)
    {
        Advance(1);
        Remote(true, true);
    }
    assert(Command().mode == GimbalMode::IMU);
    Advance(1);
    Remote(true, true);
    assert(Command().mode == GimbalMode::LOCK);
    Advance(1);
    usb_rx(frame.data(), frame.size());
    Remote(true, true);
    assert(Command().mode == GimbalMode::IMU);
    frame[19] = 0;
    usb_rx(frame.data(), frame.size());
    Remote(true, true);
    assert(Command().mode == GimbalMode::LOCK);
    Remote(true);
    assert(Command().mode == GimbalMode::RATE);
    shoot_command = MessageCenter::Shoot_Command_Topic.ReadWithMeta().data;
    assert(shoot_command.shoot_mode == ShootMode::ON && shoot_command.friction_mode == FrictionMode::OFF);
    assert(test_enabled[0x02] && dji_enabled[2] && dji_enabled[4]);
    Near(test_torque[0x02], 0);
    Advance(51);
    Tick();
    assert(Command().mode == GimbalMode::DISABLED && !test_enabled[Gimbal_Default_Config().yaw.motor.id]);
    assert(!dji_enabled[2] && !dji_enabled[4]);
    Remote(true);
    assert(Command().mode == GimbalMode::DISABLED);
    Remote(false);
    Remote(true);
    assert(Command().mode == GimbalMode::RATE);

    // The original keyboard path still owns input after Ctrl+S.
    keyboard.received = 1;
    keyboard.received_ms = clock_ms;
    keyboard.sequence = 1;
    keyboard.keyboard = (1U << 5U) | (1U << 1U);
    Tick();
    assert(InputState_Read().keyboard_enabled);
    assert(Command().recenter_sequence != remote_session && (g_pitch_trace.flags & 2U) == 0U);
    // Enter keyboard control directly from disabled/recenter, before any vision command.
    MessageCenter::Gimbal_Command_Topic.Publish(GimbalCmd{});
    Gimbal_Update();
    keyboard.keyboard = 0;
    keyboard.mouse_x = 2;
    ++keyboard.sequence;
    Tick();
    assert(Command().mode == GimbalMode::RATE && Command().remote_rate_active);
    assert((g_pitch_trace.flags & 2U) != 0U);
    keyboard.mouse_x = 0;
    keyboard.keyboard = 0;
    keyboard.mouse_right = 1;
    for (unsigned i = 0; i <= 10; ++i)
    {
        keyboard.received_ms = clock_ms;
        ++keyboard.sequence;
        Tick();
        if (i != 10) Advance(30);
    }
    assert(Command().mode == GimbalMode::LOCK);
    Advance(1);
    frame = VisionFrame();
    usb_rx(frame.data(), frame.size());
    keyboard.received_ms = clock_ms;
    ++keyboard.sequence;
    Tick();
    assert(Command().mode == GimbalMode::IMU);
    keyboard.mouse_right = 0;
    ++keyboard.sequence;
    Tick();
    assert(Command().mode == GimbalMode::RATE);
    assert(!queue.empty() && queue.back().id == 0x81); // Mouse state uses queued downlink.
    const auto keyboard_session = Command().recenter_sequence;
    Remote(true);
    keyboard.keyboard = (1U << 5U) | (1U << 1U);
    ++keyboard.sequence;
    Tick();
    assert(!InputState_Read().keyboard_enabled);
    assert(Command().recenter_sequence != keyboard_session && (g_pitch_trace.flags & 2U) == 0U);
    const auto resumed_remote_session = Command().recenter_sequence;
    Remote(true);
    assert(Command().recenter_sequence == resumed_remote_session);
    Remote(false);
    Remote(true);
    assert(Command().recenter_sequence != resumed_remote_session && (g_pitch_trace.flags & 2U) == 0U);
    std::cout << "PASS unified ownership, vision timeout, source-switch recenter and remote rearm recenter\n";
}

void TestDownlinkAndDefaults()
{
    const auto config = Gimbal_Default_Config();
    Near(config.yaw.k_angle, 20.1618111699f);
    Near(config.yaw.k_speed, .8091097432f);
    Near(config.yaw.moving_friction, .18005f);
    Near(config.pitch.k_angle, 5.572786450f);
    Near(config.pitch.k_speed, .488656503f);
    Near(config.pitch.moving_friction, .19388f);
    Near(config.pitch.static_friction, .15f);
    Near(config.pitch.gravity_constant, .210217638139f);
    Near(config.pitch.gravity_linear, -.714052927197f);
    INS_State ins{};
    ins.yaw_rad = 2; // Angle on the wire must still come from the motor.
    ins.gyro_z_rad_s = -2.5f;
    MessageCenter::Gimbal_INS_State_Topic.Publish(ins);
    MessageCenter::Gimbal_Yaw_Motor_Position_Topic.Publish({1.0f});
    const auto sent_us = clock_us;
    assert(BoardTransport_SendGimbalYawState());
    const auto& sent = periodic.back();
    const uint8_t expected[8]{0, 0, 0x80, 0x3F, 0, 0, 0x20, 0xC0};
    assert(sent.hfdcan == &hfdcan2 && sent.id == 0x82 && sent.len == 8);
    assert(std::memcmp(sent.data, expected, 8) == 0);
    clock_us = sent_us + 20000;
    assert(BoardTransport_SendGimbalYawState());
    ++clock_us;
    assert(!BoardTransport_SendGimbalYawState());
    clock_us = sent_us;
    periodic_ok = false;
    assert(!BoardTransport_SendGimbalYawState());
    periodic_ok = true;
    std::cout << "PASS production gains/compensation and unchanged 0x82 motor-angle/IMU-gyro bytes with 20ms freshness\n";
}

void TestControlEquations()
{
    MessageCenter::Gimbal_Command_Topic.Publish(GimbalCmd{});
    Gimbal_Update();
    assert(Gimbal_Init());
    test_motors[Gimbal_Default_Config().pitch.motor.id].feedback.position = .1f;
    test_motors[Gimbal_Default_Config().yaw.motor.id].feedback.position = .2f;
    INS_State ins{};
    ins.pitch_rad = -.3f;
    ins.gyro_x_rad_s = -.4f;
    ins.gyro_z_rad_s = .3f;
    MessageCenter::Gimbal_INS_State_Topic.Publish(ins);
    GimbalCmd command{};
    command.mode = GimbalMode::RATE;
    MessageCenter::Gimbal_Command_Topic.Publish(command);
    Gimbal_Update();
    Gimbal_Update();
    // Pitch captures the IMU angle corresponding to mechanical zero on readiness.
    Near(g_pitch_trace.target_angle, .2f);
    Near(g_pitch_trace.angle_error, -.1f);
    const auto config = Gimbal_Default_Config();
    const float recenter = -config.pitch.k_angle * .1f - config.pitch.k_speed * .4f +
                           config.pitch.gravity_constant - config.pitch.static_friction;
    Near(test_torque[Gimbal_Default_Config().pitch.motor.id], recenter);
    assert(-config.yaw.k_angle * .2f - config.yaw.k_speed * .3f < -config.yaw.torque_limit);
    // Yaw recenter is subject to its existing 3 N*m output clamp.
    Near(test_torque[Gimbal_Default_Config().yaw.motor.id], -config.yaw.torque_limit);

    command.mode = GimbalMode::IMU;
    command.yaw_angle_rad = 0;
    command.pitch_angle_rad = .3f;
    MessageCenter::Gimbal_Command_Topic.Publish(command);
    Gimbal_Update();
    Near(g_pitch_trace.target_angle, .3f);
    command.mode = GimbalMode::RATE;
    command.pitch_speed_rad_s = 1;
    command.remote_rate_active = true;
    test_motors[Gimbal_Default_Config().pitch.motor.id].feedback.position = config.pitch_max - .02617993878f;
    MessageCenter::Gimbal_Command_Topic.Publish(command);
    Gimbal_Update();
    Near(g_pitch_trace.target_speed, .5f, .0001f);
    test_motors[Gimbal_Default_Config().pitch.motor.id].feedback.position = config.pitch_max;
    Gimbal_Update();
    Near(g_pitch_trace.target_speed, 0);
    command.pitch_speed_rad_s = -1;
    MessageCenter::Gimbal_Command_Topic.Publish(command);
    Gimbal_Update();
    assert(g_pitch_trace.target_speed < 0);
    Advance(21);
    Gimbal_Update();
    assert(!test_enabled[Gimbal_Default_Config().pitch.motor.id] && !test_enabled[Gimbal_Default_Config().yaw.motor.id]);
    std::cout << "PASS recenter capture, IMU LQR torque, output clamp, Pitch slowdown and stale-IMU disable\n";
}

void TestYawManualRateHold()
{
    const auto config = Gimbal_Default_Config();
    const auto id = config.yaw.motor.id;
    MessageCenter::Gimbal_Command_Topic.Publish(GimbalCmd{});
    Gimbal_Update();
    assert(Gimbal_Init());
    INS_State ins{};
    ins.yaw_rad = 3.13f;
    GimbalCmd command{};
    command.mode = GimbalMode::RATE;
    command.remote_rate_active = true;
    command.yaw_speed_rad_s = 1.0f;
    auto update = [&]() {
        MessageCenter::Gimbal_INS_State_Topic.Publish(ins);
        MessageCenter::Gimbal_Command_Topic.Publish(command);
        Gimbal_Update();
        assert(std::isfinite(test_torque[id]));
        assert(std::fabs(test_torque[id]) <= config.yaw.torque_limit);
    };
    update(); // Unlock/readiness capture.
    update();
    // Fixed measurement over many cycles exposes accumulated manual angle commands.
    for (int i = 0; i < 200; ++i) update();
#if H7_GIMBAL_YAW_MANUAL_RATE_HOLD
    Near(test_torque[id], config.yaw.k_speed + config.yaw.moving_friction);
    command.yaw_speed_rad_s = 0;
    ins.yaw_rad = -3.13f;
    ins.gyro_z_rad_s = .2f;
    update(); // Capture current position even across the +/-pi boundary.
    Near(test_torque[id], -config.yaw.k_speed * .2f);
    ins.yaw_rad += .01f;
    ins.gyro_z_rad_s = 0;
    update();
    Near(test_torque[id], -config.yaw.k_angle * .01f);
    ins.yaw_rad = 3.13f;
    update();
    Near(test_torque[id], config.yaw.k_angle * (6.28318530718f - 6.26f), .0001f);
#else
    Near(test_torque[id], config.yaw.torque_limit);
#endif
    command.mode = GimbalMode::IMU;
    command.yaw_angle_rad = ins.yaw_rad - .02f;
    command.yaw_speed_rad_s = .1f;
    update();
    Near(test_torque[id], -config.yaw.k_angle * .02f + config.yaw.k_speed * .1f + config.yaw.moving_friction);
    command.mode = GimbalMode::RATE;
    command.yaw_speed_rad_s = 0;
    update();
    Near(test_torque[id], 0); // No pursuit of the previous vision angle.
    command.mode = GimbalMode::LOCK;
    update();
    ins.yaw_rad -= .01f;
    update();
    Near(test_torque[id], config.yaw.k_angle * .01f);
    Advance(21);
    Gimbal_Update();
    assert(!test_enabled[id]);
    command.mode = GimbalMode::RATE;
    ins.yaw_rad = 1.0f;
    update();
    update();
    Near(test_torque[id], 0); // Recovery captures fresh pose rather than an old hold target.
    std::cout << "PASS Yaw manual macro, stop capture, angle wrap, vision/LOCK transitions and stale recovery\n";
}

int main()
{
    TestUSBProtocol();
    assert(BoardTransport_Init());
    TestUnifiedControl();
    TestDownlinkAndDefaults();
    TestControlEquations();
    TestYawManualRateHold();
    assert(test_primask == 0);
    std::cout << "All production host checks passed (hardware calls stubbed).\n";
}
