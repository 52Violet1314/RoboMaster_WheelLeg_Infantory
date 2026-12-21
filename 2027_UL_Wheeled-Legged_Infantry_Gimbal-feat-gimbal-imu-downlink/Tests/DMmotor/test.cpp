#include "dmmotor.h"
#include "sys_timestamp.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>

uint32_t mask;
uint64_t now_us = 1000;
Clock SYS_Timestamp;
uint32_t HAL_GetTick()
{
    return static_cast<uint32_t>(now_us / 1000);
}
bool bus_ready = true;
uint32_t generation;
CAN_RxCallback_t callback;
void* callback_context;
Struct_CAN_Tx_Msg sent{};
unsigned publications;
bool submit_ok=true;
bool perform_ok=true;
std::vector<uint8_t> commands;
bool BSP_CAN_RegisterCallback(uint32_t, FDCAN_HandleTypeDef*, CAN_RxCallback_t cb, void* context)
{
    callback = cb;
    callback_context = context;
    return true;
}
bool BSP_CAN_IsBusReady(FDCAN_HandleTypeDef*)
{
    return bus_ready;
}
uint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef*)
{
    return generation;
}
bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg* message)
{
    if (!submit_ok) { return false; }
    sent = *message;
    commands.push_back(message->data[7]);
    return true;
}
bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg* message)
{
    if (!perform_ok) { return false; }
    sent = *message;
    ++publications;
    return true;
}

int main()
{
    FDCAN_HandleTypeDef bus{2};
    static Class_DMMotor motor;
    assert(motor.Init(&bus, 2, 0x72, Enum_DMMotor_Mode::MIT, true, 12.566f, 100, 5));
    assert(motor.RequestEnabled(true));
    assert(sent.id == 2 && sent.data[7] == 0xFC);
    uint8_t feedback[8]{0x12, 0x80, 0, 0x80, 0, 0, 30, 31};
    callback(&bus, 0x72, feedback, 8, callback_context);
    motor.RequestEnabled(true);
    assert(motor.GetFeedbackSnapshot().ready);
    assert(motor.SetMIT(0, 0, 0, 0, 0));
    const uint8_t zero[8]{0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 7, 0xFF};
    assert(sent.id == 2 && sent.len == 8 && std::memcmp(sent.data, zero, 8) == 0);
    assert(motor.SetPositionSpeed(1.25f, -2.5f));
    const uint8_t position[8]{0, 0, 0xA0, 0xBF, 0, 0, 0x20, 0x40};
    assert(sent.id == 0x102 && std::memcmp(sent.data, position, 8) == 0);
    assert(motor.SetSpeed(2.5f));
    const uint8_t speed[4]{0, 0, 0x20, 0xC0};
    assert(sent.id == 0x202 && sent.len == 4 && std::memcmp(sent.data, speed, 4) == 0);
    const auto count = publications;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    assert(!motor.SetMIT(nan, 0, 0, 0, 0));
    assert(!motor.SetSpeed(nan));
    assert(!motor.SetPositionSpeed(0, nan));
    assert(!motor.SetForcePosition(0, 0, nan));
    assert(publications == count);
    bus_ready = false;
    assert(!motor.GetFeedbackSnapshot().ready);
    bus_ready = true;
    ++generation;
    assert(!motor.IsOnline() && !motor.GetFeedbackSnapshot().ready);
    callback(&bus, 0x72, feedback, 8, callback_context);
    assert(motor.GetFeedbackSnapshot().ready);
    assert(motor.SetMode(Enum_DMMotor_Mode::SPEED));
    assert(sent.id == 0x7FF && sent.data[0] == 2 && sent.data[2] == 0x55 && sent.data[3] == 0x0A && sent.data[4] == 3);
    uint8_t ack[8]{2, 0, 0x55, 0x0A, 3, 0, 0, 0};
    callback(&bus, 0x72, ack, 8, callback_context);
    assert(motor.IsModeConfirmed(Enum_DMMotor_Mode::SPEED));
    assert(motor.ClearError());
    assert(sent.id == 0x202 && sent.data[7] == 0xFB);
    feedback[0] = 0x12;
    callback(&bus, 0x72, feedback, 8, callback_context);
    assert(motor.SetMode(Enum_DMMotor_Mode::POSITION_SPEED));
    assert(!motor.GetFeedbackSnapshot().ready);
    now_us += 250001;
    callback(&bus, 0x72, feedback, 8, callback_context);
    assert(!motor.IsModeConfirmed(Enum_DMMotor_Mode::POSITION_SPEED));
    assert(!motor.GetFeedbackSnapshot().ready);
    assert(motor.SetMode(Enum_DMMotor_Mode::POSITION_SPEED));
    ack[4] = 1;
    callback(&bus, 0x72, ack, 8, callback_context);
    assert(!motor.IsModeConfirmed(Enum_DMMotor_Mode::POSITION_SPEED));
    ack[4] = 2;
    callback(&bus, 0x72, ack, 8, callback_context);
    assert(motor.IsModeConfirmed(Enum_DMMotor_Mode::POSITION_SPEED));
    assert(motor.GetFeedbackSnapshot().ready);
    now_us += 9999;
    assert(motor.IsOnline());
    ++now_us;
    assert(!motor.IsOnline() && !motor.GetFeedbackSnapshot().ready);
    motor.RequestEnabled(true);
    assert(commands.back()==0xFD);
    feedback[0]=0x12;
    callback(&bus,0x72,feedback,8,callback_context);
    motor.RequestEnabled(true);
    assert(!motor.GetFeedbackSnapshot().ready && commands.back()!=0xFC);
    now_us+=1000;
    feedback[0]=2;
    callback(&bus,0x72,feedback,8,callback_context);
    motor.RequestEnabled(true);
    assert(commands.back()==0xFC && !motor.GetFeedbackSnapshot().ready);
    feedback[0]=0x12;
    callback(&bus,0x72,feedback,8,callback_context);
    motor.RequestEnabled(true);
    assert(motor.GetFeedbackSnapshot().ready);

    now_us+=1000;
    feedback[0]=0xA2;
    callback(&bus,0x72,feedback,8,callback_context);
    assert(motor.GetFeedbackSnapshot().fault && !motor.GetFeedbackSnapshot().ready);
    submit_ok=false;
    const auto before_stop=commands.size();
    assert(!motor.RequestEnabled(true));
    assert(commands.size()==before_stop);
    now_us+=1000;
    motor.RequestEnabled(true);
    assert(commands.size()==before_stop);
    submit_ok=true;
    now_us+=9000;
    motor.RequestEnabled(true);
    assert(commands.back()==0xFD);
    now_us+=1000;
    motor.RequestEnabled(true);
    assert(commands.back()==0xFB);
    const auto after_clear=commands.size();
    motor.RequestEnabled(true);
    assert(commands.size()==after_clear && !motor.GetFeedbackSnapshot().ready);
    feedback[0]=2;
    callback(&bus,0x72,feedback,8,callback_context);
    motor.RequestEnabled(true);
    assert(commands.back()==0xFC && !motor.GetFeedbackSnapshot().ready);
    feedback[0]=0x12;
    callback(&bus,0x72,feedback,8,callback_context);
    motor.RequestEnabled(true);
    assert(motor.GetFeedbackSnapshot().ready);

    motor.RequestEnabled(false);
    assert(commands.back()==0xFD && !motor.GetFeedbackSnapshot().ready);
    const auto disabled_commands=commands.size();
    feedback[0]=2;
    callback(&bus,0x72,feedback,8,callback_context);
    for (unsigned i=0; i<5; ++i)
    {
        now_us+=1000;
        motor.RequestEnabled(false);
    }
    assert(commands.size()==disabled_commands && !motor.GetFeedbackSnapshot().ready);
    static Class_DMMotor pitch;
    assert(pitch.Init(&bus, 0x00, 0x70, Enum_DMMotor_Mode::MIT));
    assert(pitch.RequestEnabled(true));
    assert(sent.id == 0x00 && sent.data[7] == 0xFC);
    uint8_t pitch_feedback[8]{0x10, 0x80, 0, 0x80, 0, 0, 25, 25};
    callback(&bus, 0x70, pitch_feedback, 8, callback_context);
    pitch.RequestEnabled(true);
    assert(pitch.GetFeedbackSnapshot().ready);
    assert(pitch.SetTorque(0.25f) && sent.id == 0x00);
    static Class_DMMotor legacy_yaw;
    legacy_yaw.SetFeedbackStateCodes(6, 7, 6);
    assert(legacy_yaw.Init(&bus, 0x61, 0x71, Enum_DMMotor_Mode::MIT));
    legacy_yaw.RequestEnabled(true);
    pitch_feedback[0] = 0x71;
    callback(&bus, 0x71, pitch_feedback, 8, callback_context);
    legacy_yaw.RequestEnabled(true);
    assert(!legacy_yaw.GetFeedbackSnapshot().fault && legacy_yaw.GetFeedbackSnapshot().ready);
    assert(legacy_yaw.GetFeedbackSnapshot().feedback.state == 7);
    pitch_feedback[0] = 0xF1;
    callback(&bus, 0x71, pitch_feedback, 8, callback_context);
    assert(legacy_yaw.GetFeedbackSnapshot().fault && !legacy_yaw.GetFeedbackSnapshot().ready);
    assert(mask==0);
    std::cout << "PASS real DM codec, mode ACK/timeout, exact 10ms freshness, disable/clear/feedback/enable recovery and queue retry guards\n";
}
