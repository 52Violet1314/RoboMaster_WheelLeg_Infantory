#include "Shoot.h"
#include "Shoot_Config.h"
#include "board_config.h"
#include "dji_motor.h"
#include "message_center.h"
#include <cassert>
#include <cmath>
#include <iostream>

uint32_t test_primask;
uint32_t clock_ms;
uint32_t recovery_generation;
uint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef*)
{
    return recovery_generation;
}
FDCAN_HandleTypeDef hfdcan1{1}, hfdcan2{2}, hfdcan3{3};
UART_HandleTypeDef huart1, huart2, huart3, huart5, huart7, huart10;
Struct_DJIMotor_Init_Config dji_config[9];
Struct_DJIMotor_Motion_Snapshot dji_snapshot[9];
bool dji_enabled[9];
float dji_reference[9];
Struct_DMMotor_Snapshot dm_snapshot;
bool dm_enabled, dm_confirmed;
float dm_speed, dm_torque, dm_position;
unsigned dm_mode_requests;
extern "C" uint32_t HAL_GetTick()
{
    return clock_ms;
}
extern "C" uint64_t SYS_Timestamp_Get_Microsecond()
{
    return static_cast<uint64_t>(clock_ms) * 1000U;
}
const BoardHardware& BoardConfig_Get()
{
#ifdef TEST_DJI
    static const BoardHardware config{&hfdcan2, &hfdcan1, nullptr, nullptr, &hfdcan1,
                                      true, true, true, true, true, true, &huart10, &huart7, nullptr, &huart1, nullptr};
#else
    static const BoardHardware config{&hfdcan2, &hfdcan1, nullptr, nullptr, &hfdcan1,
                                      true, true, true, true, true, true, &huart10, &huart7, &huart10, &huart1, &hfdcan2};
#endif
    return config;
}
void Near(float actual, float expected)
{
    assert(std::fabs(actual - expected) < .0001f);
}
void Tick(const ShootCmd& command)
{
    ++clock_ms;
    MessageCenter::Shoot_Command_Topic.Publish(command);
    Shoot_Update();
}
void Event()
{
    ShootEvent event{};
    event.type = ShootEventType::ShootOnce;
    assert(MessageCenter::Shoot_Event_Queue.Push(event));
}
int main()
{
#ifdef TEST_DJI
    assert(Shoot_Init());
    ShootCmd legacy{};
    legacy.shoot_mode = ShootMode::ON;
    legacy.friction_mode = FrictionMode::ON;
    for (unsigned id : {2U, 3U, 8U})
        dji_snapshot[id].online = true;
    Tick(legacy);
    Tick(legacy);
    Event();
    Tick(legacy);
    Near(dji_reference[8], .6283185307f);
    legacy.loader_mode = LoaderMode::BURST;
    Tick(legacy);
    Near(dji_reference[8], 6.283185307f);
    legacy.shoot_mode = ShootMode::OFF;
    Tick(legacy);
    assert(!dji_enabled[2] && !dji_enabled[3] && !dji_enabled[8]);
    std::cout << "PASS legacy DJI loader single shot, burst and OFF\n";
    return 0;
#endif
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::FORCE_POSITION || kShootConfig.dm_loader_mit_kd < 0)
    {
        assert(!Shoot_Init());
        std::cout << "PASS unsupported mode/invalid configuration rejection\n";
        return 0;
    }
    assert(Shoot_Init());
    assert(!dm_enabled);
    ShootCmd command{};
    command.shoot_mode = ShootMode::ON;
    command.friction_mode = FrictionMode::ON;
    command.friction_speed_rad_s = 25;
    for (unsigned id : {2U, 4U})
    {
        dji_snapshot[id].online = true;
        dji_snapshot[id].output_speed = 25;
    }
    dm_snapshot.ready = true;
    Event();
    Tick(command);
    assert(!dm_enabled && MessageCenter::Shoot_Event_Queue.Empty());
    assert(dm_mode_requests == (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::MIT && kShootConfig.dm_loader_mit_kd == 0 ? 0U : 1U));
    dm_confirmed = true;
    Tick(command);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::MIT && kShootConfig.dm_loader_mit_kd == 0)
    {
        assert(!dm_enabled && !Shoot_LoaderReady());
        std::cout << "PASS MIT unconfigured inhibition\n";
        return 0;
    }
    assert(dm_enabled);
    Tick(command); // Recovery first ready sample clears queued work.
    Tick(command);
    assert(Shoot_LoaderReady() && Shoot_FrictionReady());
    dji_snapshot[2].output_speed = 17.5f; // 70% holds an existing permit under load.
    Tick(command);
    assert(Shoot_FrictionReady() && dm_enabled);
    dji_snapshot[2].output_speed = 17.49f;
    Tick(command);
    assert(!Shoot_FrictionReady() && dm_enabled);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 0);
    dji_snapshot[2].output_speed = 19.99f; // Must recover to 80%, not oscillate at 70%.
    Tick(command);
    assert(!Shoot_FrictionReady() && dm_enabled);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 0);
    dji_snapshot[2].output_speed = 20;
    Tick(command);
    assert(Shoot_FrictionReady() && dm_enabled);
    dji_snapshot[4].output_speed = -25; // Reverse rotation is not a valid speed magnitude.
    Tick(command);
    assert(!Shoot_FrictionReady() && dm_enabled);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 0);
    dji_snapshot[4].output_speed = 30; // No upper matching window.
    Tick(command);
    assert(Shoot_FrictionReady() && dm_enabled);
    command.friction_mode = FrictionMode::OFF;
    Tick(command);
    assert(!Shoot_FrictionReady() && dm_enabled);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 0);
    command.friction_mode = FrictionMode::ON;
    dji_snapshot[2].output_speed = 19;
    Tick(command);
    assert(!Shoot_FrictionReady() && dm_enabled);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 0);
    for (unsigned id : {2U, 4U}) { dji_snapshot[id].output_speed = 25; }
    Tick(command);
    Tick(command);
    Tick(command);
    assert(Shoot_FrictionReady() && Shoot_LoaderReady());
    Event();
    Tick(command);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED)
        Near(dm_speed, kShootConfig.dm_loader_speed_limit_rad_s);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::MIT)
        Near(dm_torque, kShootConfig.dm_loader_torque_limit_nm);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::POSITION_SPEED)
        Near(dm_position, 2.09439510239f);
    dm_snapshot.feedback.total_position = 2.0f;
    dm_snapshot.feedback.position = 2.0f;
    Tick(command);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED)
        Near(dm_speed, 10 * (2.09439510239f - 2));
    Event();
    Tick(command);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::POSITION_SPEED)
        Near(dm_position, 4.18879020479f);
    command.loader_mode = LoaderMode::BURST;
    command.shoot_rate_hz = 1;
    Tick(command);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED)
        Near(dm_speed, 2.09439510239f);
    dji_snapshot[2].output_speed = 0;
    Tick(command);
    assert(dm_enabled && !Shoot_FrictionReady());
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 0);
    dji_snapshot[2].output_speed = 25;
    Tick(command);
    Tick(command);
    assert(dm_enabled && Shoot_FrictionReady());
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 2.09439510239f);
    command.loader_mode = LoaderMode::REVERSE;
    command.loader_speed_rad_s = 3;
    Tick(command);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED)
        Near(dm_speed, -3);
    dji_snapshot[2].ready = false;
    dji_snapshot[2].online = false;
    Tick(command);
    assert(dm_enabled && !Shoot_FrictionReady());
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED) Near(dm_speed, 0);
    Event();
    dji_snapshot[2].online = true;
    command.loader_mode = LoaderMode::STOP;
    Tick(command);
    Tick(command);
    Tick(command);
    assert(MessageCenter::Shoot_Event_Queue.Empty());
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED)
        Near(dm_speed, 0);
    Event();
    ++recovery_generation; // Reset and new ready feedback occur between control ticks.
    Tick(command);
    assert(MessageCenter::Shoot_Event_Queue.Empty());
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::SPEED)
        Near(dm_speed, 0);
    dm_snapshot.fault = true;
    Event();
    Tick(command);
    assert(MessageCenter::Shoot_Event_Queue.Empty() && !Shoot_LoaderReady());
    dm_snapshot.fault = false;
    Tick(command);
    Tick(command);
    command.shoot_mode = ShootMode::OFF;
    Tick(command);
    assert(!dm_enabled && !dji_enabled[2] && !dji_enabled[4]);
    if (kShootConfig.dm_loader_mode == Enum_DMMotor_Mode::POSITION_SPEED)
    {
        command.shoot_mode = ShootMode::ON;
        dm_snapshot.feedback.position = 12.5f;
        dm_snapshot.feedback.total_position = 12.5f;
        Tick(command);
        Tick(command);
        Tick(command);
        Event();
        Tick(command);
        assert(!dm_enabled && !Shoot_LoaderReady());
        for (unsigned i = 0; i < 10; ++i)
            Tick(command);
        assert(!dm_enabled);
        command.shoot_mode = ShootMode::OFF;
        Tick(command);
        dm_snapshot.feedback.position = dm_snapshot.feedback.total_position = 0;
        command.shoot_mode = ShootMode::ON;
        Tick(command);
        Tick(command);
        Tick(command);
        assert(Shoot_LoaderReady());
    }
    std::cout << "PASS local DM single-shot accumulation, continuous/reverse, recovery drop, friction gate and OFF\n";
}
