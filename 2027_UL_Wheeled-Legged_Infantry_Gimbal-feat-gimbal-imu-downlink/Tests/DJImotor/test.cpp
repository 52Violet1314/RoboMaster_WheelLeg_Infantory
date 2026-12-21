#include "dji_motor.h"
#include "sys_timestamp.h"
#include <cassert>
#include <cstring>
#include <iostream>
uint32_t mask;
uint64_t now_us=1000999;
Clock SYS_Timestamp;
uint32_t HAL_GetTick() { return now_us/1000; }
uint32_t generation;
bool bus_ready=true;
struct Registration { uint32_t id; CAN_RxCallback_t callback; void* owner; } registrations[2];
unsigned count;
Struct_CAN_Tx_Msg sent{};
extern "C" bool BSP_CAN_IsBusReady(FDCAN_HandleTypeDef*) { return bus_ready; }
extern "C" uint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef*) { return generation; }
extern "C" bool BSP_CAN_RegisterCallback(uint32_t id,FDCAN_HandleTypeDef*,CAN_RxCallback_t callback,void* owner)
{ registrations[count++]={id,callback,owner}; return true; }
extern "C" bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg* message) { sent=*message; return true; }
void Feedback(unsigned index,FDCAN_HandleTypeDef* bus)
{
    uint8_t frame[8]{0,1,0,0,0,0,255,255};
    const auto& r=registrations[index];
    r.callback(bus,r.id,frame,8,r.owner);
}
int main()
{
    FDCAN_HandleTypeDef bus{1};
    Class_DJIMotor left,right;
    Struct_DJIMotor_Init_Config config{};
    config.hfdcan=&bus;
    config.motor_type=Enum_DJIMotor_Type::M3508;
    config.can_id=1;
    config.close_loop=DJI_MOTOR_SPEED_LOOP;
    config.outer_loop=DJI_MOTOR_SPEED_LOOP;
    config.speed_pid={7.5f,5,0,0,16000,16000,.001f,0,0,0,0,PID_D_First_DISABLE};
    assert(config.feedback_timeout_ms==10);
    assert(left.Init(config));
    config.can_id=2;
    assert(right.Init(config));
    Class_DJIMotor_Group pair;
    assert(pair.Init(&left,&right));
    assert(pair.RequestEnabled(true));
    Feedback(0,&bus);
    Feedback(1,&bus);
    pair.Control(100,200);
    assert(sent.data[0] || sent.data[1]);
    assert(left.speed_pid.Get_Integral_Error()>0);
    const uint64_t received=now_us;
    now_us=received+9999;
    assert(!left.GetDaemon().IsOnline()); // Coarse ms clock already crossed 10ms.
    assert(left.GetMotionSnapshot().ready); // Exact microsecond age remains below limit.
    Feedback(1,&bus);
    pair.Control(100,200);
    const uint8_t healthy_high=sent.data[2],healthy_low=sent.data[3];
    now_us=received+10000;
    assert(!left.GetMotionSnapshot().ready && left.GetMotionSnapshot().requested_enabled);
    Class_DJIMotor::ServiceAll();
    assert(sent.data[0]==0 && sent.data[1]==0);
    assert(sent.data[2]==healthy_high && sent.data[3]==healthy_low);
    assert(left.speed_pid.Get_Integral_Error()==0);
    Feedback(0,&bus);
    assert(left.GetMotionSnapshot().ready);
    assert(left.RequestEnabled(false));
    Feedback(0,&bus);
    assert(!left.GetMotionSnapshot().ready && !left.GetMotionSnapshot().requested_enabled);
    assert(left.RequestEnabled(true));
    ++generation;
    assert(!left.GetMotionSnapshot().ready);
    Feedback(0,&bus);
    assert(left.GetMotionSnapshot().ready);
    bus_ready=false;
    assert(!left.GetMotionSnapshot().ready);
    bus_ready=true;
    assert(left.GetMotionSnapshot().ready);
    std::cout << "PASS DJI exact 10ms, isolated group slot/PID zero, fresh recovery, false request and bus generation\n";
}
