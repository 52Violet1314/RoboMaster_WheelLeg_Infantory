#ifndef __APP_STEP_CLIMB_DEMO_HPP__
#define __APP_STEP_CLIMB_DEMO_HPP__

#include "app_stand_state.hpp"
#include <stdbool.h>

/* 台阶状态机编译开关；CH6 仍是运行时使能。 */
#define STEP_CLIMB_CONTROL_ENABLE              1
/* 测试模式复用台阶触发和后摆，完成后保持后摆，不收腿。 */
#define STEP_CLIMB_SWING_TEST_ENABLE           0
/* CH6 台架测试：左摇杆左右控制左腿腿长，右腿和轮毂零扭矩。 */
#define STEP_CLIMB_LEFT_LENGTH_TEST_ENABLE     0
/* 测试完整后摆和收腿；完成后禁止 LQR，腿长交还旋钮。 */
#define STEP_CLIMB_NO_LQR_TEST_ENABLE          0

/* CH6（Channel[6]）模式开关；保持 CH7=LQR、CH9=总使能由操作手控制。 */
#define STEP_CLIMB_SWITCH_THRESHOLD             100
#define STEP_CLIMB_DETECT_CONFIRM_S            0.020f
#define STEP_CLIMB_TARGET_LENGTH_M             0.140f
#define STEP_CLIMB_TARGET_REAR_ANGLE_RAD      -1.04719755f
#define STEP_CLIMB_LENGTH_MIN_M                0.128f
#define STEP_CLIMB_LENGTH_MAX_M                0.170f
#define STEP_CLIMB_ANGLE_TOLERANCE_RAD         0.08726646f
#define STEP_CLIMB_ARRIVAL_CONFIRM_S           0.010f
#define STEP_CLIMB_ACTION_TIMEOUT_S            3.0f
#define STEP_CLIMB_RELEASE_ANGLE_RAD           0.34906585f
#define STEP_CLIMB_RELEASE_CONFIRM_S           0.010f

typedef enum { STEP_CLIMB_IDLE, STEP_CLIMB_ARMED, STEP_CLIMB_SWING_REAR,
               STEP_CLIMB_TEST_HOLD,
               STEP_CLIMB_RETRACT, STEP_CLIMB_RECOVER, STEP_CLIMB_TEST_COMPLETE,
               STEP_CLIMB_FAULT_HOLD } StepClimbState_t;

typedef struct {
    bool force_not_up;
    bool override_leg_length;
    bool step_length_pid;
    bool swing_pid_enable;
    bool allow_lqr;
    float leg_length_target_m;
    float swing_target_rad;
} StepClimbCommand_t;

void StepClimb_Init(void);
StepClimbCommand_t StepClimb_Update(float dt, bool ch6_enable, bool total_enable,
                                    bool lqr_switch_enable, bool stand_up,
                                    float l0_l, float l0_r, float theta_l, float theta_r,
                                    float current_leg_target_m,
                                    bool swing_test_only, bool no_lqr_test);
StepClimbState_t StepClimb_GetState(void);

#endif
