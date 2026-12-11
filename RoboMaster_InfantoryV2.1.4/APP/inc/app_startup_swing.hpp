#ifndef __APP_STARTUP_SWING_HPP__
#define __APP_STARTUP_SWING_HPP__

/* 架空台架测试：总使能和 CH7 同时打开时，仅测试左腿摆动速度环。 */
#ifndef STARTUP_SWING_SPEED_TEST_ENABLE
#define STARTUP_SWING_SPEED_TEST_ENABLE 0
#endif

/* 实验性完整起身动作：状态机等待和摆腿输出必须同时启停。 */
#ifndef STARTUP_SWING_CONTROL_ENABLE
#define STARTUP_SWING_CONTROL_ENABLE 0
#endif

/* 起身专用摆腿输出，返回 VMC 坐标下的 Tp（N·m）。 */
#if STARTUP_SWING_CONTROL_ENABLE
float StartupSwing_CalculateTp(bool enabled, float remaining_rad, float angular_rate_rad_s);
#endif

#if STARTUP_SWING_SPEED_TEST_ENABLE
float StartupSwing_TestTargetRate(float normalized_stick);
float StartupSwing_TestTp(float target_rate_rad_s, float angular_rate_rad_s);
#endif

#endif
