#ifndef __APP_STARTUP_SWING_HPP__
#define __APP_STARTUP_SWING_HPP__

/* 架空台架测试：总使能和 CH7 同时打开时，仅测试左腿摆动速度环。 */
#ifndef STARTUP_SWING_SPEED_TEST_ENABLE
#define STARTUP_SWING_SPEED_TEST_ENABLE 0
#endif

/* 起身专用摆腿力矩（N·m），正值沿地面系腿角增大方向。 */
float StartupSwing_CalculateTorque(bool enabled, float remaining_rad, float angular_rate_rad_s);

#if STARTUP_SWING_SPEED_TEST_ENABLE
float StartupSwing_TestTargetRate(float normalized_stick);
float StartupSwing_TestTorque(float target_rate_rad_s, float angular_rate_rad_s);
#endif

#endif
