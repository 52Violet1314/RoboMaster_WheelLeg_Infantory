#ifndef __APP_STARTUP_SWING_HPP__
#define __APP_STARTUP_SWING_HPP__

/* 起身专用摆腿力矩（N·m），正值沿地面系腿角增大方向。 */
float StartupSwing_CalculateTorque(bool enabled, float remaining_rad, float angular_rate_rad_s);

#endif
