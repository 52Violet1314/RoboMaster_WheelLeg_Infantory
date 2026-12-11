#ifndef __APP_LQR_STARTUP_HPP__
#define __APP_LQR_STARTUP_HPP__

typedef struct {
    bool allow_lqr;
    bool hold_short_length;
    bool swing_left_enable;
    bool swing_right_enable;
    float leg_length_target_m;
    float swing_error_l_rad;
    float swing_error_r_rad;
} LqrStartupCommand_t;

void LqrStartup_Init(void);
/* STARTUP_SWING_CONTROL_ENABLE=0：普通LQR开关短腿放行，无等待/动作。
 * =1：进入实验性收腿、摆腿、交接状态机，与起身摆腿输出共用开关。 */
/* 失能时记录当前开关位置，恢复后需重新拨动开关。 */
void LqrStartup_Cancel(bool lqr_switch);
LqrStartupCommand_t LqrStartup_Update(float dt_s, bool lqr_switch, bool enabled,
                                     float pitch_rad, float roll_rad,
                                     float l0_l, float l0_r, float theta_l, float theta_r);

#endif
