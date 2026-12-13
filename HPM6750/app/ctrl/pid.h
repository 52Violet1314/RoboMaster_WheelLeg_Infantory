/*
 * Pid.H —— 浮点 PID（带真实 Dt）
 *
 * 直接沿用 STM32 工程 APP/inc/app_pid.H 的实现语义：
 *   - 积分按“输出单位”限幅后回写积分状态，避免积分饱和；
 *   - 微分项 0.6/0.4 一阶滤波；
 *   - Ki 是否为 0 决定是否累加积分（失能时把 Ki 临时置 0 即可冻结）。
 */
#ifndef APP_PID_H
#define APP_PID_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float Target;
    float Current;
    float Error;
    float Last_Error;
    float Err_Int;       /* 单位：误差·s */
    float Dout;
    float Last_Dout;
    float Res;
} App_Pid_t;

void  App_Pid_Init(App_Pid_t *Pid, float Kp, float Ki, float Kd);
void  App_Pid_Reset(App_Pid_t *Pid);

/**
 * @brief 单步 PID
 * @param Iout_Max 积分项输出限幅（与返回值同单位）
 * @param res_max  总输出限幅
 * @param Dt       秒
 */
float App_Pid_Step(App_Pid_t *Pid, float Target, float Current,
                   float Iout_Max, float res_max, float Dt);

#ifdef __cplusplus
}
#endif

#endif /* APP_PID_H */
