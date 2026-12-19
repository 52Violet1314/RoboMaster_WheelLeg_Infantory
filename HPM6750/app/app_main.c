/*
 * app_main.c —— 上电入口
 *
 * 初始化顺序（每一步都打印结果，接串口就能看出卡在哪）：
 *   board_init()      时钟树 / 调试串口 / PMP
 *   App_Log_Init()    日志锁
 *   App_State_Init()  清全局状态
 *   Motor_Bus_Init()  CAN2 + 6 台达妙电机（1M/5M，FD+BRS）
 *   App_Ins_Init()    UART10 <- HiPNUC HI14
 *   App_Remote_Init() UART7  <- SBUS
 *   App_Boardlink_Init() UART1 <- 云台板 RS485
 *   App_Shell_Init()  UART0 接收中断
 *   App_Control_Init()PID / 平衡环 / 电机使能（0 力矩）
 *   App_Rtos_Start()  建任务、启动调度器
 */
#include <stdio.H>

#include "board.h"
#include "riscv/riscv_core.h"    /* enable_fpu()：硬件浮点构建必须先置 mstatus.FS */

#include "app_log.h"
#include "app_state.h"
#include "app_config.h"
#include "app_rtos.h"
#include "app_shell.h"
#include "motor_bus.h"
#include "app_ins.h"
#include "app_remote.h"
#include "app_boardlink.h"
#include "control.h"
#include "mpc_bench.h"

static void Report(const char *Name, Bsp_Status_t St)
{
    if (St == BSP_OK) {
        LOG_T("init", "%-12s OK", Name);
    } else {
        LOG_T("init", "%-12s FAIL (%d)", Name, (int)St);
    }
}

int main(void)
{
#if defined(__riscv_flen) && (__riscv_flen > 0)
    /* RISC-V 规定 mstatus.FS=0 时浮点寄存器不可用，第一条浮点指令就会 trap。
     * SDK 的启动代码不替我们开，所以硬浮点构建必须自己开，且要早于任何 float 运算。*/
    enable_fpu();
#endif
    board_init();              /* 时钟树 + 控制台 UART0 + PMP */

    App_Log_Init();
    App_State_Init();

    App_Shell_Print_Banner();

    LOG_T("init", "boot: %s, CPU %lu MHz",
          BOARD_NAME, (unsigned long)(board_get_cpu_freq() / 1000000UL));

    Report("can/motors", Motor_Bus_Init());
    Report("ins(hi14)",  App_Ins_Init());
    Report("remote(sbus)", App_Remote_Init());
    Report("boardlink", App_Boardlink_Init());

    App_Shell_Init();
    App_Control_Init();
    App_Mpc_Bench_Init();          /* 一次性构建 Φ/Γ/H，并打印耗时 */
#if APP_MPC_BENCH_AUTORUN
    /* 台架用：上电自动跑一次基准（结果同时写进 g_Mpc_Result，串口不通时用调试器读） */
    App_Mpc_Bench_Run(50U, 100U);
#endif

    LOG_T("init", "初始化完成，进入调度器");
    App_Rtos_Start();

    return 0;
}
