/*
 * app_shell.c —— 调试命令行实现
 *
 * 注意：这是**台架调试工具**，不是生产功能。它可以强制给单台电机下发力矩
 * （motor test），上车后请把 APP_MOTOR_OUTPUT_ENABLE 置 0 再编译，或直接
 * 不接 USB 线。
 */
#include "app_shell.h"

#include <stdio.H>
#include <string.H>
#include <stdlib.H>
#include <math.H>

#include "board.h"
#include "hpm_uart_drv.h"
#include "FreeRTOS.h"
#include "task.h"

#include "app_log.h"
#include "app_state.h"
#include "app_config.h"
#include "motor_bus.h"
#include "app_ins.h"
#include "app_remote.h"
#include "app_boardlink.h"
#include "control.h"
#include "mpc_bench.h"
#include "app_rtos.h"

/* ------------------------------------------------------------------------- *
 * UART0 接收
 *
 * 注意：Bsp_Uart.c 已经用 SDK_DECLARE_EXT_ISR_M 为 IRQn_UART0 声明了中断入口，
 * 这里如果再声明一次会 "multiple definition of default_isr_xx"。所以控制台
 * 接收直接复用 Bsp_Uart 的 UART0 实例（配置与 SDK console 一致：115200 8N1，
 * 只开 RX，TX 仍由 printf 轮询）。
 * ------------------------------------------------------------------------- */
#define SHELL_LINE_MAX   96U

BSP_NONCACHE static uint8_t s_Rx[256];       /* 2 的幂 */
static Bsp_Uart_t     s_Uart;
static Bsp_Uart_Cfg_t s_Cfg;
static char     s_Line[SHELL_LINE_MAX];
static uint32_t s_Line_Len;

void App_Shell_Init(void)
{
    s_Cfg.base          = HPM_UART0;
    s_Cfg.irq           = IRQn_UART0;
    s_Cfg.irq_priority  = 4U;
    s_Cfg.baudrate      = BOARD_CONSOLE_UART_BAUDRATE;
    s_Cfg.data_bits     = 8U;
    s_Cfg.parity        = BSP_UART_PARITY_NONE;
    s_Cfg.stop_bits     = 1U;
    s_Cfg.fifo_enable   = true;
    s_Cfg.flow_control  = false;
    s_Cfg.rx_mode       = BSP_UART_RX_IRQ;
    s_Cfg.tx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_dma_ch     = BSP_DMA_INVALID_CH;
    s_Cfg.rx_idle_bits  = 0U;
    s_Cfg.rx_buf        = s_Rx;
    s_Cfg.rx_buf_size   = sizeof(s_Rx);
    s_Cfg.tx_buf        = NULL;
    s_Cfg.tx_buf_size   = 0U;
    s_Cfg.dma_rx_buf    = NULL;
    s_Cfg.dma_rx_half_size = 0U;
    s_Cfg.rs485.mode    = BSP_RS485_NONE;

    if (Bsp_Uart_Attach(&s_Uart, &s_Cfg) == BSP_OK) {
        (void)Bsp_Uart_Init(&s_Uart);
        (void)Bsp_Uart_Start(&s_Uart);
    }
}

/* ------------------------------------------------------------------------- *
 * 命令实现
 * ------------------------------------------------------------------------- */
static void Cmd_Help(void)
{
    App_Log_Raw("\r\n"
        "命令列表:\r\n"
        "  help                    本帮助\r\n"
        "  status                  运行状态总览\r\n"
        "  motor                   电机反馈一览\r\n"
        "  motor on|off|zero       使能/失能/零力矩\r\n"
        "  motor test <0-5> <Nm>   单台电机力矩测试（危险，仅台架）\r\n"
        "  can                     总线统计与波特率\r\n"
        "  can speed <arb> <data>  运行时改波特率，如: can speed 1000000 5000000\r\n"
        "  can loop                 CAN 内部回环自检（不需要外接电机）\r\n"
        "  can send <id> <hex...>  发一帧原始帧，如: can send 91 FF FF FF FF FF FF FF FC\r\n"
        "  leg                     腿长/腿角解算结果\r\n"
        "  imu                     姿态数据\r\n"
        "  imu zero                当前姿态记为零点\r\n"
        "  remote                  遥控通道\r\n"
        "  remote cal              摇杆中位标定（摇杆回中后执行）\r\n"
        "  link                    板间通信统计\r\n"
        "  ctrl                    控制状态\r\n"
        "  ctrl reset              清故障锁存\r\n"
        "  mpc [iters] [runs]       MPC 计算耗时（默认 50 次迭代 / 100 样本）\r\n"
        "  tasks                   任务栈水位\r\n"
        "\r\n");
}

static void Cmd_Status(void)
{
    App_Log("shell", "mode=%s enabled=%d fault=0x%08lX",
            App_Mode_Name(g_App.Mode), (int)App_Control_Enabled(),
            (unsigned long)g_App.Fault);
    App_Log("shell", "imu=%s pitch=%.3f rad roll=%.3f rad yaw=%.3f rad",
            g_App.Imu.Online ? "online" : "OFFLINE",
            (double)g_App.Imu.Pitch_Rad, (double)g_App.Imu.Roll_Rad,
            (double)g_App.Imu.Yaw_Rad);
    App_Log("shell", "remote=%s leg_knob=%.2f target_len=%.3f m",
            g_App.Remote.Online ? "online" : "OFFLINE",
            (double)g_App.Remote.Leg_Knob, (double)g_App.Target.Leg_Length_M);
    App_Log("shell", "motors=0x%02lX/%02lX  ctrl=%lu cycles, max=%lu us, overrun=%lu",
            (unsigned long)g_App.Bus.Online_Mask,
            (unsigned long)((1UL << MOT_ROLE_COUNT) - 1UL),
            (unsigned long)g_App.Ctrl_Cycles,
            (unsigned long)g_App.Ctrl_Max_Us,
            (unsigned long)g_App.Ctrl_Overrun);
    App_Log("shell", "link=%s rx=%lu tx=%lu crc_err=%lu",
            g_App.Link.Online ? "online" : "OFFLINE",
            (unsigned long)g_App.Link.Rx_Frames, (unsigned long)g_App.Link.Tx_Frames,
            (unsigned long)g_App.Link.Crc_Errors);
}

static void Cmd_Motor(void)
{
    for (uint32_t I = 0U; I < MOT_ROLE_COUNT; I++) {
        const Dm_Motor_t *M = Motor_Bus_Get((Motor_Role_t)I);
        App_Log_Raw("  [%lu] %-8s id=0x%03X pos=%7.3f vel=%8.3f trq=%6.3f "
                    "Tmos=%3.0f Tcoil=%3.0f err=%u rx=%lu%s\r\n",
                    (unsigned long)I, M->Name, (unsigned)M->Id,
                    (double)M->Fb.Pos_Rad, (double)M->Fb.Vel_Rad_S,
                    (double)M->Fb.Torque_Nm, (double)M->Fb.Temp_Mos_C,
                    (double)M->Fb.Temp_Coil_C, (unsigned)M->Fb.Err,
                    (unsigned long)M->Rx_Count,
                    Dm_Motor_Online(M, App_Tick_Ms()) ? "" : "  <-- offline");
    }
}

static void Cmd_Motor_Test(int Argc, char **Argv)
{
    int Idx;
    float Torque;
    Dm_Motor_t *M;

    if (Argc < 3) {
        App_Log("shell", "用法: motor test <0-5> <Nm>");
        return;
    }
#if !APP_MOTOR_OUTPUT_ENABLE
    App_Log("shell", "已编译关闭电机输出 (APP_MOTOR_OUTPUT_ENABLE=0)");
    return;
#else
    Idx = atoi(Argv[1]);
    Torque = (float)atof(Argv[2]);
    if ((Idx < 0) || (Idx >= (int)MOT_ROLE_COUNT)) {
        App_Log("shell", "索引越界 0..%d", (int)MOT_ROLE_COUNT - 1);
        return;
    }
    if (g_App.Mode != APP_MODE_DISABLED) {
        App_Log("shell", "拒绝执行：先让开关回到中位/下位（当前 %s）", App_Mode_Name(g_App.Mode));
        return;
    }
    M = Motor_Bus_Get((Motor_Role_t)Idx);
    if (!Dm_Motor_Online(M, App_Tick_Ms())) {
        App_Log("shell", "拒绝执行：该电机无反馈");
        return;
    }
    /* 交给控制任务消费：直接发帧会被 1ms 的零力矩输出立刻覆盖 */
    App_Log("shell", "警告：%s 下发 %.2f Nm，3 秒后自动归零（由控制任务执行）",
            M->Name, (double)Torque);
    Motor_Bus_Set_Test_Torque((Motor_Role_t)Idx, Torque, 3000U);
#endif
}

static void Cmd_Can(int Argc, char **Argv)
{
    if ((Argc >= 4) && (strcmp(Argv[1], "speed") == 0)) {
        const uint32_t Arb = (uint32_t)strtoul(Argv[2], NULL, 0);
        /* 改波特率会 deinit/init CAN 外设，控制任务正在发帧时做这件事是未定义行为 */
        if (g_App.Mode != APP_MODE_DISABLED) {
            App_Log("shell", "拒绝执行：请先让开关回到中位/下位（当前 %s）",
                    App_Mode_Name(g_App.Mode));
            return;
        }
        const uint32_t Data = (uint32_t)strtoul(Argv[3], NULL, 0);
        if (Motor_Bus_Set_Bitrate(Arb, Data) == BSP_OK) {
            App_Log("shell", "波特率已改为 arb=%lu data=%lu，记得同步改电机里的配置",
                    (unsigned long)Arb, (unsigned long)Data);
        } else {
            App_Log("shell", "改波特率失败，已回滚");
        }
        return;
    }

    /* CAN 内部回环自检：切到 loopback 发 6 帧合成达妙反馈并自己收回解码 */
    if ((Argc >= 2) && (strcmp(Argv[1], "loop") == 0)) {
        Motor_Bus_Loopback_Request();
        for (uint32_t I = 0U; (I < 200U) && !Motor_Bus_Loopback_Done(); I++) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        if (!Motor_Bus_Loopback_Done()) {
            App_Log("shell", "回环自检超时：控制任务没有响应");
            return;
        }
        {
            const Motor_Bus_Loopback_t *Res = Motor_Bus_Loopback_Result();
            App_Log("shell", "CAN 回环: sent=%lu recv=%lu decoded=%lu err=%lu -> %s",
                    (unsigned long)Res->Sent, (unsigned long)Res->Received,
                    (unsigned long)Res->Decoded, (unsigned long)Res->Errors,
                    Res->Ok ? "OK" : "FAIL");
            App_Log("shell", "  控制器统计: tx_ok=%lu rx_ok=%lu rx_drop=%lu busoff=%lu",
                    (unsigned long)Res->Tx_Ok, (unsigned long)Res->Rx_Ok,
                    (unsigned long)Res->Rx_Drop, (unsigned long)Res->Busoff);
            if (!Res->Ok) {
                App_Log("shell", "排查：波特率是否与电机配置一致 / 终端电阻 / 控制器是否进入 error-passive");
            }
        }
        return;
    }

    if ((Argc >= 3) && (strcmp(Argv[1], "send") == 0)) {
        uint8_t Buf[64];
        uint8_t Len = 0U;
        const uint32_t Id = (uint32_t)strtoul(Argv[2], NULL, 16);

        for (int I = 3; (I < Argc) && (Len < sizeof(Buf)); I++) {
            Buf[Len++] = (uint8_t)strtoul(Argv[I], NULL, 16);
        }
        if (Motor_Bus_Send_Raw(Id, Buf, Len, true, true) == BSP_OK) {
            App_Log("shell", "已发送 id=0x%lX len=%u", (unsigned long)Id, (unsigned)Len);
        } else {
            App_Log("shell", "发送失败（总线忙/离线）");
        }
        return;
    }

    App_Log("shell", "can: arb=%lu data=%lu  tx=%lu fail=%lu rx=%lu timeout=%lu",
            (unsigned long)Motor_Bus_Bitrate_Arb(),
            (unsigned long)Motor_Bus_Bitrate_Data(),
            (unsigned long)g_App.Bus.Tx_Frames,
            (unsigned long)g_App.Bus.Tx_Fail,
            (unsigned long)g_App.Bus.Rx_Frames,
            (unsigned long)g_App.Bus.Fbk_Timeout);
    App_Log("shell", "can: busoff=%lu err=%lu online=0x%02lX",
            (unsigned long)Motor_Bus_Can()->stats.busoff,
            (unsigned long)Motor_Bus_Can()->stats.err_events,
            (unsigned long)Motor_Bus_Online_Mask());
    App_Log("shell", "用 'can speed <arb> <data>' / 'can send <id> <hex..>' 调试");
}

static void Cmd_Leg(void)
{
    for (uint32_t Side = 0U; Side < LEG_COUNT; Side++) {
        const App_Leg_t *L = &g_App.Leg[Side];
        const App_Ctrl_Out_t *O = &g_App.Out[Side];
        App_Log_Raw("  %s L0=%.4f m dL0=%+.3f m/s phi0=%.3f rad phi1=%.3f phi2=%.3f "
                    "phi3=%.3f phi4=%.3f | F0=%+.2f N Tp=%+.2f Nm T1=%+.2f T2=%+.2f Fw=%+.2f N\r\n",
                    (Side == LEG_L) ? "L" : "R",
                    (double)L->L0_M, (double)L->DL0_M_S, (double)L->Phi0_Rad,
                    (double)L->Phi1_Rad, (double)L->Phi2_Rad, (double)L->Phi3_Rad,
                    (double)L->Phi4_Rad,
                    (double)O->F0_N, (double)O->Tp_Nm,
                    (double)O->T1_Nm, (double)O->T2_Nm, (double)O->Fw_N);
    }
}

static void Cmd_Imu(int Argc, char **Argv)
{
    if ((Argc >= 2) && (strcmp(Argv[1], "zero") == 0)) {
        App_Ins_Zero();
        App_Log("shell", "已经在当前姿态记录零点");
        return;
    }
    App_Log("shell", "pitch=%.3f roll=%.3f yaw=%.3f rad",
            (double)g_App.Imu.Pitch_Rad, (double)g_App.Imu.Roll_Rad,
            (double)g_App.Imu.Yaw_Rad);
    App_Log("shell", "gyro=(%.3f %.3f %.3f) rad/s  acc=(%.2f %.2f %.2f) m/s^2",
            (double)g_App.Imu.Gyro_X, (double)g_App.Imu.gyro_y, (double)g_App.Imu.gyro_z,
            (double)g_App.Imu.Acc_X, (double)g_App.Imu.acc_y, (double)g_App.Imu.acc_z);
    App_Log("shell", "frames=%lu crc_err=%lu online=%d",
            (unsigned long)App_Ins_Frames(), (unsigned long)App_Ins_Crc_Errors(),
            (int)App_Ins_Online());
}

static void Cmd_Remote(int Argc, char **Argv)
{
    if ((Argc >= 2) && (strcmp(Argv[1], "cal") == 0)) {
        App_Remote_Calibrate();
        App_Log("shell", "摇杆中位已标定");
        return;
    }
    {
        const int16_t *Ch = App_Remote_Channels();
        App_Log_Raw("  raw: %d %d %d %d %d %d %d %d | %d %d %d %d %d %d %d %d\r\n",
                    Ch[0], Ch[1], Ch[2], Ch[3], Ch[4], Ch[5], Ch[6], Ch[7],
                    Ch[8], Ch[9], Ch[10], Ch[11], Ch[12], Ch[13], Ch[14], Ch[15]);
    }
    App_Log("shell", "online=%d frames=%lu err=%lu knob=%.2f v_set=%.2f m/s w_set=%.2f rad/s",
            (int)App_Remote_Online(), (unsigned long)App_Remote_Frames(),
            (unsigned long)App_Remote_Errors(), (double)g_App.Remote.Leg_Knob,
            (double)g_App.Target.V_Set_M_S, (double)g_App.Target.W_Set_Rad_S);
}

static void Cmd_Link(void)
{
    const BoardLink_GimbalState_t *G = App_Boardlink_Gimbal();
    App_Log("shell", "rs485: online=%d rx=%lu tx=%lu crc_err=%lu bytes=%lu",
            (int)App_Boardlink_Online(), (unsigned long)g_App.Link.Rx_Frames,
            (unsigned long)g_App.Link.Tx_Frames,
            (unsigned long)g_App.Link.Crc_Errors, (unsigned long)g_App.Link.Rx_Bytes);
    App_Log("shell", "gimbal: pitch=%.2f deg yaw=%.2f deg target_pitch=%.2f deg flags=0x%02X",
            (double)G->pitch, (double)G->yaw, (double)G->target_pitch,
            (unsigned)G->control_flags);
}

static void Cmd_Tasks(void)
{
    for (uint32_t I = 0U; I < APP_TASK_ID_COUNT; I++) {
        TaskHandle_t H = App_Rtos_Task((App_Task_Id_t)I);
        if (H == NULL) {
            continue;
        }
        App_Log_Raw("  %-8s stack_free=%lu words\r\n",
                    App_Rtos_Task_Name((App_Task_Id_t)I),
                    (unsigned long)uxTaskGetStackHighWaterMark(H));
    }
    App_Log("shell", "free heap = %lu bytes", (unsigned long)xPortGetFreeHeapSize());
}

/* ------------------------------------------------------------------------- *
 * 行解析 / 分发
 * ------------------------------------------------------------------------- */
static void Shell_Exec(char *line)
{
    char *Argv[12];
    int Argc = 0;
    char *P = line;

    while ((*P != '\0') && (Argc < 12)) {
        while ((*P == ' ') || (*P == '\t')) {
            *P++ = '\0';
        }
        if (*P == '\0') {
            break;
        }
        Argv[Argc++] = P;
        while ((*P != '\0') && (*P != ' ') && (*P != '\t')) {
            P++;
        }
    }
    if (Argc == 0) {
        return;
    }

    if (strcmp(Argv[0], "help") == 0) {
        Cmd_Help();
    } else if (strcmp(Argv[0], "status") == 0) {
        Cmd_Status();
    } else if (strcmp(Argv[0], "motor") == 0) {
        if (Argc == 1) {
            Cmd_Motor();
        } else if (strcmp(Argv[1], "test") == 0) {
            Cmd_Motor_Test(Argc, Argv);
        } else if (strcmp(Argv[1], "on") == 0) {
            Motor_Bus_Enable_All(true);
            App_Log("shell", "全部电机已使能");
        } else if (strcmp(Argv[1], "off") == 0) {
            Motor_Bus_Enable_All(false);
            App_Log("shell", "全部电机已失能");
        } else if (strcmp(Argv[1], "zero") == 0) {
            Motor_Bus_Zero_Output();
            App_Log("shell", "已下发零力矩");
        } else {
            App_Log("shell", "未知子命令: motor %s", Argv[1]);
        }
    } else if (strcmp(Argv[0], "can") == 0) {
        Cmd_Can(Argc, Argv);
    } else if (strcmp(Argv[0], "leg") == 0) {
        Cmd_Leg();
    } else if (strcmp(Argv[0], "imu") == 0) {
        Cmd_Imu(Argc, Argv);
    } else if (strcmp(Argv[0], "remote") == 0) {
        Cmd_Remote(Argc, Argv);
    } else if (strcmp(Argv[0], "link") == 0) {
        Cmd_Link();
    } else if (strcmp(Argv[0], "ctrl") == 0) {
        if ((Argc >= 2) && (strcmp(Argv[1], "reset") == 0)) {
            App_Control_Reset_Fault();
            App_Log("shell", "故障已清除，回到 DISABLED");
        } else {
            App_Log("shell", "mode=%s enabled=%d fault=0x%08lX last=%lu us",
                    App_Mode_Name(g_App.Mode), (int)App_Control_Enabled(),
                    (unsigned long)g_App.Fault, (unsigned long)App_Control_Last_Us());
        }
} else if (strcmp(Argv[0], "mpc") == 0) {
        /* mpc [迭代次数] [样本数]：显示 5 步 MPC 的计算耗时 */
        const uint32_t Iters = (Argc >= 2) ? (uint32_t)strtoul(Argv[1], NULL, 0) : 50U;
        const uint32_t Runs  = (Argc >= 3) ? (uint32_t)strtoul(Argv[2], NULL, 0) : 100U;
        App_Mpc_Bench_Run(Iters, Runs);
    } else if (strcmp(Argv[0], "tasks") == 0) {
        Cmd_Tasks();
    } else {
        App_Log("shell", "未知命令: %s（输入 help）", Argv[0]);
    }
}

void App_Shell_Poll(void)
{
    uint8_t Chunk[32];
    uint32_t N;

    N = Bsp_Uart_Read(&s_Uart, Chunk, sizeof(Chunk));
    for (uint32_t I = 0U; I < N; I++) {
        const uint8_t Byte = Chunk[I];
        if ((Byte == '\r') || (Byte == '\n')) {
            if (s_Line_Len > 0U) {
                s_Line[s_Line_Len] = '\0';
                App_Log_Raw("\r\n");
                Shell_Exec(s_Line);
                s_Line_Len = 0U;
            }
            App_Log_Raw("hpm6750> ");
        } else if ((Byte == 8U) || (Byte == 127U)) {          /* 退格 */
            if (s_Line_Len > 0U) {
                s_Line_Len--;
                App_Log_Raw("\b \b");
            }
        } else if (s_Line_Len < (SHELL_LINE_MAX - 1U)) {
            s_Line[s_Line_Len++] = (char)Byte;
            App_Log_Raw("%c", Byte);                          /* 回显 */
        }
    }
}

void App_Shell_Print_Banner(void)
{
    App_Log_Raw("\r\n"
        "============================================================\r\n"
        " RoboMaster 轮腿步兵 · HPM6750 主控固件 (core0 / FreeRTOS)\r\n"
        " Board : 野火 HPM6750 (BTB 核心板 + 底板)\r\n"
        " CPU   : %lu MHz    SDK: HPM SDK 1.12.1 (localized)\r\n"
        " 输入 help 查看调试命令\r\n"
        "============================================================\r\n"
        "hpm6750> ", (unsigned long)(board_get_cpu_freq() / 1000000UL));
}
