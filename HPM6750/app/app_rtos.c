/*
 * app_rtos.c —— 任务创建与 RTOS 钩子
 */
#include "app_rtos.h"

#include <stdio.H>

#include "board.h"
#include "hpm_mchtmr_drv.h"

#include "app_state.h"
#include "app_config.h"
#include "app_log.h"
#include "control.h"
#include "app_ins.h"
#include "app_remote.h"
#include "app_boardlink.h"
#include "app_shell.h"

static TaskHandle_t s_Tasks[APP_TASK_ID_COUNT];
static const char *const s_names[APP_TASK_ID_COUNT] = {
    "CTRL", "REMOTE", "INS", "LINK", "SHELL", "DEFAULT",
};
static volatile uint32_t s_Jitter_Us;

TaskHandle_t App_Rtos_Task(App_Task_Id_t Id)
{
    return (Id < APP_TASK_ID_COUNT) ? s_Tasks[Id] : NULL;
}

const char *App_Rtos_Task_Name(App_Task_Id_t Id)
{
    return (Id < APP_TASK_ID_COUNT) ? s_names[Id] : "?";
}

uint32_t App_Rtos_Ctrl_Jitter_Us(void)
{
    return s_Jitter_Us;
}

/* ------------------------------------------------------------------------- *
 * 任务体
 * ------------------------------------------------------------------------- */
static void task_ctrl(void *param)
{
    TickType_t Last = xTaskGetTickCount();
    uint32_t Prev_Us = (uint32_t)(mchtmr_get_count(HPM_MCHTMR) / 24U);

    (void)param;
    for (;;) {
        const uint32_t Now_Us = (uint32_t)(mchtmr_get_count(HPM_MCHTMR) / 24U);
        const uint32_t Period_Us = Now_Us - Prev_Us;
        Prev_Us = Now_Us;
        s_Jitter_Us = (Period_Us > (APP_PERIOD_CTRL_MS * 1000U))
                          ? (Period_Us - APP_PERIOD_CTRL_MS * 1000U) : 0U;

        App_Control_Step_1ms();
        vTaskDelayUntil(&Last, pdMS_TO_TICKS(APP_PERIOD_CTRL_MS));
    }
}

static void task_remote(void *param)
{
    TickType_t Last = xTaskGetTickCount();

    (void)param;
    for (;;) {
        App_Remote_Poll();
        vTaskDelayUntil(&Last, pdMS_TO_TICKS(APP_PERIOD_REMOTE_MS));
    }
}

static void task_ins(void *param)
{
    TickType_t Last = xTaskGetTickCount();

    (void)param;
    for (;;) {
        App_Ins_Poll();
        vTaskDelayUntil(&Last, pdMS_TO_TICKS(APP_PERIOD_INS_MS));
    }
}

static void task_link(void *param)
{
    TickType_t Last = xTaskGetTickCount();

    (void)param;
    for (;;) {
        App_Boardlink_Step();
        vTaskDelayUntil(&Last, pdMS_TO_TICKS(APP_PERIOD_LINK_MS));
    }
}

static void task_shell(void *param)
{
    TickType_t Last = xTaskGetTickCount();

    (void)param;
    for (;;) {
        App_Shell_Poll();
        vTaskDelayUntil(&Last, pdMS_TO_TICKS(APP_PERIOD_SHELL_MS));
    }
}

static void task_default(void *param)
{
    uint32_t Tick = 0U;

    (void)param;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(APP_PERIOD_DEFAULT_MS));
        Tick++;
        /* 心跳：每 5s 一行，方便判断固件是不是还活着 */
        if ((Tick % 10U) == 0U) {
            LOG_I("heartbeat mode=%s cyc=%lu max=%lu us jit=%lu us heap=%lu",
                  App_Mode_Name(g_App.Mode),
                  (unsigned long)g_App.Ctrl_Cycles,
                  (unsigned long)g_App.Ctrl_Max_Us,
                  (unsigned long)s_Jitter_Us,
                  (unsigned long)xPortGetFreeHeapSize());
        }
    }
}

/* ------------------------------------------------------------------------- *
 * 创建任务
 * ------------------------------------------------------------------------- */
static void Create_One(App_Task_Id_t Id, TaskFunction_t fn, uint32_t stack, UBaseType_t prio)
{
    BaseType_t Res = xTaskCreate(fn, s_names[Id], (configSTACK_DEPTH_TYPE)stack, NULL, prio, &s_Tasks[Id]);

    if (Res != pdPASS) {
        printf("task %s create failed\r\n", s_names[Id]);
        s_Tasks[Id] = NULL;
    }
}

void App_Rtos_Start(void)
{
    Create_One(APP_TASK_CTRL,    task_ctrl,    APP_STACK_CTRL,    APP_PRIO_CTRL);
    Create_One(APP_TASK_REMOTE,  task_remote,  APP_STACK_REMOTE,  APP_PRIO_REMOTE);
    Create_One(APP_TASK_INS,     task_ins,     APP_STACK_INS,     APP_PRIO_INS);
    Create_One(APP_TASK_LINK,    task_link,    APP_STACK_LINK,    APP_PRIO_LINK);
    Create_One(APP_TASK_SHELL,   task_shell,   APP_STACK_SHELL,   APP_PRIO_SHELL);
    Create_One(APP_TASK_DEFAULT, task_default, APP_STACK_DEFAULT, APP_PRIO_DEFAULT);

    LOG_T("rtos", "调度器启动，共 %d 个任务", (int)APP_TASK_ID_COUNT);
    vTaskStartScheduler();

    /* 走到这里说明堆不够 */
    for (;;) {
    }
}

/* ------------------------------------------------------------------------- *
 * RTOS 钩子
 * ------------------------------------------------------------------------- */
void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    printf("!! malloc failed, free heap = %lu\r\n", (unsigned long)xPortGetFreeHeapSize());
    for (;;) {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *Name)
{
    (void)task;
    taskDISABLE_INTERRUPTS();
    printf("!! stack overflow: %s\r\n", (Name != NULL) ? Name : "?");
    for (;;) {
    }
}
