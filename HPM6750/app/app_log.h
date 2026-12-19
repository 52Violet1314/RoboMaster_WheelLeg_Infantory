/*
 * App_Log.H —— 串口日志（UART0 控制台，115200 8N1）
 *
 * 为什么需要这层：SDK 的 printf 走控制台轮询发送，多个任务同时打印会互相
 * 插字符。这里用一把互斥锁把整行包起来，代价是“打印期间会阻塞其它任务”，
 * 因此 1ms 控制任务里禁止打印（本工程的控制任务确实不打印）。
 */
#ifndef APP_LOG_H
#define APP_LOG_H

#include <stdint.H>

#ifdef __cplusplus
extern "C" {
#endif

void App_Log_Init(void);

/** 带前缀和换行的日志（内部加锁，可在任意任务里调用） */
void App_Log(const char *Tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/** 不带时间戳的裸输出（调试/数据打印用，同样加锁） */
void App_Log_Raw(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* 固定级别前缀 */
#define LOG_I(...) App_Log("I", __VA_ARGS__)
#define LOG_W(...) App_Log("W", __VA_ARGS__)
#define LOG_E(...) App_Log("E", __VA_ARGS__)
#define LOG_D(...) App_Log("D", __VA_ARGS__)

/* 自定义 Tag（例如 LOG_T("init", "...")） */
#define LOG_T(Tag, ...) App_Log(Tag, __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* APP_LOG_H */
