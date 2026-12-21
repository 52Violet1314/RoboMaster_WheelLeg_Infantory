#ifndef __BSP_UART_H__
#define __BSP_UART_H__
#include <stdint.h>
#include "stm32h7xx_hal.h"  // 包含HAL基础定义
#define SBUS_HEAD 0X0F
#define SBUS_END 0X00
#define SBUS_FRAME_SIZE 25
#define SBUS_BUFFER_SIZE 250  // 10帧SBUS数据的大小
#define SBUS_FLAG_FRAME_LOST 0x04U
#define SBUS_FLAG_FAILSAFE   0x08U
#define SBUS_FLAG_INVALID_MASK (SBUS_FLAG_FRAME_LOST | SBUS_FLAG_FAILSAFE)

// SBUS数据状态枚举
typedef enum {
  Data_Error = 0,
  Data_Ok = 1,
} SBUS_Status_t;

// SBUS数据结构体
typedef struct {
  int16_t Channel[16];
  SBUS_Status_t SBUS_Status;
} SBUS_Data_t;

// 环形缓冲区结构体
typedef struct {
  uint8_t buffer[SBUS_BUFFER_SIZE];  // 缓冲区数组
  uint16_t head;                     // 写入指针
  uint16_t tail;                     // 读取指针
  uint16_t length;                   // 当前数据长度
  uint8_t overflow;                  // 溢出标志
  uint16_t frame_count;              // 解析成功的帧数
  uint16_t error_count;              // 解析错误的帧数
} RingBuffer_t;

// 外部变量声明
extern SBUS_Data_t SBUS_Data;
extern RingBuffer_t sbus_ring_buffer;

#ifdef __cplusplus
extern "C" {
#endif

// 环形缓冲区基础操作
void RingBuffer_Init(RingBuffer_t *rb);
uint8_t RingBuffer_IsEmpty(RingBuffer_t *rb);
uint8_t RingBuffer_IsFull(RingBuffer_t *rb);
uint16_t RingBuffer_GetLength(RingBuffer_t *rb);
uint8_t RingBuffer_WriteByte(RingBuffer_t *rb, uint8_t data);
uint8_t RingBuffer_ReadByte(RingBuffer_t *rb, uint8_t *data);
uint16_t RingBuffer_WriteData(RingBuffer_t *rb, uint8_t *data, uint16_t len);
uint16_t RingBuffer_ReadData(RingBuffer_t *rb, uint8_t *data, uint16_t len);
void RingBuffer_Clear(RingBuffer_t *rb);

// SBUS数据处理
void SBUS_RingBuffer_Init(void);
void SBUS_Data_Input(RingBuffer_t *rb, uint8_t *data, uint16_t len);
uint8_t SBUS_Frame_Parse_From_Buffer(RingBuffer_t *rb, SBUS_Data_t *sbus_data);

// USART10 串口设备（裁判系统常规链路）
void Bsp_UART10_Init(void);
void Bsp_UART10_StartReceive(void);
void Bsp_UART10_RxEvent(uint16_t size);
void Bsp_UART10_ErrorRecover(void);

/* 接收数据回调：BSP 中断中弱定义，APP 中强定义并送入协议解析。 */
void Bsp_UART10_RxCallback(const uint8_t *data, uint16_t length);

#ifdef __cplusplus
}
#endif

#endif
