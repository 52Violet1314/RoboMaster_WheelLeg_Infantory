#include "bsp_UART.h"
#include "usart.h"
#include <string.h>

#define BSP_UART10_RX_BUFFER_SIZE 128U

static uint8_t s_uart10_rx_buf[BSP_UART10_RX_BUFFER_SIZE]
    __attribute__((aligned(32), section(".sram4")));

static void Bsp_UART10_StartReceiveInternal(void)
{
  SCB_InvalidateDCache_by_Addr((uint32_t *)s_uart10_rx_buf,
                               sizeof(s_uart10_rx_buf));
  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart10, s_uart10_rx_buf,
                                     sizeof(s_uart10_rx_buf));
  if (huart10.hdmarx != NULL) {
    __HAL_DMA_DISABLE_IT(huart10.hdmarx, DMA_IT_HT);
  }
}

void Bsp_UART10_Init(void)
{
  Bsp_UART10_StartReceiveInternal();
}

void Bsp_UART10_StartReceive(void)
{
  Bsp_UART10_StartReceiveInternal();
}

/* 由 USART10 DMA Receive-to-Idle 回调调用；回调在中断上下文执行。 */
void Bsp_UART10_RxEvent(uint16_t size)
{
  if (size == 0U) {
    Bsp_UART10_StartReceiveInternal();
    return;
  }
  if (size > sizeof(s_uart10_rx_buf)) {
    size = (uint16_t)sizeof(s_uart10_rx_buf);
  }

  SCB_InvalidateDCache_by_Addr((uint32_t *)s_uart10_rx_buf,
                               ((uint32_t)size + 31U) & ~31U);
  Bsp_UART10_RxCallback(s_uart10_rx_buf, size);
  Bsp_UART10_StartReceiveInternal();
}

void Bsp_UART10_ErrorRecover(void)
{
  SCB_InvalidateDCache_by_Addr((uint32_t *)s_uart10_rx_buf,
                               sizeof(s_uart10_rx_buf));
  Bsp_UART10_StartReceiveInternal();
}

// 全局变量定义
SBUS_Data_t SBUS_Data;
RingBuffer_t sbus_ring_buffer;

// 环形缓冲区初始化
void RingBuffer_Init(RingBuffer_t *rb)
{
  memset(rb->buffer, 0, SBUS_BUFFER_SIZE);
  rb->head = 0;
  rb->tail = 0;
  rb->length = 0;
  rb->overflow = 0;
  rb->frame_count = 0;
  rb->error_count = 0;
}

// 判断环形缓冲区是否为空
uint8_t RingBuffer_IsEmpty(RingBuffer_t *rb)
{
  return (rb->length == 0);
}

// 判断环形缓冲区是否已满
uint8_t RingBuffer_IsFull(RingBuffer_t *rb)
{
  return (rb->length == SBUS_BUFFER_SIZE);
}

// 获取环形缓冲区当前数据长度
uint16_t RingBuffer_GetLength(RingBuffer_t *rb)
{
  return rb->length;
}

// 向环形缓冲区写入一个字节
uint8_t RingBuffer_WriteByte(RingBuffer_t *rb, uint8_t data)
{
  if (RingBuffer_IsFull(rb))
  {
    rb->overflow = 1;
    return 0;  // 缓冲区已满，写入失败
  }
  
  rb->buffer[rb->head] = data;
  rb->head = (rb->head + 1) % SBUS_BUFFER_SIZE;
  rb->length++;
  
  return 1;  // 写入成功
}

// 从环形缓冲区读取一个字节
uint8_t RingBuffer_ReadByte(RingBuffer_t *rb, uint8_t *data)
{
  if (RingBuffer_IsEmpty(rb))
  {
    return 0;  // 缓冲区为空，读取失败
  }
  
  *data = rb->buffer[rb->tail];
  rb->tail = (rb->tail + 1) % SBUS_BUFFER_SIZE;
  rb->length--;
  
  return 1;  // 读取成功
}

// 向环形缓冲区写入多个字节
uint16_t RingBuffer_WriteData(RingBuffer_t *rb, uint8_t *data, uint16_t len)
{
  uint16_t written = 0;
  for (uint16_t i = 0; i < len; i++)
  {
    if (RingBuffer_WriteByte(rb, data[i]))
    {
      written++;
    }
    else
    {
      break;  // 缓冲区已满，停止写入
    }
  }
  return written;
}

// 从环形缓冲区读取多个字节
uint16_t RingBuffer_ReadData(RingBuffer_t *rb, uint8_t *data, uint16_t len)
{
  uint16_t read = 0;
  for (uint16_t i = 0; i < len; i++)
  {
    if (RingBuffer_ReadByte(rb, &data[i]))
    {
      read++;
    }
    else
    {
      break;  // 缓冲区为空，停止读取
    }
  }
  return read;
}

// 清空环形缓冲区
void RingBuffer_Clear(RingBuffer_t *rb)
{
  rb->head = 0;
  rb->tail = 0;
  rb->length = 0;
  rb->overflow = 0;
}

// SBUS环形缓冲区初始化
void SBUS_RingBuffer_Init(void)
{
  RingBuffer_Init(&sbus_ring_buffer);
}

// SBUS数据输入到环形缓冲区
void SBUS_Data_Input(RingBuffer_t *rb, uint8_t *data, uint16_t len)
{
  RingBuffer_WriteData(rb, data, len);
}

// 从环形缓冲区中解析SBUS数据帧
uint8_t SBUS_Frame_Parse_From_Buffer(RingBuffer_t *rb, SBUS_Data_t *sbus_data)
{
  uint16_t i = 0;
  uint8_t found = 0;
  uint8_t temp_buffer[SBUS_FRAME_SIZE];
  
  // 确保缓冲区中有足够的数据
  if (rb->length < SBUS_FRAME_SIZE)
  {
    return 0;
  }
  
  // 查找SBUS帧头
  for (i = 0; i <= rb->length - SBUS_FRAME_SIZE; i++)
  {
    // 计算当前要检查的位置
    uint16_t check_pos = (rb->tail + i) % SBUS_BUFFER_SIZE;
    
    // 找到帧头
    if (rb->buffer[check_pos] == SBUS_HEAD)
    {
      // 检查帧尾
      uint16_t end_pos = (check_pos + SBUS_FRAME_SIZE - 1) % SBUS_BUFFER_SIZE;
      if (rb->buffer[end_pos] == SBUS_END)
      {
        found = 1;
        break;
      }
    }
  }
  
  if (!found)
  {
    // 没有找到完整的帧，移动tail指针到当前检查位置的下一个，丢弃无效数据
    rb->tail = (rb->tail + i) % SBUS_BUFFER_SIZE;
    rb->length -= i;
    rb->error_count++;
    return 0;
  }
  
  // 移动tail指针到帧头位置
  rb->tail = (rb->tail + i) % SBUS_BUFFER_SIZE;
  rb->length -= i;
  
  // 读取完整的SBUS帧
  for (i = 0; i < SBUS_FRAME_SIZE; i++)
  {
    temp_buffer[i] = rb->buffer[rb->tail];
    rb->tail = (rb->tail + 1) % SBUS_BUFFER_SIZE;
    rb->length--;
  }
  
  // 解析SBUS数据帧
  if ((temp_buffer[0] != SBUS_HEAD) || (temp_buffer[24] != SBUS_END))
  {
    rb->error_count++;
    return 0;
  }

  /* SBUS has no CRC.  Its frame-lost and failsafe bits are therefore part of
   * the frame-validity check: never overwrite the last valid command with a
   * flagged frame. */
  if ((temp_buffer[23] & SBUS_FLAG_INVALID_MASK) != 0U)
  {
    sbus_data->SBUS_Status = Data_Error;
    rb->error_count++;
    return 0;
  }

  sbus_data->SBUS_Status = Data_Ok;

  sbus_data->Channel[0] = (((temp_buffer[1] | temp_buffer[2] << 8) & 0x07FF) - 1024);
  sbus_data->Channel[1] = (((temp_buffer[2] >> 3 | temp_buffer[3] << 5) & 0x07FF) - 1024);
  sbus_data->Channel[2] = (((temp_buffer[3] >> 6 | temp_buffer[4] << 2 | 
                            temp_buffer[5] << 10) & 0x07FF) - 1024);
  sbus_data->Channel[3] = (((temp_buffer[5] >> 1 | temp_buffer[6] << 7) & 0x07FF) - 1024);
  sbus_data->Channel[4] = (((temp_buffer[6] >> 4 | temp_buffer[7] << 4) & 0x07FF) - 1024);
  sbus_data->Channel[5] = (((temp_buffer[7] >> 7 | temp_buffer[8] << 1 | 
                            temp_buffer[9] << 9) & 0x07FF) - 1024);
  sbus_data->Channel[6] = (((temp_buffer[9] >> 2 | temp_buffer[10] << 6) & 0x07FF) - 1024);
  sbus_data->Channel[7] = (((temp_buffer[10] >> 5 | temp_buffer[11] << 3) & 0x07FF) - 1024);
  sbus_data->Channel[8] = (((temp_buffer[12] | temp_buffer[13] << 8) & 0x07FF) - 1024);
  sbus_data->Channel[9] = (((temp_buffer[13] >> 3 | temp_buffer[14] << 5) & 0x07FF) - 1024);
  sbus_data->Channel[10] = (((temp_buffer[14] >> 6 | temp_buffer[15] << 2 | 
                             temp_buffer[16] << 10) & 0x07FF) - 1024);
  sbus_data->Channel[11] = (((temp_buffer[16] >> 1 | temp_buffer[17] << 7) & 0x07FF) - 1024);
  sbus_data->Channel[12] = (((temp_buffer[17] >> 4 | temp_buffer[18] << 4) & 0x07FF) - 1024);
  sbus_data->Channel[13] = (((temp_buffer[18] >> 7 | temp_buffer[19] << 1 | 
                             temp_buffer[20] << 9) & 0x07FF) - 1024);
  sbus_data->Channel[14] = (((temp_buffer[20] >> 2 | temp_buffer[21] << 6) & 0x07FF) - 1024);
  sbus_data->Channel[15] = (((temp_buffer[21] >> 5 | temp_buffer[22] << 3) & 0x07FF) - 1024);
  
  rb->frame_count++;
  return 1;  // 解析成功
}
