#ifndef LIB_RINGBUF_H
#define LIB_RINGBUF_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t *buf;
    uint32_t size;          /* 必须为 2 的幂（如 256 / 512 / 1024） */
    uint32_t mask;          /* size - 1，用于快速索引 */
    volatile uint32_t head; /* 写索引（生产者独占更新） */
    volatile uint32_t tail; /* 读索引（消费者独占更新） */
} Lib_RingBuf_t;

bool     Lib_RingBuf_Init(Lib_RingBuf_t *rb, uint8_t *buf, uint32_t size);  // 绑定外部数组并检查参数
void     Lib_RingBuf_Reset(Lib_RingBuf_t *rb);                              // 清空读写索引（须在收发均停止时调用）

uint32_t Lib_RingBuf_GetUsed(const Lib_RingBuf_t *rb);  // 获取已使用字节数
uint32_t Lib_RingBuf_GetFree(const Lib_RingBuf_t *rb);  // 获取剩余可用字节数

uint32_t Lib_RingBuf_Write(Lib_RingBuf_t *rb, const uint8_t *data, uint32_t len);   // 写入数据进 buf 并推进 head，返回实际写入字节数
uint32_t Lib_RingBuf_Read(Lib_RingBuf_t *rb, uint8_t *out, uint32_t len);           // 批量读出数据并推进 tail，返回实际读出字节数
bool     Lib_RingBuf_ReadByte(Lib_RingBuf_t *rb, uint8_t *out_byte);                // 读取单个字节并推进 tail

/* 零拷贝连续可读块查看与消费（供 UART TX DMA 直接取块发送） */
uint32_t Lib_RingBuf_PeekContiguous(const Lib_RingBuf_t *rb, const uint8_t **ptr);  // 查看连续可读块，返回长度，ptr 指向 buf 中连续块首地址
void     Lib_RingBuf_Consume(Lib_RingBuf_t *rb, uint32_t len);                      // 消费已发送数据，推进 tail，len 为实际消费字节数

#endif /* LIB_RINGBUF_H */
