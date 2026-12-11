#include "lib_ringbuf.h"

#include <stddef.h>
#include <string.h>

/* static函数，表示该函数只在本文件内使用，不对外部开放 */
static bool is_power_of_two(uint32_t x) // 利用 2 的幂在二进制中仅有 1 个比特为 1 的特性判断；需额外排除 x == 0
{
    return (x != 0U) && ((x & (x - 1U)) == 0U); // 0U 表示无符号整型（unsigned int）的常量 0
}

static uint32_t min_u32(uint32_t a, uint32_t b) // 返回两个无符号32位整数中的最小值
{
    return (a < b) ? a : b;
}

bool Lib_RingBuf_Init(Lib_RingBuf_t *rb, uint8_t *buf, uint32_t size)
{
    /* 强制 size 为 2 的幂：既能用 & mask 替代高耗时的 % 取模，也能保证 uint32_t 溢出回绕时下标连续 */
    if ((rb == NULL) || (buf == NULL) || !is_power_of_two(size)) {
        return false;
    }

    rb->buf  = buf;
    rb->size = size;
    rb->mask = size - 1U;
    rb->head = 0U;
    rb->tail = 0U;
    return true;
}

/* 仅在生产者与消费者均已停止时调用，否则会引发并发读写错乱 */
void Lib_RingBuf_Reset(Lib_RingBuf_t *rb)
{
    if (rb == NULL) {
        return;
    }

    rb->head = 0U;
    rb->tail = 0U;
}

uint32_t Lib_RingBuf_GetUsed(const Lib_RingBuf_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }

    /* head 与 tail 单调递增不清零；只要已用空间 <= size，无符号减法在溢出回绕后仍精确成立 */
    return (uint32_t)(rb->head - rb->tail);
}

uint32_t Lib_RingBuf_GetFree(const Lib_RingBuf_t *rb)
{
    if (rb == NULL) {
        return 0U;
    }

    return rb->size - (uint32_t)(rb->head - rb->tail);
}

uint32_t Lib_RingBuf_Write(Lib_RingBuf_t *rb, const uint8_t *data, uint32_t len)
{
    if ((rb == NULL) || (rb->buf == NULL) || (data == NULL) || (len == 0U)) {
        return 0U;
    }

    /* 先快照 head/tail，避免函数执行中途消费者更新 tail 导致剩余空间计算前后不一致 */
    uint32_t head = rb->head;
    uint32_t tail = rb->tail;
    uint32_t free_space = rb->size - (uint32_t)(head - tail);
    uint32_t to_write = min_u32(len, free_space);

    if (to_write == 0U) {
        return 0U;
    }

    /* 仅在访问物理数组前用 mask 映射下标；若跨越数组末尾，则拆成两段拷贝 */
    uint32_t offset = head & rb->mask;
    uint32_t first_chunk = min_u32(to_write, rb->size - offset);
    memcpy(&rb->buf[offset], data, first_chunk);

    uint32_t second_chunk = to_write - first_chunk;
    if (second_chunk > 0U) {
        memcpy(&rb->buf[0], data + first_chunk, second_chunk);
    }

    /* 编译器内存屏障：确保数据全部写入 buf 后再更新 head，防止消费者读到未拷贝完的脏数据 */
    __asm__ volatile("" ::: "memory");
    rb->head = head + to_write;

    return to_write;
}

uint32_t Lib_RingBuf_Read(Lib_RingBuf_t *rb, uint8_t *out, uint32_t len)
{
    if ((rb == NULL) || (rb->buf == NULL) || (out == NULL) || (len == 0U)) {
        return 0U;
    }

    /* 先读 head 并加屏障，确保后续读 buf 内容发生在拿到最新 head 之后 */
    uint32_t head = rb->head;
    __asm__ volatile("" ::: "memory");
    uint32_t tail = rb->tail;
    uint32_t used = (uint32_t)(head - tail);
    uint32_t to_read = min_u32(len, used);

    if (to_read == 0U) {
        return 0U;
    }

    /* 与写入对称：先读 tail 到数组末尾的连续段，若有剩余再从 buf[0] 续读 */
    uint32_t offset = tail & rb->mask;
    uint32_t first_chunk = min_u32(to_read, rb->size - offset);
    memcpy(out, &rb->buf[offset], first_chunk);

    uint32_t second_chunk = to_read - first_chunk;
    if (second_chunk > 0U) {
        memcpy(out + first_chunk, &rb->buf[0], second_chunk);
    }

    /* 编译器内存屏障：确保数据已完全拷出到 out，再推进 tail 释放缓冲空间 */
    __asm__ volatile("" ::: "memory");
    rb->tail = tail + to_read;

    return to_read;
}

bool Lib_RingBuf_ReadByte(Lib_RingBuf_t *rb, uint8_t *out_byte)
{
    if ((rb == NULL) || (rb->buf == NULL) || (out_byte == NULL)) {
        return false;
    }

    uint32_t head = rb->head;
    __asm__ volatile("" ::: "memory");
    uint32_t tail = rb->tail;
    if (head == tail) {
        return false;
    }

    *out_byte = rb->buf[tail & rb->mask];
    __asm__ volatile("" ::: "memory");
    rb->tail = tail + 1U;
    return true;
}

uint32_t Lib_RingBuf_PeekContiguous(const Lib_RingBuf_t *rb, const uint8_t **ptr)
{
    if ((rb == NULL) || (rb->buf == NULL) || (ptr == NULL)) {
        return 0U;
    }

    uint32_t head = rb->head;
    __asm__ volatile("" ::: "memory");
    uint32_t tail = rb->tail;
    uint32_t used = (uint32_t)(head - tail);

    if (used == 0U) {
        *ptr = NULL;
        return 0U;
    }

    /* 只返回到数组物理末尾为止的连续长度（不绕回），且不推进 tail；须在 DMA 完成后调用 Consume 释放 */
    uint32_t offset = tail & rb->mask;
    uint32_t contig = min_u32(used, rb->size - offset);
    *ptr = &rb->buf[offset];
    return contig;
}

void Lib_RingBuf_Consume(Lib_RingBuf_t *rb, uint32_t len)
{
    if ((rb == NULL) || (len == 0U)) {
        return;
    }

    uint32_t head = rb->head;
    uint32_t tail = rb->tail;
    uint32_t used = (uint32_t)(head - tail);
    uint32_t advance = min_u32(len, used);  // 钳位保护：防止外部传入过大的 len 导致 tail 反超 head

    /* 确保外设/消费者对数据的使用已完成，再更新 tail 交还空间 */
    __asm__ volatile("" ::: "memory");
    rb->tail = tail + advance;
}
