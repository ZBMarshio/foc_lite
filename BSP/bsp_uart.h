#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

#ifndef BSP_LOG_ENABLE
#define BSP_LOG_ENABLE 1
#endif

bool     BSP_UART_Init(void);

/* 非阻塞异步发送（二进制安全，后续可直接发 VOFA+ JustFloat 帧） */
uint16_t BSP_UART_SendAsync(const uint8_t *data, uint16_t len);                         // 发原始字节，适合二进制协议或 VOFA+
uint16_t BSP_UART_SendString(const char *str);                                          // 发字符串
uint16_t BSP_UART_Printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));   // 发格式化字符串
bool     BSP_UART_IsTxBusy(void);                                                       // 查询是否正在发送中

/* 从 RX 环形缓冲非阻塞读取数据 */
uint16_t BSP_UART_GetRxAvailable(void);                     // 查询 RX 环形缓冲可读字节数
uint16_t BSP_UART_Read(uint8_t *out, uint16_t max_len);     // 从 RX 环形缓冲读取数据，返回实际读取字节数
bool     BSP_UART_ReadByte(uint8_t *out_byte);              // 从 RX 环形缓冲读取一个字节，返回是否成功

/* 诊断计数（便于排查缓冲溢出或串口帧错误） */
uint32_t BSP_UART_GetRxDropCount(void);     // RX 环形缓冲溢出丢包计数
uint32_t BSP_UART_GetTxDropCount(void);     // TX 环形缓冲溢出丢包计数
uint32_t BSP_UART_GetErrorCount(void);      // 错误计数

/* 轻量分级日志宏（可一键关闭） */
#if BSP_LOG_ENABLE
#define LOG_I(fmt, ...) ((void)BSP_UART_Printf("[I] " fmt "\r\n", ##__VA_ARGS__))
#define LOG_W(fmt, ...) ((void)BSP_UART_Printf("[W] " fmt "\r\n", ##__VA_ARGS__))
#define LOG_E(fmt, ...) ((void)BSP_UART_Printf("[E] " fmt "\r\n", ##__VA_ARGS__))
#else
#define LOG_I(fmt, ...) ((void)0)
#define LOG_W(fmt, ...) ((void)0)
#define LOG_E(fmt, ...) ((void)0)
#endif

#endif /* BSP_UART_H */
