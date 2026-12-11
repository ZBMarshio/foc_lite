#include "bsp_uart.h"

#include <stdarg.h>     // for va_list, va_start, va_end
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "lib_ringbuf.h"
#include "usart.h"

#define BSP_UART_RX_DMA_SIZE     128U
#define BSP_UART_RX_RB_SIZE      512U
#define BSP_UART_TX_RB_SIZE      1024U
#define BSP_UART_PRINTF_BUF_SIZE 192U

static uint8_t s_rx_dma_buf[BSP_UART_RX_DMA_SIZE];  // RX 卸货区：DMA 硬件收到数据后先临时落在这里
static uint8_t s_rx_rb_mem[BSP_UART_RX_RB_SIZE];    // RX 环形缓冲区：DMA 回调卸货后再搬运到这里，供主循环读取
static uint8_t s_tx_rb_mem[BSP_UART_TX_RB_SIZE];    // TX 环形缓冲区：上层写入后由 DMA 零拷贝直接读取发送

static Lib_RingBuf_t s_rx_rb;       // RX 环形缓冲区对象，接收仓库
static Lib_RingBuf_t s_tx_rb;       // TX 环形缓冲区对象，发送仓库

/* TX 状态机：标记 DMA 正在忙，以及这一趟正在发多少字节 */
static volatile bool     s_tx_busy        = false;
static volatile uint16_t s_tx_dma_len     = 0U;
/* 诊断计数：RX/TX 环形缓冲溢出丢包计数，以及串口错误计数 */
static volatile uint32_t s_rx_drop_count  = 0U;
static volatile uint32_t s_tx_drop_count  = 0U;
static volatile uint32_t s_uart_err_count = 0U;

/**
 * @brief 启动 USART2 DMA+Idle 接收并关闭半传输中断（DMA_IT_HT）
 * @note  由 BSP_UART_Init() 与 UART RX/Error 回调调用
 */
static bool start_rx_dma(void)
{
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_rx_dma_buf, BSP_UART_RX_DMA_SIZE);
    if (status != HAL_OK) {
        return false;
    }

    /* 启动后务必关闭半传输中断，防止接收过半误触发帧完成回调 */
    if (huart2.hdmarx != NULL) {
        __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    }

    return true;
}

/**
 * @brief 尝试启动下一段 TX DMA 发送（零拷贝取连续块）
 * @note  _locked 后缀表示调用方已关中断进入临界区，防止主循环与 TxCplt 回调竞争 s_tx_busy
 */
static void kick_tx_dma_locked(void)
{
    if (s_tx_busy) {
        return;
    }

    const uint8_t *chunk_ptr = NULL;
    uint32_t chunk_len = Lib_RingBuf_PeekContiguous(&s_tx_rb, &chunk_ptr);
    if ((chunk_len == 0U) || (chunk_ptr == NULL)) {
        return;
    }

    if (chunk_len > 0xFFFFU) {
        chunk_len = 0xFFFFU;
    }

    /* 先置忙并记录本趟长度；等 TxCplt 回调完成时再调用 Consume 真正释放空间 */
    s_tx_busy    = true;
    s_tx_dma_len = (uint16_t)chunk_len;

    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)chunk_ptr, s_tx_dma_len) != HAL_OK) {
        s_tx_busy    = false;
        s_tx_dma_len = 0U;
        s_uart_err_count++;
    }
}

/**
 * @brief  初始化 UART 驱动并启动 DMA+Idle 接收
 * @retval true 初始化成功，false 初始化失败
 */
bool BSP_UART_Init(void)
{
    if (!Lib_RingBuf_Init(&s_rx_rb, s_rx_rb_mem, BSP_UART_RX_RB_SIZE)) {
        return false;
    }
    if (!Lib_RingBuf_Init(&s_tx_rb, s_tx_rb_mem, BSP_UART_TX_RB_SIZE)) {
        return false;
    }

    s_tx_busy        = false;
    s_tx_dma_len     = 0U;
    s_rx_drop_count  = 0U;
    s_tx_drop_count  = 0U;
    s_uart_err_count = 0U;

    return start_rx_dma();
}

/**
 * @brief  非阻塞异步发送数据
 * @param  data 待发送数据指针
 * @param  len  待发送字节数
 * @retval 实际写入 TX 环形缓冲区的字节数（缓冲满时会丢弃剩余数据并累加 tx_drop）
 */
uint16_t BSP_UART_SendAsync(const uint8_t *data, uint16_t len)
{
    if ((data == NULL) || (len == 0U)) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t written = Lib_RingBuf_Write(&s_tx_rb, data, len);
    if (written < len) {
        s_tx_drop_count += (uint32_t)(len - written);
    }
    kick_tx_dma_locked();

    __set_PRIMASK(primask);
    return (uint16_t)written;
}

/**
 * @brief  发送以 '\0' 结尾的字符串
 * @param  str 待发送字符串指针
 * @retval 实际写入 TX 环形缓冲区的字节数
 */
uint16_t BSP_UART_SendString(const char *str)
{
    if (str == NULL) {
        return 0U;
    }

    size_t len = strlen(str);
    if (len == 0U) {
        return 0U;
    }
    if (len > 0xFFFFU) {
        len = 0xFFFFU;
    }

    return BSP_UART_SendAsync((const uint8_t *)str, (uint16_t)len);
}

/**
 * @brief  格式化并异步发送字符串
 * @param  fmt printf 风格格式串
 * @retval 实际写入 TX 环形缓冲区的字节数
 */
uint16_t BSP_UART_Printf(const char *fmt, ...)
{
    if (fmt == NULL) {
        return 0U;
    }

    /* C 语言无法直接转发可变参数 ...，需用 <stdarg.h> 打包后交给 vsnprintf */
    char buf[BSP_UART_PRINTF_BUF_SIZE];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (n <= 0) {
        return 0U;
    }

    /* vsnprintf 截断时返回理论所需长度（不含 '\0'），必须限幅到实际写入的 sizeof(buf) - 1 */
    uint16_t send_len = ((size_t)n >= sizeof(buf)) ? (uint16_t)(sizeof(buf) - 1U) : (uint16_t)n;
    return BSP_UART_SendAsync((const uint8_t *)buf, send_len);
}

bool BSP_UART_IsTxBusy(void)
{
    return s_tx_busy;
}

uint16_t BSP_UART_GetRxAvailable(void)
{
    uint32_t used = Lib_RingBuf_GetUsed(&s_rx_rb);
    return (used > 0xFFFFU) ? 0xFFFFU : (uint16_t)used;
}

uint16_t BSP_UART_Read(uint8_t *out, uint16_t max_len)
{
    if ((out == NULL) || (max_len == 0U)) {
        return 0U;
    }

    return (uint16_t)Lib_RingBuf_Read(&s_rx_rb, out, max_len);
}

bool BSP_UART_ReadByte(uint8_t *out_byte)
{
    return Lib_RingBuf_ReadByte(&s_rx_rb, out_byte);
}

uint32_t BSP_UART_GetRxDropCount(void)
{
    return s_rx_drop_count;
}

uint32_t BSP_UART_GetTxDropCount(void)
{
    return s_tx_drop_count;
}

uint32_t BSP_UART_GetErrorCount(void)
{
    return s_uart_err_count;
}

/**
 * @brief UART 接收空闲/满帧事件回调（中断上下文）
 * @param huart UART 句柄
 * @param Size  本次 DMA 实际接收字节数
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != USART2) {
        return;
    }

    /* 先将 DMA 卸货区数据搬运进 RX 环形仓库，再重启下一次 DMA 接收 */
    uint16_t copy_len = (Size > BSP_UART_RX_DMA_SIZE) ? (uint16_t)BSP_UART_RX_DMA_SIZE : Size;
    if (copy_len > 0U) {
        uint32_t written = Lib_RingBuf_Write(&s_rx_rb, s_rx_dma_buf, copy_len);
        if (written < copy_len) {
            s_rx_drop_count += (uint32_t)(copy_len - written);
        }
    }

    if (!start_rx_dma()) {
        s_uart_err_count++;
    }
}

/**
 * @brief UART DMA 发送完成回调（中断上下文）
 * @param huart UART 句柄
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2) {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint16_t done_len = s_tx_dma_len;
    s_tx_dma_len = 0U;
    s_tx_busy    = false;

    /* 释放已发完的字节，再看仓库里还有没有剩货，有则续发下一段 */
    if (done_len > 0U) {
        Lib_RingBuf_Consume(&s_tx_rb, done_len);
    }
    kick_tx_dma_locked();

    __set_PRIMASK(primask);
}

/**
 * @brief UART 错误回调与自恢复（中断上下文）
 * @param huart UART 句柄
 * @note  HAL 在进入此回调前已中止出错的传输；此处负责重新拉起 RX DMA 并在必要时恢复 TX 续发
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2) {
        return;
    }

    s_uart_err_count++;

    /* RX 若已被 HAL 停止，重新拉起 DMA 接收防止串口假死 */
    if (huart->RxState == HAL_UART_STATE_READY) {
        (void)start_rx_dma();
    }

    /* 若 HAL TX 已回到 READY 但软件 s_tx_busy 仍卡在忙态，释放标记并尝试续发剩余数据 */
    if ((huart->gState == HAL_UART_STATE_READY) && s_tx_busy) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        s_tx_busy    = false;
        s_tx_dma_len = 0U;
        kick_tx_dma_locked();
        __set_PRIMASK(primask);
    }
}
