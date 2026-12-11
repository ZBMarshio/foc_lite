#include "app_main.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bsp_gpio.h"
#include "bsp_uart.h"
#include "stm32g4xx_hal.h"

#define APP_KEY_POLL_PERIOD_MS  10U             // 按键轮询周期（ms）
#define APP_HEARTBEAT_PERIOD_MS 500U            // 状态灯翻转间隔（半周期 500 ms，对应 1 Hz 心跳闪烁）
#define APP_CMD_BUF_SIZE        64U             // 串口行命令缓冲大小（字节，须 >= 2，末位预留给 '\0'）

static uint32_t s_last_key_ms       = 0U;       // 上次按键轮询的时间戳（毫秒）
static uint32_t s_last_heartbeat_ms = 0U;       // 上次心跳闪烁的时间戳（毫秒）
static uint32_t s_key_press_count   = 0U;       // 按键按下事件计数
static bool     s_prev_fault_latch  = false;    // 上次循环中 DRV 锁存故障状态，用于检测上升沿

/* 串口接收相关变量 */
static char     s_cmd_buf[APP_CMD_BUF_SIZE];    // 串口接收命令缓冲区
static uint16_t s_cmd_len      = 0U;            // 串口接收命令长度
static bool     s_cmd_overflow = false;         // 串口接收命令缓冲区溢出标志

/**
 * @brief 打印系统运行状态与串口诊断计数
 */
static void app_print_status(void)
{
    LOG_I("uptime=%lu ms, key_cnt=%lu, key_raw=%u, key_stable=%u",
          (unsigned long)HAL_GetTick(),
          (unsigned long)s_key_press_count,
          BSP_KEY_IsRawPressed() ? 1U : 0U,
          BSP_KEY_IsPressed() ? 1U : 0U);
    LOG_I("drv_en=%u, nfault_pin=%u, fault_latch=%u, uart rx_drop=%lu, tx_drop=%lu, err=%lu",
          BSP_DRV_IsEnabled() ? 1U : 0U,
          BSP_DRV_IsFaultPinActive() ? 1U : 0U,
          BSP_DRV_IsFaultLatched() ? 1U : 0U,
          (unsigned long)BSP_UART_GetRxDropCount(),
          (unsigned long)BSP_UART_GetTxDropCount(),
          (unsigned long)BSP_UART_GetErrorCount());
}

/**
 * @brief 处理单行串口命令
 * @param cmd 以 '\0' 结尾的命令字符串
 */
static void app_handle_command(const char *cmd)
{
    LOG_I("RX: %s", cmd);

    if (strcmp(cmd, "help") == 0) {
        LOG_I("Commands: help | stat | err | clear");
    } else if (strcmp(cmd, "stat") == 0) {
        app_print_status();
    } else if (strcmp(cmd, "err") == 0) {
        BSP_ERR_LED_Toggle();
        LOG_I("D_ERR toggled");
    } else if (strcmp(cmd, "clear") == 0) {
        if (BSP_DRV_ClearFault()) {
            LOG_I("DRV fault cleared");
        } else {
            LOG_W("DRV fault clear rejected (nFAULT pin still active)");
        }
    }
}

/**
 * @brief 轮询 UART RX 环形缓冲区，按行拼装并分发命令（非阻塞）
 */
static void app_poll_uart_rx(void)
{
    uint8_t ch = 0U;

    while (BSP_UART_ReadByte(&ch)) {
        if ((ch == '\r') || (ch == '\n')) {
            if (s_cmd_overflow) {
                LOG_W("RX line overflow (>= %u bytes), dropped", (unsigned)(APP_CMD_BUF_SIZE - 1U));
                s_cmd_len      = 0U;
                s_cmd_overflow = false;
            } else if (s_cmd_len > 0U) {
                s_cmd_buf[s_cmd_len] = '\0';
                app_handle_command(s_cmd_buf);
                s_cmd_len = 0U;
            }
            continue;
        }

        if (s_cmd_overflow) {
            continue;
        }

        if (s_cmd_len < (APP_CMD_BUF_SIZE - 1U)) {
            s_cmd_buf[s_cmd_len++] = (char)ch;
        } else {
            s_cmd_overflow = true;
        }
    }
}

void App_Init(void)
{
    BSP_GPIO_Init();

    if (!BSP_UART_Init()) {
        BSP_ERR_LED_Set(true);
    }

    uint32_t now_ms     = HAL_GetTick();
    s_last_key_ms       = now_ms;
    s_last_heartbeat_ms = now_ms;
    s_key_press_count   = 0U;
    s_prev_fault_latch  = BSP_DRV_IsFaultLatched();
    s_cmd_len           = 0U;
    s_cmd_overflow      = false;

    float sysclk_mhz = (float)HAL_RCC_GetSysClockFreq() / 1000000.0f;
    LOG_I("=== foc_lite Phase 2 Boot ===");
    LOG_I("SYSCLK: %.1f MHz | DRV_EN: OFF | Type 'help' + Enter", (double)sysclk_mhz);

    if (s_prev_fault_latch) {
        LOG_W("DRV nFAULT active at boot");
    }
}

void App_Loop(void)
{
    uint32_t now_ms = HAL_GetTick();

    /* 1. 串口接收行解析（非阻塞，每轮及时消费 RingBuffer） */
    app_poll_uart_rx();

    /* 2. 10 ms 时间片：按键状态机消抖与事件上报 */
    if ((uint32_t)(now_ms - s_last_key_ms) >= APP_KEY_POLL_PERIOD_MS) {
        s_last_key_ms = now_ms;
        BSP_KEY_Poll(now_ms);

        if (BSP_KEY_ConsumePressedEvent()) {
            s_key_press_count++;
            LOG_I("KEY pressed (#%lu) at %lu ms",
                  (unsigned long)s_key_press_count,
                  (unsigned long)now_ms);
        }
    }

    /* 3. 500 ms 时间片：状态灯 1 Hz 心跳闪烁 */
    if ((uint32_t)(now_ms - s_last_heartbeat_ms) >= APP_HEARTBEAT_PERIOD_MS) {
        s_last_heartbeat_ms = now_ms;
        BSP_LED_Toggle();
    }

    /* 4. 硬件故障锁存边沿告警（仅主循环打印，不在 EXTI0 中断打日志） */
    bool fault_latch = BSP_DRV_IsFaultLatched();
    if (fault_latch && !s_prev_fault_latch) {
        LOG_E("DRV_FAULT latched! Power stage disabled.");
    }
    s_prev_fault_latch = fault_latch;
}
