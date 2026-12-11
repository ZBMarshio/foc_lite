#include "bsp_gpio.h"

#include <stddef.h>

#include "main.h"
#include "tim.h"

#define BSP_KEY_DEBOUNCE_MS 30U

/* static 修饰全局变量，表示为文件内部状态变量 */
/* volatile 修饰中断服务函数（ISR）与主循环共享的变量 */
static volatile bool s_drv_fault_latched = false;               // 锁存的硬件故障状态标志
static volatile BSP_GPIO_FaultCallback_t s_fault_cb = NULL;     // 硬件故障回调函数指针

static bool     s_key_initialized    = false;
static bool     s_key_raw_pressed    = false;
static bool     s_key_stable_pressed = false;
static bool     s_key_pressed_event  = false;
static uint32_t s_key_change_ms      = 0U;

void BSP_GPIO_Init(void)
{
    /* 上电默认强制关断功率驱动与 PWM 主输出 */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);  // 禁止 TIM1->BDTR.MOE 主输出

    BSP_LED_Set(false);

    /* 检测上电瞬间硬件故障脚状态 */
    s_drv_fault_latched = BSP_DRV_IsFaultPinActive();
    BSP_ERR_LED_Set(s_drv_fault_latched);

    /* 复位按键消抖状态机 */
    s_key_initialized    = false;
    s_key_raw_pressed    = false;
    s_key_stable_pressed = false;
    s_key_pressed_event  = false;
    s_key_change_ms      = 0U;
}

void BSP_LED_Set(bool on)
{
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void BSP_LED_Toggle(void)
{
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

void BSP_ERR_LED_Set(bool on)
{
    HAL_GPIO_WritePin(D_ERR_GPIO_Port, D_ERR_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void BSP_ERR_LED_Toggle(void)
{
    HAL_GPIO_TogglePin(D_ERR_GPIO_Port, D_ERR_Pin);
}

bool BSP_DRV_SetEnable(bool enable)
{
    /* 关断时直接拉低 DRV_EN，无需检查故障标志 */
    if (!enable) {
        HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
        return true;
    }

    /* 临界区防呆：避免检查故障标志与拉高 DRV_EN 之间被 EXTI0 抢占 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (s_drv_fault_latched || BSP_DRV_IsFaultPinActive()) {
        s_drv_fault_latched = true;
        HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
        BSP_ERR_LED_Set(true);
        __set_PRIMASK(primask);
        return false;
    }

    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
    __set_PRIMASK(primask);
    return true;
}

bool BSP_DRV_IsEnabled(void)
{
    return (HAL_GPIO_ReadPin(DRV_EN_GPIO_Port, DRV_EN_Pin) == GPIO_PIN_SET);
}

bool BSP_DRV_IsFaultPinActive(void) // 检查 DRV_FAULT 引脚是否处于低电平（故障有效态）
{
    return (HAL_GPIO_ReadPin(DRV_FAULT_GPIO_Port, DRV_FAULT_Pin) == GPIO_PIN_RESET);
}

bool BSP_DRV_IsFaultLatched(void)   // 检查是否已锁存硬件故障标志
{
    return s_drv_fault_latched;
}

bool BSP_DRV_ClearFault(void)
{
    /* 临界区防呆：避免检查故障脚电平与清除锁存之间被 EXTI0 抢占 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (BSP_DRV_IsFaultPinActive()) {
        __set_PRIMASK(primask);
        return false;
    }

    s_drv_fault_latched = false;
    BSP_ERR_LED_Set(false);
    __set_PRIMASK(primask);
    return true;
}

void BSP_DRV_RegisterFaultCallback(BSP_GPIO_FaultCallback_t cb)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_fault_cb = cb;
    __set_PRIMASK(primask);
}

void BSP_KEY_Poll(uint32_t now_ms)
{
    bool raw_pressed = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET);    // 按键按下为低电平

    if (!s_key_initialized) {
        s_key_initialized    = true;
        s_key_raw_pressed    = raw_pressed;
        s_key_stable_pressed = raw_pressed;
        s_key_change_ms      = now_ms;
        return;
    }

    if (raw_pressed != s_key_raw_pressed) {     // 按键状态发生变化，重置消抖计时器
        s_key_raw_pressed = raw_pressed;
        s_key_change_ms   = now_ms;
    } else if ((raw_pressed != s_key_stable_pressed) &&
               ((uint32_t)(now_ms - s_key_change_ms) >= BSP_KEY_DEBOUNCE_MS)) { // 按键状态稳定且超过消抖时间30ms
        s_key_stable_pressed = raw_pressed;
        if (s_key_stable_pressed) {
            s_key_pressed_event = true;
        }
    }
}

bool BSP_KEY_IsRawPressed(void)
{
    return (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET);
}

bool BSP_KEY_IsPressed(void)
{
    return s_key_stable_pressed;
}

bool BSP_KEY_ConsumePressedEvent(void)
{
    bool ev = s_key_pressed_event;
    s_key_pressed_event = false;
    return ev;
}

/* EXTI0 中断回调函数，处理 DRV_FAULT 引脚的硬件故障事件 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == DRV_FAULT_Pin) {
        /* 硬件级第一动作：立即拉低 PB11 并无条件关断 TIM1->BDTR.MOE */
        HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);

        BSP_ERR_LED_Set(true);
        s_drv_fault_latched = true;

        /* 确认上层真的留了地址（不是 NULL），防止跳转到 0 地址导致芯片 HardFault 死机 */
        BSP_GPIO_FaultCallback_t cb = s_fault_cb;
        if (cb != NULL) {
            cb();           // 调用上层注册的硬件故障回调函数
        }
    }
}
