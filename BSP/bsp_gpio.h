#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*BSP_GPIO_FaultCallback_t)(void); // 定义一个指针数据类型

void BSP_GPIO_Init(void);

/* 状态灯 PC13 与错误红灯 PB1（内部已处理低电平点亮） */
void BSP_LED_Set(bool on);      // 设置状态灯 PC13 的状态
void BSP_LED_Toggle(void);      // 翻转状态灯 PC13 的状态
void BSP_ERR_LED_Set(bool on);  // 设置错误红灯 PB1 的状态
void BSP_ERR_LED_Toggle(void);  // 翻转错误红灯 PB1 的状态

/* DRV8313 使能 PB11 与硬件故障 PB0 (EXTI0) */
bool BSP_DRV_SetEnable(bool enable);
bool BSP_DRV_IsEnabled(void);
bool BSP_DRV_IsFaultPinActive(void);
bool BSP_DRV_IsFaultLatched(void);
bool BSP_DRV_ClearFault(void);
void BSP_DRV_RegisterFaultCallback(BSP_GPIO_FaultCallback_t cb);

/* 按键 PB2 非阻塞 30 ms 消抖 */
void BSP_KEY_Poll(uint32_t now_ms);
bool BSP_KEY_IsRawPressed(void);
bool BSP_KEY_IsPressed(void);
bool BSP_KEY_ConsumePressedEvent(void);

#endif /* BSP_GPIO_H */
