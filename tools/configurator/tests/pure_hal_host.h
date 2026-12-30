/* 复用工程实际的 HAL 类型和声明。在主机上只替换 MMIO 地址、屏障和中断指令。 */
#ifndef TEST_DM02_HAL_HOST_H
#define TEST_DM02_HAL_HOST_H
#include "stm32h7xx_hal.h"

extern TIM_TypeDef test_tim[13];
extern uint32_t test_mask;
extern uint32_t test_usb_irq;
#undef TIM4
#undef TIM5
#undef TIM6
#undef TIM7
#undef TIM8
#define TIM4 (&test_tim[4])
#define TIM5 (&test_tim[5])
#define TIM6 (&test_tim[6])
#define TIM7 (&test_tim[7])
#define TIM8 (&test_tim[8])
#undef __DMB
#define __DMB() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#define __get_PRIMASK() (test_mask)
#define __disable_irq() ((void)(test_mask=1u))
#define __set_PRIMASK(v) ((void)(test_mask=(v)))
#undef NVIC_GetEnableIRQ
#undef NVIC_DisableIRQ
#undef NVIC_EnableIRQ
#define NVIC_GetEnableIRQ(irq) (test_usb_irq)
#define NVIC_DisableIRQ(irq) ((void)(test_usb_irq=0u))
#define NVIC_EnableIRQ(irq) ((void)(test_usb_irq=1u))
#undef __HAL_DMA_DISABLE_IT
#define __HAL_DMA_DISABLE_IT(h,flag) (((DMA_Stream_TypeDef *)(h)->Instance)->CR &= ~(flag))
#undef __HAL_DMA_GET_COUNTER
#define __HAL_DMA_GET_COUNTER(h) (((DMA_Stream_TypeDef *)(h)->Instance)->NDTR)
#undef __HAL_TIM_CLEAR_FLAG
#define __HAL_TIM_CLEAR_FLAG(h,flag) ((h)->Instance->SR &= ~(flag))
#endif
