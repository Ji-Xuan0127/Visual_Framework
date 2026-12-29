#ifndef DM02_TSK_CONFIG_AND_CALLBACK_H
#define DM02_TSK_CONFIG_AND_CALLBACK_H

#include "tsk_background.h"

/* 沿用中科大框架的五档周期。暂时不用高速回调时可设为 0，减少空中断。 */
#define TASK_ENABLE_10US  1
#define TASK_ENABLE_125US 1

void Task_Init(void);
void Task_Loop(void);

/* 由定时器更新中断自动调用。可直接填写回调，或在业务文件中定义同名函数。 */
void Task10us_Callback(void);    /* TIM4 */
void Task125us_Callback(void);   /* TIM8 */
void Task1ms_Callback(void);     /* TIM7 */
void Task1s_Callback(void);      /* TIM6 */
void Task3600s_Callback(void);   /* TIM5 */

#endif
