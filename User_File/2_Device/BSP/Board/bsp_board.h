#ifndef DM02_BOARD_H
#define DM02_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_buzzer.h"
#include "bsp_key.h"
#include "bsp_power.h"
#include "bsp_ws2812.h"

/* 在所有 MX_*_Init() 完成后调用一次。IMU、外部 Flash 另行按需初始化。 */
void board_init(void);

/* 关闭三路电源、舵机脉冲、加热和蜂鸣器。外接独立供电的 CAN 电机需另行停机。 */
void board_outputs_off(void);

/* 舵机 0~3，周期 20 ms。脉宽 500~2500 μs，0 停止脉冲。先核对舵机机械限位。 */
bool board_servo_set(uint8_t index, uint16_t pulse_us);

#endif
