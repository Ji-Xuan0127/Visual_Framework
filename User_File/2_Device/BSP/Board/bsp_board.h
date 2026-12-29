#ifndef DM02_BOARD_H
#define DM02_BOARD_H

#include <stdbool.h>
#include <stdint.h>

/* DM-MC02 的板载负载。默认不供电，接口名称与原理图的网标一致。 */
typedef enum {
    BOARD_24V_0,  /* PC14 */
    BOARD_24V_1,  /* PC13 */
    BOARD_5V      /* PC15 */
} board_rail_t;

/* 在所有 MX_*_Init() 完成后调用一次。IMU、外部 Flash 另行按需初始化。 */
void board_init(void);

/* 关闭三路电源、舵机脉冲、加热和蜂鸣器。外接独立供电的 CAN 电机需另行停机。 */
void board_outputs_off(void);
bool board_power_set(board_rail_t rail, bool on);

/* 建议在主循环每 1 ms 调用一次。按下和释放均须稳定至少 20 ms。 */
bool board_key_pressed(void);

/* 舵机 0~3，周期 20 ms。脉宽 500~2500 μs，0 停止脉冲。先核对舵机机械限位。 */
bool board_servo_set(uint8_t index, uint16_t pulse_us);

/* 频率 100~20000 Hz，响度 0~100%，任一参数为 0 时静音。 */
bool board_buzzer_set(uint16_t hz, uint8_t volume_pct);

/* 以下两项为阻塞操作，在主循环低频调用，失败返回 false。 */
bool board_battery_read(float *volts);  /* 16 位 ADC，按 3.3 V 参考电压与 11 倍分压还原 */
bool board_led_set(uint8_t red, uint8_t green, uint8_t blue);  /* 单颗 WS2812，分量 0~255 */

#endif
