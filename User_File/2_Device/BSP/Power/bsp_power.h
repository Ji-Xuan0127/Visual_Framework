#ifndef DM02_BSP_POWER_H
#define DM02_BSP_POWER_H
#include <stdbool.h>

/* DM-MC02 的板载负载。默认不供电，接口名称与原理图的网标一致。 */
typedef enum {
    BOARD_24V_0,  /* PC14 */
    BOARD_24V_1,  /* PC13 */
    BOARD_5V      /* PC15 */
} board_rail_t;

void bsp_power_init(bool dc24_0, bool dc24_1, bool dc5);
bool board_power_set(board_rail_t rail, bool on);
/* 先启动 ADC_Init(&hadc1, ADC_BUFFER_SIZE)，按 3.3 V 参考电压、11 倍分压还原。 */
bool board_battery_read(float *volts);
#endif
