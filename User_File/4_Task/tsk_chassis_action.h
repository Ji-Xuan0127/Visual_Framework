#ifndef DM02_TSK_CHASSIS_ACTION_H
#define DM02_TSK_CHASSIS_ACTION_H

#include "chassis.h"

#if APP_USE_CHASSIS
typedef struct {
    bool ready, armed, running;
    chassis_speed_t command;
    chassis_heading_t heading;
    float wheel_rad_s[CHASSIS_WHEELS]; /* 配置轮序，已乘安装方向 */
} chassis_status_t;

const chassis_status_t *chassis_status(void);
void chassis_stop(void); /* 撤销整车授权，重新解锁需先切回关闭档 */
void chassis_tick(uint32_t now_ms); /* 主循环 motor_tick 之前 */
void chassis_check_motors(void);   /* motor_tick 后检查发送、PID 失败 */
#endif

#endif
