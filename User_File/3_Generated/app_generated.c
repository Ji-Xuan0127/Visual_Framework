/* 自动生成。此处只分配静态实例，不会在上电时解锁或发送控制指令。 */
#include "app_config.h"
#include "drv_serial.h"
#include "tsk_motor.h"

#if DM02_CONFIG_VERSION != APP_CONFIG_VERSION
#error "Use a matching firmware base for output-shaft rad/s"
#endif

static alg_pid_t app_pid_dji = { .kp = 183.3771338961485f, .ki = 0.0f, .kd = 0.0f,
        .integral_limit = 200.0f, .output_limit = 800.0f };

const motor_config_t motor_configs[AXIS_COUNT] = {
    [AXIS_DJI] = {
        .name = "dji", .bus = CAN_BUS_3, .kind = MOTOR_DJI,
        .period_ms = 1, .limit = 2.7266213042852097f,
        .tx_id = 0x200u, .rx_id = 0x201u,
        .dji = { .model = DJI_M3508, .id = 1, .gear_ratio = 19.203208556149733f },
        .speed_pid = &app_pid_dji,
    },
    [AXIS_DM] = {
        .name = "dm", .bus = CAN_BUS_2, .kind = MOTOR_DM,
        .period_ms = 1, .limit = 0.3f,
        .tx_id = 0x001u, .rx_id = 0x000u,
        .dm = { .motor_id = 1, .master_id = 0x000u, .mode = DM_MODE_MIT,
                .p_max = 12.5f, .v_max = 25.0f,
                .t_max = 10.0f, .i_max = 10.261194f },
    },
    [AXIS_HT] = {
        .name = "ht", .bus = CAN_BUS_1, .kind = MOTOR_HT,
        .period_ms = 10, .limit = 0.5f,
        .tx_id = 0x18001u, .rx_id = 0x10100u,
        .ht = { .model = HT_4530, .protocol = HT_S2, .id = 1 },
        .ht_mode = HT_VELOCITY,
    },
};

/* 同一控制帧只发一次，AXIS_COUNT 标记空槽。 */
const motor_group_t motor_groups[APP_GROUP_COUNT] = {
    { .bus = CAN_BUS_3, .kind = MOTOR_DJI, .number = 1,
      .axes = { AXIS_DJI, AXIS_COUNT, AXIS_COUNT, AXIS_COUNT } },
};
