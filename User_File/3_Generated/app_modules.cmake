# 自动生成。只筛选清单中已知的源文件，保留用户新增的任务与驱动。
set(APP_CATALOG_SOURCES
    "1_Middleware/Algorithm/PID/alg_pid.c"
    "1_Middleware/Driver/CAN/drv_can.c"
    "1_Middleware/Driver/Serial/drv_serial.c"
    "1_Middleware/System/Timestamp/sys_timestamp.c"
    "2_Device/BSP/BMI088/bsp_bmi088.c"
    "2_Device/BSP/Board/bsp_board.c"
    "2_Device/BSP/W25Q64JV/bsp_w25q64.c"
    "2_Device/Motor/Motor_DJI/dvc_motor_dji.c"
    "2_Device/Motor/Motor_DM/dvc_dm_group_control.c"
    "2_Device/Motor/Motor_DM/dvc_motor_dm.c"
    "2_Device/Motor/Motor_HT/dvc_motor_ht.c"
    "2_Device/Remote/dvc_remote.c"
    "2_Device/Sbus/dvc_sbus.c"
    "2_Device/WIT_IMU/dvc_hwt101ct.c"
    "3_Module/Chassis/chassis.c"
    "4_Task/tsk_chassis_action.c"
)
set(APP_ENABLED_SOURCES
    "1_Middleware/Algorithm/PID/alg_pid.c"
    "1_Middleware/Driver/CAN/drv_can.c"
    "1_Middleware/Driver/Serial/drv_serial.c"
    "1_Middleware/System/Timestamp/sys_timestamp.c"
    "2_Device/BSP/BMI088/bsp_bmi088.c"
    "2_Device/BSP/Board/bsp_board.c"
    "2_Device/BSP/W25Q64JV/bsp_w25q64.c"
    "2_Device/Motor/Motor_DJI/dvc_motor_dji.c"
    "2_Device/Motor/Motor_DM/dvc_dm_group_control.c"
    "2_Device/Motor/Motor_DM/dvc_motor_dm.c"
    "2_Device/Motor/Motor_HT/dvc_motor_ht.c"
    "2_Device/Sbus/dvc_sbus.c"
)
list(REMOVE_ITEM USER_SOURCES ${APP_CATALOG_SOURCES})
list(APPEND USER_SOURCES ${APP_ENABLED_SOURCES})
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DM02_GENERATED=1)
