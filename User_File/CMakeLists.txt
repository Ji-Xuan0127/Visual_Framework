# 与中科大框架的目录层次对应。新增驱动时在所属层加入源文件和头文件目录。
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    1_Middleware/Driver/CAN/drv_can.c
    1_Middleware/Driver/Serial/drv_serial.c
    1_Middleware/Algorithm/PID/alg_pid.c

    2_Device/BSP/Board/bsp_board.c
    2_Device/BSP/BMI088/bsp_bmi088.c
    2_Device/BSP/W25Q64JV/bsp_w25q64.c
    2_Device/Remote/dvc_sbus.c
    2_Device/Motor/Motor_DJI/dvc_motor_dji.c
    2_Device/Motor/Motor_DM/dvc_motor_dm.c
    2_Device/Motor/Motor_DM/dvc_dm_group_control.c
    2_Device/Motor/Motor_HT/dvc_motor_ht.c

    4_Task/tsk_motor.c
    4_Task/tsk_config_and_callback.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    1_Middleware/Driver/CAN
    1_Middleware/Driver/Serial
    1_Middleware/Algorithm/PID
    2_Device/BSP/Board
    2_Device/BSP/BMI088
    2_Device/BSP/W25Q64JV
    2_Device/Remote
    2_Device/Motor/Motor_DJI
    2_Device/Motor/Motor_DM
    2_Device/Motor/Motor_HT
    4_Task
)
