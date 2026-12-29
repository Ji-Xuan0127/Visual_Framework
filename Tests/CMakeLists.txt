cmake_minimum_required(VERSION 3.22)
# 单独配置本机工程，避免把 STM32 交叉编译器用于桌面测试。
project(FrameworkTests LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
enable_testing()
set(fw "${CMAKE_CURRENT_SOURCE_DIR}/../User_File")
set(motor "${fw}/2_Device/Motor")

function(add_unit name)
    add_executable(test_${name} test_${name}.c ${ARGN})
    target_include_directories(test_${name} PRIVATE
        ${fw}/1_Middleware/Driver/CAN ${fw}/1_Middleware/Algorithm/PID
        ${fw}/2_Device/Remote ${fw}/4_Task
        ${motor}/Motor_DJI ${motor}/Motor_DM ${motor}/Motor_HT)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_${name} PRIVATE -Wall -Wextra -Werror -Wpedantic -UNDEBUG)
        target_link_libraries(test_${name} PRIVATE m)
    endif()
    add_test(NAME ${name} COMMAND test_${name})
endfunction()

foreach(brand dji dm ht)
    string(TOUPPER "${brand}" upper)
    set(driver "${motor}/Motor_${upper}/dvc_motor_${brand}.c")
    add_unit(${brand} ${driver})
    list(APPEND drivers "${driver}")
endforeach()
add_unit(sbus ${fw}/2_Device/Remote/dvc_sbus.c)
add_unit(pid ${fw}/1_Middleware/Algorithm/PID/alg_pid.c)
add_unit(dm_control ${motor}/Motor_DM/dvc_dm_group_control.c
    ${motor}/Motor_DM/dvc_motor_dm.c ${fw}/1_Middleware/Algorithm/PID/alg_pid.c)
add_unit(can ${fw}/1_Middleware/Driver/CAN/drv_can.c)
target_include_directories(test_can PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/mock)
add_unit(task ${fw}/4_Task/tsk_motor.c ${drivers} ${fw}/1_Middleware/Algorithm/PID/alg_pid.c)
