cmake_minimum_required(VERSION 3.22)

# 命令行直接 cmake -S . -B build/Debug -G Ninja 也使用 ARM 工具链。
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake")
endif()
project(Visual_Framework LANGUAGES C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "固件构建类型" FORCE)
endif()

# CubeMX 生成的目标负责 HAL、USB、启动汇编及 Core。业务代码独立列出，便于审查。
add_executable(${PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(User_File)
target_link_libraries(${PROJECT_NAME} stm32cubemx m)

set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723xG_flash.ld")
set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${linker_script}")
target_link_options(${PROJECT_NAME} PRIVATE
    "-T${linker_script}" -Wl,-Map=${PROJECT_NAME}.map -Wl,--print-memory-usage)
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>
    BYPRODUCTS ${PROJECT_NAME}.hex ${PROJECT_NAME}.bin
    VERBATIM
)
