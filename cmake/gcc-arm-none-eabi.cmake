# STM32H723VGT6，Cortex-M7，硬浮点 ABI。工具所在的 bin 目录需在 PATH 内。
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_SIZE arm-none-eabi-size)
set(CMAKE_EXECUTABLE_SUFFIX_C ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_ASM ".elf")

set(cpu_flags "-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard")
set(CMAKE_ASM_FLAGS_INIT "${cpu_flags} -x assembler-with-cpp")
set(CMAKE_C_FLAGS_INIT "${cpu_flags} -Wall -Wextra -ffunction-sections -fdata-sections -fstack-usage")
# 保留 NaN / Inf 检查。不要启用会破坏电机量程检查的 -ffast-math。
set(CMAKE_C_FLAGS_DEBUG "-Og -g3" CACHE STRING "调试优化")
set(CMAKE_C_FLAGS_RELEASE "-Os -DNDEBUG" CACHE STRING "发布优化")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${cpu_flags} --specs=nano.specs -Wl,--gc-sections -Wl,-z,noexecstack")
