# 自动收集自定义源码和头文件目录，生成器只负责清单内的模块。
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/*.c"
)
file(GLOB_RECURSE USER_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.h"
)

list(FILTER USER_SOURCES EXCLUDE REGEX "^3_Generated/")
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/3_Generated/app_modules.cmake" AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/3_Generated/app_config.h" AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/3_Generated/app_generated.c")
    include(3_Generated/app_modules.cmake)
    list(APPEND USER_SOURCES "3_Generated/app_generated.c")
else()
    message(STATUS "未生成完整模块清单，使用 Pure 空白入口")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ARM_MATH_CM7 ARM_MATH_MATRIX_CHECK ARM_MATH_ROUNDING)
    target_include_directories(${CMAKE_PROJECT_NAME} SYSTEM PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../Middlewares/ST/ARM/DSP/Inc")
    target_link_libraries(${CMAKE_PROJECT_NAME} "${CMAKE_CURRENT_SOURCE_DIR}/../Middlewares/ST/ARM/DSP/Lib/libarm_cortexM7lfsp_math.a")
endif()

set(USER_INCLUDE_DIRS "")
foreach(header IN LISTS USER_HEADERS)
    get_filename_component(header_dir "${header}" DIRECTORY)
    list(APPEND USER_INCLUDE_DIRS "${header_dir}")
endforeach()
list(REMOVE_DUPLICATES USER_INCLUDE_DIRS)
list(SORT USER_SOURCES)
list(SORT USER_INCLUDE_DIRS)

if(USER_SOURCES)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${USER_SOURCES})
endif()
if(USER_INCLUDE_DIRS)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${USER_INCLUDE_DIRS})
endif()
