# 自动收集 User_File 下所有 .c 源文件与含 .h 的目录，新增/删除文件时无需手动改此文件。
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.c"
)
file(GLOB_RECURSE USER_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/*.h"
)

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
