/* 自动生成。此处只分配静态实例，不会在上电时解锁或发送控制指令。 */
#include "app_config.h"
#include "drv_serial.h"
#include "tsk_motor.h"

#if DM02_CONFIG_VERSION != APP_CONFIG_VERSION
#error "Use a matching firmware base for output-shaft rad/s"
#endif
#if DM02_PURE_BSP_VERSION != 1
#error "Export a full Pure C project before applying incremental updates"
#endif
