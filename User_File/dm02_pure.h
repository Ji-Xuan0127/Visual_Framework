/* dm02_test_pure 的 C11 入口。按模块裁剪的工程也可直接包含需要的单个头文件。 */
#ifndef DM02_PURE_H
#define DM02_PURE_H

#include "app_options.h"
#if !APP_USE_PURE
#error "Enable the Pure library or include individual module headers"
#endif

#include "tsk_config_and_callback.h"
#include "sys_timestamp.h"
#include "drv_adc.h"
#include "drv_can.h"
#include "drv_ospi.h"
#include "drv_spi.h"
#include "drv_uart.h"
#include "drv_usb.h"
#include "drv_wdg.h"

#include "alg_basic.h"
#include "alg_complex.h"
#include "alg_filter_ekf.h"
#include "alg_filter_frequency.h"
#include "alg_filter_kalman.h"
#include "alg_fsm.h"
#include "alg_matrix.h"
#include "alg_pid.h"
#include "alg_quaternion.h"
#include "alg_queue.h"
#include "alg_slope.h"

#include "bsp_board.h"
#include "bsp_bmi088_accel.h"
#include "bsp_bmi088_gyro.h"
#include "bsp_bmi088_fusion.h"
#include "bsp_bmi088_heater.h"
#include "bsp_w25q64jv.h"
#include "dvc_dji_control.h"
#include "dvc_dm_group_control.h"
#include "dvc_powermeter.h"
#include "dvc_serialplot.h"
#include "dvc_vofa.h"

#endif
