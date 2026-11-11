#ifndef __BOARD_CONFIG_H__
#define __BOARD_CONFIG_H__

#include "board_config_product.h"

/*  由于代码中使用的是#ifdef来判断宏有没有被打开,关闭宏的方法不能将宏定义改为0，应使用注释附号关闭宏控 */
/* accel sensor */
#ifdef CONFIG_ACC

#ifdef CONFIG_QMA6100P
#define USE_GSENSOR_QMAX981
#endif

#ifdef CONFIG_DA215S
#define USE_GSENSOR_DA217
#endif

#ifdef CONFIG_STK8321
#define USE_GSENSOR_STK8321
#endif

#ifdef CONFIG_ICM42670
#define USE_GSENSOR_ICM42670
#endif

#ifdef CONFIG_LSM6DSO
#define USE_GSENSOR_LSM6DSO
#endif

#ifdef CONFIG_LSM6DSO_ORIENTATION
#define USE_LSM6DSO_ORIENTATION
#endif

#ifdef CONFIG_LSM6DSO_ORIENTATION_USE_INT1
#define LSM6DSO_ORIENTATION_EVENT_MAP_INT1
#endif

#ifdef CONFIG_LSM6DSO_ORIENTATION_USE_INT2
#define LSM6DSO_ORIENTATION_EVENT_MAP_INT2
#endif

#ifdef CONFIG_LSM6DSO_WAKEUP
#define USE_LSM6DSO_WAKEUP
#endif

#ifdef CONFIG_QMI8658
#define USE_GSENSOR_QMI8658
#endif

#ifdef CONFIG_LSM6DSV
#define USE_GSENSOR_LSM6DSV
#endif

#endif
/* accel sensor */

/* hr sensor */
#ifdef CONFIG_HR
#ifdef CONFIG_BD1688
#define USE_HR_SENSOR_BD1688
#endif

#ifdef CONFIG_PAH8112ES
#define USE_HR_SENSOR_PAH8112
#endif

#ifdef CONFIG_PAH8151HU
#define USE_HR_SENSOR_PAH8151HU
#endif

#ifdef CONFIG_VC9213
#define USE_HR_SENSOR_VC9213
#endif

#ifdef CONFIG_HRS3300
#define USE_HR_SENSOR_HRS3300
#endif

#ifdef CONFIG_VC9202
#define USE_HR_SENSOR_VC9202
#endif

#ifdef CONFIG_HX3918
#define USE_HR_SENSOR_HX3918
#endif

#ifdef CONFIG_MAX86174
#define USE_HR_SENSOR_MAX86174
#endif

#ifdef CONFIG_HR_ALGO
#define USE_HR_ALGO
#endif

#ifdef CONFIG_SPO2_ALGO
#define USE_SPO2_ALGO
#endif

/* 血压算法 */
#ifdef CONFIG_VP_ALGO
#define USE_VP_ALGO
#endif

#ifdef CONFIG_SDNN_ALGO
#define USE_SDNN_ALGO
#endif

#ifdef CONFIG_RRI_ALGO
#define USE_RRI_ALGO
#endif

#ifdef CONFIG_RR_ALGO
#define USE_RR_ALGO
#endif

#ifdef CONFIG_HRV_ALGO
#define USE_HRV_ALGO
#endif

/*
 * HRV 变异性和stress心情， 后台service监测
 * 3607 CR5 run, code in libwatch
 * 3660 move from mcu to sensorhub.
 */
#ifdef CONFIG_HRV_SERVICE_ALGO
#define USE_HRV_SERVICE_ALGO
#endif

/*
 * 心率的后台监测
 * 3607 CR5 run, code in libwatch
 * 3660 move from mcu to sensorhub.
 * sensorhub.c, sensor_item_exec_callback
 * USE_CONFIG_24H_MONITOR, 是把mcu侧的心率24小时监控的逻辑代码从mcu搬移到sensorhub内
 * 原来的mcu订阅心率。都是有mcu的callback函数，现在mcu的订阅心率和mcu的心率数据从callback都改成了sensorhub本地实现。所以不需要发rpc给mcu了
 * 所以这里变成sensorhub，直接调用node->callback(sensorhub的函数), 不使用sensorhub_rpc_send_data
 */
#ifdef CONFIG_24H_MONITOR
#define USE_CONFIG_24H_MONITOR
#endif

#ifdef CONFIG_PPG_ACCEL
#define USE_PPG_ACCEL
#endif

#ifdef CONFIG_PPG_ACCEL_KX122
#define USE_PPG_ACCEL_KX122
#endif

#endif
/* hr sensor */

/* als sensor */
#ifdef CONFIG_ALS
#ifdef CONFIG_STK31860
#define USE_ALS_SENSOR_STK31860
#endif

#ifdef CONFIG_STK3AEX
#define USE_ALS_SENSOR_STK3AEX
#endif

#ifdef CONFIG_OPT3001
#define USE_ALS_SENSOR_OPT3001
#endif

#ifdef CONFIG_W1160
#define USE_ALS_SENSOR_W1160
#endif

#endif
/* als sensor */

/* barometric sensor */
#ifdef CONFIG_BARO
#ifdef CONFIG_LPS22HHTR
#define USE_BARO_SENSOR_LPS22HHTR
#endif

#ifdef CONFIG_MSPC110
#define USE_BARO_SENSOR_MSPC110
#endif

#ifdef CONFIG_MSPC870W
#define USE_BARO_SENSOR_MSPC870W
#endif

#ifdef CONFIG_STK71263
#define USE_BARO_SENSOR_STK71263
#endif

#endif
/* barometric sensor */

/* mag sensor */
#ifdef CONFIG_MSENSOR
#ifdef CONFIG_QMC6308
#define USE_MSENSOR_QMC6308
#endif
#endif
/* mag sensor */

/* pistance sensor */
#ifdef CONFIG_PSENSOR
#ifdef CONFIG_W2101
#define USE_PS_SENSOR_W2101
#endif
#endif
/* pistance sensor */

/* temperature sensor */
#ifdef CONFIG_TEMP
#ifdef CONFIG_CT7117
#define USE_TPS_SENSOR_CT7117
#endif

#ifdef CONFIG_NST112
#define USE_TPS_SENSOR_NST112
#endif

#ifdef CONFIG_NST117
#define USE_TPS_SENSOR_NST117
#endif
#endif
/* temperature sensor */

/* uv sensor */
#ifdef CONFIG_UV

#ifdef CONFIG_STK38860
#define USE_UV_SENSOR_STK38860
#endif

#ifdef CONFIG_STK68960_UV
#define USE_UV_SENSOR_STK68960_UV
#endif

#endif
/* uv sensor */

/* 3in1 sensor */
#ifdef CONFIG_3IN1
#ifdef CONFIG_STK33562
#define USE_3IN1_SENSOR_STK33562
#endif
#endif
/* 3in1 sensor */

/* vad sensor */
#ifdef CONFIG_VAD_SENSOR
#define USE_VAD_SENSOR
#endif
/* vad sensor */

/* algo function config */
#ifdef CONFIG_ALG_ACCEL
#define ALGO_SUPPORT_ACCEL_FUNC
#endif

#ifdef CONFIG_ALG_GYRO
#define ALGO_SUPPORT_GYRO_FUNC
#endif

#ifdef CONFIG_ALG_ACCEL_RAW_DATA
#define ALGO_SUPPORT_ACCEL_RAW_DATA_FUNC
#endif

#ifdef CONFIG_ALG_GYRO_RAW_DATA
#define ALGO_SUPPORT_GYRO_RAW_DATA_FUNC
#endif

#ifdef CONFIG_ALG_MAG
#define ALGO_SUPPORT_MAG_FUNC
#endif

#ifdef CONFIG_ALG_3IN1
#define ALGO_SUPPORT_3IN1_FUNC
#endif

#if defined(CONFIG_ALG_ACTIVITY_RECOGNIZER) || defined(CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO)
#define ALGO_SUPPORT_ACTIVITY_RECOGNIZER_FUNC
#endif

/* 跌倒检测：debug需要采集跌倒前6s的ACC(m/s2)， gyro和气压计数据；跌倒后还需要持续采集30s数据 */
#if defined(CONFIG_ALG_FALL_DETECTION) || defined(CONFIG_ALG_FALL_DETECTION_EPICAIGO)
#define ALGO_SUPPORT_FALL_DETECTION_FUNC
#endif

/* 6轴跌倒检测算法和泳姿识别算法需要acc和gyro依次按序输入*/
#if defined(CONFIG_ALG_FALL_DETECTION) || defined(CONFIG_ALG_FALL_DETECTION_EPICAIGO) || defined(CONFIG_ALG_SWIMMING_ANALYSIS) || defined(CONFIG_A_G_DATA_ALTERNATING_INPUT)
#define A_G_DATA_ALTERNATING_INPUT
#endif

#ifdef CONFIG_ALG_STEP
#define ALGO_SUPPORT_STEP_FUNC
#endif

#ifdef CONFIG_ALG_TILT
#define ALGO_SUPPORT_TILT_FUNC
#endif

/* 捏指： 秒表APP可以控制开和关，来电app时，可以接听电话。ui开app时候订阅，退出app时候取消订阅 */
#if defined(CONFIG_ALG_TWOTAP_DETECTION) || defined(CONFIG_ALG_TWOTAP_DETECTION_EPICAIGO)
#define ALGO_SUPPORT_TWOTAP_DETECTION_FUNC
#endif

/* 甩手腕： 来电app时候才订阅，往外甩一次静音， 第二次是关闭来电。ui开app时候订阅，退出app时候取消订阅 */
#ifdef CONFIG_ALG_GESTURE_RECONGIZER
#define ALGO_SUPPORT_GESTURE_RECOGNIZER_FUNC
#endif

/* 声音检测鼾声或者洗手声 */
#ifdef CONFIG_ALG_SOUND_RECOGNITION
#define ALGO_SUPPORT_SOUND_RECOGNITION_FUNC
#endif

#ifdef CONFIG_ALG_SNORE_DETECTION
/* 鼾声检测 */
#define ALGO_SUPPORT_SNORE_DETECTION_FUNC
#endif

/* 洗手检测 */
#ifdef CONFIG_ALG_HANDWASHING_DETECTION
#define ALGO_SUPPORT_HANDWASHING_DETECTION_FUNC
#endif

/* 游泳算法 */
#ifdef CONFIG_ALG_SWIMMING_ANALYSIS
#define ALGO_SUPPORT_SWIMMING_ANALYSIS_FUNC
#endif

#ifdef CONFIG_ALG_SWIMMING_ANALYSIS_IN_SHUB
#define ALGO_SUPPORT_SWIMMING_ANALYSIS_IN_SHUB
#endif

/* 血糖算法 */
#ifdef CONFIG_BG_ALGO
#define USE_BG_ALGO
#endif

/* 椭圆机&划船机算法 */
#ifdef CONFIG_ALG_ELLIPTICAL_ROWING
#define ALGO_SUPPORT_ELLIPTICAL_ROWING_FUNC
#endif

#ifdef CONFIG_ALG_ALS
#define ALGO_SUPPORT_ALS_FUNC
#endif

#ifdef CONFIG_ALG_PS
#define ALGO_SUPPORT_PS_FUNC
#endif

/* 环境光控制屏幕亮度。亮屏lcd_resume时候订阅， lcd_suspend退订 */
#ifdef CONFIG_ALG_UV
#define ALGO_SUPPORT_UV_FUNC
#endif

/* 跌倒检测出了需要6轴数据50HZ，还需要气压计数据25HZ */
#ifdef CONFIG_ALG_BARO
#define ALGO_SUPPORT_BARO_FUNC
#endif

#ifdef CONFIG_ALG_TEMP
#define ALGO_SUPPORT_TEMPERATURE_FUNC
#endif

#ifdef CONFIG_ALG_COMPASS
#define ALGO_SUPPORT_COMPASS_FUNC
#endif

/* 3660 watch手表硬件支持中断提示转动了90， 180， 270度 */
#ifdef CONFIG_ALG_ORIENTATION
#define ALGO_SUPPORT_ORIENTATION_FUNC
#endif

/* 3660 watch手表硬件配置成anymotion模式，如果动了一下，就触发中断。eg: 座钟，手表动了就亮屏*/
#ifdef CONFIG_ALG_WAKEUP
#define ALGO_SUPPORT_WAKEUP_FUNC
#endif

#ifdef CONFIG_VAD_SENSOR
#define ALGO_SUPPORT_VAD_SENSOR_FUNC
#endif
/* algo function config */

/* algo simulator test */
#ifdef CONFIG_TEST_ALGO_SIMULATOR
#define TEST_ALGO_SIMULATOR         1

#ifdef CONFIG_TEST_ACCEL            /* 所有使用gsensor的算法测试都需要打开此宏控 */
#define TEST_GSENSOR_ALGO           1
#endif

#ifdef CONFIG_TEST_ACTIVITY_RECOGNIZER
#define ACTIVITY_RECOGNIZER_SIMULATOR_TEST_ENABLE 1
#endif

#ifdef CONFIG_TEST_FALL_DETECTION
#define FALL_DETECTION_SIMULATOR_TEST_ENABLE  1
#endif

#ifdef CONFIG_TEST_HEARTRATE        /* 所有使用心率的算法测试都需要打开此宏控 */
#define TEST_HR_SENSOR_ALGO         1
#endif

#ifdef CONFIG_TEST_STEP
#define STEP_SIMULATOR_TEST_ENABLE  1
#endif

#ifdef CONFIG_TEST_TILT
#define TILT_SIMULATOR_TEST_ENABLE  1
#endif

#ifdef CONFIG_TEST_TWOTAP_DETECTION
#define TWOTAP_DETECTION_SIMULATOR_TEST_ENABLE 1
#endif

#ifdef CONFIG_TEST_GESTURE_RECOGNIZER
#define GESTURE_RECOGNIZER_SIMULATOR_TEST_ENABLE 1
#endif

#endif
/* algo simulator test */

/* 3660: 跌倒并且用户确认跌倒了以后，开机sasos监控30s，采集心率raw绿光的ppg数据，频率从普通的25HZ升高到100Hz，也开启gps，每3s采集位置 */
#ifdef CONFIG_DEBUG_PPG
#define DEBUG_PPG_DATA
#endif

/* 3660: 采集falldetect的前6s+后30s的gcc，gyro数据和气压数据 */
#ifdef CONFIG_SAVE_DATASET
#define SAVE_DATASET
#endif

/* 3660 epi要求: 采集3轴/6轴/睡眠accel和rri等数据 */
#ifdef CONFIG_SENSOR_RAW_DATA_SAVE_ENABLE
#define SENSOR_RAW_DATA_SAVE_ENABLE
#endif

#ifdef CONFIG_SLEEP_INPUT_DATA_SAVE_ENABLE
#define SLEEP_INPUT_DATA_SAVE_ENABLE
#endif

#ifdef CONFIG_SENSOR_I2C_ERR_STAT_ENABLE
#define SENSOR_I2C_ERR_STAT_ENABLE
#endif

#ifdef CONFIG_SENSOR_ALS_DEBUG_LOG_ENABLE
#define SENSOR_ALS_DEBUG_LOG_ENABLE
#endif

#endif

