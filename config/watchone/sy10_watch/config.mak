# Default configuration for riscv64-softmmu
# Uncomment the following lines to disable these optional devices:
#
# CONFIG_XXXX supply macro for compile and C code
# eg： CONFIG_XXXX -> #ifdef XXXX
#      DEFINE_XXXX -> #ifdef XXXX
# refer to: config/watchone/board_config.h
#
###################################
#ACC driver
#Refer to sensor_drv\gsensor\Readme
###################################
CONFIG_ACC=y

CONFIG_LSM6DSO=n
CONFIG_LSM6DSO_ORIENTATION=n
CONFIG_LSM6DSO_ORIENTATION_USE_INT1=n
CONFIG_LSM6DSO_ORIENTATION_USE_INT2=n
CONFIG_LSM6DSO_WAKEUP=n

CONFIG_QMI8658=y

CONFIG_QMA6100P=y

###################################
#HR driver
#Refer to sensor_drv\hrsensor\Readme
###################################
CONFIG_HR=y

CONFIG_HX3918=y

CONFIG_HR_ALGO=y
CONFIG_SPO2_ALGO=y
CONFIG_VP_ALGO=n
CONFIG_SDNN_ALGO=n
CONFIG_RRI_ALGO=n
CONFIG_RR_ALGO=n
CONFIG_HRV_SERVICE_ALGO=n
CONFIG_24H_MONITOR=y
CONFIG_HRV_ALGO=y
CONFIG_BG_ALGO=n
###################################
#ALS driver
#Refer to sensor_drv\als_sensor\Readme
###################################
CONFIG_ALS=y

#first
CONFIG_OPT3001=n

#second, code+data, need 2K
CONFIG_STK3AEX=n

CONFIG_W1160=y

###################################
#barometric driver, has
#Refer to sensor_drv\baro_sensor\Readme
###################################
CONFIG_BARO=y

CONFIG_LPS22HHTR=n

CONFIG_MSPC110=n

CONFIG_MSPC870W=n

CONFIG_STK71263=y

###################################
#msensor driver, has
#Refer to sensor_drv\msensor_sensor\Readme
###################################
CONFIG_MSENSOR=y

CONFIG_QMC6308=y

###################################
#temperature_sensor driver, has
#Refer to sensor_drv\temperature_sensor\Readme
###################################
CONFIG_TEMP=y

CONFIG_NST117=y

###################################
#uv_sensor driver, has
#Refer to sensor_drv\uvsensor\Readme
###################################
CONFIG_UV=y

CONFIG_STK68960_UV=y

###################################
# ALGO
###################################
#shub algo lib, in sasos.rom, no malloc and static var
#common
CONFIG_ALG_ACCEL=y
CONFIG_ALG_GYRO=y
CONFIG_ALG_MAG=y
CONFIG_ALG_TILT=y
CONFIG_ALG_STEP=y
CONFIG_ALG_GESTURE_RECONGIZER=y
CONFIG_ALG_SLEEP_INTEGRATION=y
CONFIG_ALG_SWIMMING_ANALYSIS=y
CONFIG_ALG_SWIMMING_ANALYSIS_IN_SHUB=n
CONFIG_ALG_UV=y

#multi choices
#ASR
CONFIG_ALG_TWOTAP_DETECTION=n
CONFIG_ALG_FALL_DETECTION=n
CONFIG_ALG_ACTIVITY_RECOGNIZER=n

#epi no not need
CONFIG_ALG_SOUND_RECOGNITION=n
#洗手检测
CONFIG_ALG_HANDWASHING_DETECTION=n
#鼾声检测
CONFIG_ALG_SNORE_DETECTION=n

#EPICAIGO private lib, in sensorhub app bin, can has malloc and static var
CONFIG_ALG_TWOTAP_DETECTION_EPICAIGO=y
CONFIG_ALG_FALL_DETECTION_EPICAIGO=y
CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO=y

#sensor lib
CONFIG_ALG_COMPASS=y
#no lib
CONFIG_ALG_ALS=y
CONFIG_ALG_BARO=y
CONFIG_ALG_TEMP=y

CONFIG_ALG_ORIENTATION=y

CONFIG_ALG_WAKEUP=y

###################################
# TEST
###################################
CONFIG_TEST_ALGO_SIMULATOR=n

CONFIG_TEST_ACCEL=y
CONFIG_TEST_ACTIVITY_RECOGNIZER=y
CONFIG_TEST_FALL_DETECTION=y
CONFIG_TEST_HEARTRATE=y
CONFIG_TEST_STEP=y
CONFIG_TEST_TILT=y

CONFIG_DEBUG_PPG=y
CONFIG_SAVE_DATASET=y

CONFIG_SENSOR_I2C_ERR_STAT_ENABLE=y

CONFIG_SENSOR_ALS_DEBUG_LOG_ENABLE=y

CONFIG_SLEEP_INPUT_DATA_SAVE_ENABLE=y
CONFIG_SENSOR_RAW_DATA_SAVE_ENABLE=y
CONFIG_A_G_DATA_ALTERNATING_INPUT=y

###################################
# global macro definitions
###################################
DEFINE_SENSOR_HUB_APP=1
DEFINE_STEP_COUNTER_ALGO_ENABLE=1
#DEFINE_TEST_ALGO_SIMULATOR=0
#DEFINE_STEP_SIMULATOR_TEST_ENABLE=1
#DEFINE_TILT_SIMULATOR_TEST_ENABLE=1
#DEFINE_ACTIVITY_RECOGNIZER_SIMULATOR_TEST_ENABLE=1
#DEFINE_FALL_DETECTION_SIMULATOR_TEST_ENABLE=1

###################################
# sensor drv global macro definitions
###################################
#DEFINE_USE_GSENSOR_STK8321=1
#DEFINE_USE_HR_SENSOR_PAH8112=1
#DEFINE_USE_GSENSOR_LSM6DSO=1
#DEFINE_USE_ALS_SENSOR_STK31860=1
#DEFINE_USE_MSENSOR_QMC6308=1
#DEFINE_USE_ALS_SENSOR_STK31860=1
#DEFINE_USE_ALS_SENSOR_STK3AEX=1
#DEFINE_USE_BARO_SENSOR_LPS22HHTR=1
#DEFINE_USE_PS_SENSOR_W2101=1
#DEFINE_USE_TPS_SENSOR_CT7117=1
#DEFINE_USE_TPS_SENSOR_NST112=1
#DEFINE_USE_UV_SENSOR_STK38860=1

DEFINE_HR_SENSOR_USE_DATA=1
DEFINE_USE_NV_CONTROL_FOR_LOW_POWER_TEST=1

