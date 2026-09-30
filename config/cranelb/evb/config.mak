# Default configuration for riscv64-softmmu
# Uncomment the following lines to disable these optional devices:
#
###################################
#ACC driver
#Refer to sensor_drv\gsensor\Readme
###################################
CONFIG_ACC=y
#3607
CONFIG_QMA6100P=n
CONFIG_DA215S=n
#evb
CONFIG_STK8321=y
#INNOVATECH ACC
CONFIG_ICM42670=n
#INNOVATECH 地磁传感器
#ST ACC
CONFIG_LSM6DSO=n
CONFIG_LSM6DSO_ORIENTATION=n
CONFIG_LSM6DSO_ORIENTATION_USE_INT1=n
CONFIG_LSM6DSO_ORIENTATION_USE_INT2=n

CONFIG_LSM6DSO_WAKEUP=n

#ST ACC

###################################
#HR driver
#Refer to sensor_drv\hrsensor\Readme
###################################
CONFIG_HR=y
#3607
CONFIG_BD1688=n
#evb
CONFIG_PAH8112ES=n
CONFIG_HRS3300=n
#INNOVATECH HR
CONFIG_VC9202=n
CONFIG_HX3918=n

###################################
#ALS driver
#Refer to sensor_drv\als_sensor\Readme
###################################
CONFIG_ALS=y
#3607
#evb
CONFIG_ALS_STK31860=n

###################################
#barometric driver
#Refer to sensor_drv\baro_sensor\Readme
###################################
CONFIG_BARO=y
#3607
#evb
CONFIG_LPS22HHTR=n

###################################
#msensor driver
#Refer to sensor_drv\msensor_sensor\Readme
###################################
CONFIG_MSENSOR=y
#3607
#evb
CONFIG_QMC6308=n

###################################
#psensor driver
#Refer to sensor_drv\psensor_sensor\Readme
###################################
CONFIG_PSENSOR=y
#3607
#evb
CONFIG_W2101=n

###################################
#temperature_sensor driver
#Refer to sensor_drv\temperature_sensor\Readme
###################################
CONFIG_TEMP=y
#3607
#evb
CONFIG_CT7117=n

###################################
#uv_sensor driver
#Refer to sensor_drv\uv_sensor\Readme
###################################
CONFIG_UV=y
#3607
#evb
CONFIG_STK38860=n

###################################
# ALGO
###################################
#shub algo lib
CONFIG_ALG_ACCEL=y
CONFIG_ALG_ACTIVITY_RECOGNIZER=y
CONFIG_ALG_TILT=y
CONFIG_ALG_FALL_DETECTION=y
CONFIG_ALG_STEP=y
CONFIG_ALG_GESTURE_RECONGIZER=n
CONFIG_ALG_SOUND_RECOGNITION=n
CONFIG_ALG_HANDWASHING_DETECTION=n
CONFIG_ALG_SWIMMING_ANALYSIS=n
CONFIG_ALG_SWIMMING_ANALYSIS_IN_SHUB=n

CONFIG_ALG_TWOTAP_DETECTION=n
CONFIG_ALG_SLEEP_INTEGRATION=n
#sensor lib
CONFIG_ALG_COMPASS=y

#no lib
#CONFIG_ALG_ALS=y
#CONFIG_ALG_PS=y
#CONFIG_ALG_UV=y
#CONFIG_ALG_BARO=y
#CONFIG_ALG_TEMP=y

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

CONFIG_SAVE_DATASET=n

CONFIG_SENSOR_I2C_ERR_STAT_ENABLE=n

CONFIG_SENSOR_ALS_DEBUG_LOG_ENABLE=n

CONFIG_SLEEP_INPUT_DATA_SAVE_ENABLE=n
CONFIG_SENSOR_RAW_DATA_SAVE_ENABLE=n
CONFIG_A_G_DATA_ALTERNATING_INPUT=n

###################################
# global macro definitions
###################################
DEFINE_SENSOR_HUB_APP=1
DEFINE_STEP_COUNTER_ALGO_ENABLE=1
DEFINE_USE_NV_CONTROL_FOR_LOW_POWER_TEST=1

