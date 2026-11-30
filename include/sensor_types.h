/*
 * single chip: ap <-> shub          all need know thing defined in sensor_typs.h
 * two chips:   ap <-> sensorhub app all need know thing defined in sensor_typs.h
 *
 * refer to algo doc/sensorhub/Redme.txt 看shub的软件架构。
 *
 * AP和shub两头都需要访问的结构体和枚举，都需要声明三个sensor_types.h中：
 * 1. //libwatch/watchhal/include/sensor_types.h, AP和libwatch编译一起，找到的都是这个文件定义
 * 2. //framework/shub/include/sensor_types.h，   实际引用文件1
 * 3. //sensorhub/include/sensor_types.h          sensorhub app使用，riscv的芯片，2和3完全一样。
 *
 */
#ifndef SENSOR_DRV_TYPES_H
#define SENSOR_DRV_TYPES_H

#include <stdint.h>
#include <stddef.h>

/* two chip watchone: sensorhub APP run on riscv chip run the code with SENSOR_HUB_APP. AP chip use sensor_types.h from libwatch directly */
#ifdef SENSOR_HUB_APP
#include "sensor_board_api.h"
/*
 * ********************************************************************
 * libwatch，AP和shub 三处都需要访问的结构体,
 * eg: SensorType
 * ********************************************************************
 */
typedef int (*Sensor_Callback)(void *data, size_t size, void *cookie);
typedef uint32_t sensor_24h_t;

typedef enum SensorType {
    Invalid_ = 0,
    //后续如果要增加心率相关的sensor_type，需要放在HrSensorTypeStart-HrSensorTypeBgStart-HrSensorTypeBgEnd-HrSensorTypeEnd范围内，便于判断心率type。
    // The order of this enum must correspond to sensor types in nanohub's
    // sensType.h
    Accel,                                                  // 1
    AsrStepStatistics_soft,                                 // 2
    AsrStepCount_soft,                                      // 3
#if 0
    AnyMotion,
    NoMotion,
    SignificantMotion,
    Flat,
    Gyro,
    GyroUncal,
    Magnetometer,
    MagnetometerUncal,
    Barometer,
    Temperature,
    AmbientLightSensor,
    Proximity,
    Orientation,
#endif
#if 0
    Gravity,
    LinearAccel,
    RotationVector,
    GeomagneticRotationVector,
    GameRotationVector,
#endif
    StepCount,                                            // 4
    //StepDetect,
    //Gesture,
    //Tilt,
    //DoubleTwist,
    //DoubleTap,
    //WindowOrientation,
    //Hall,
    //Activity,
    //Vsync,
    //CompressedAccel,
    //WristTilt,
    //CompressedMag,
    //Humidity,

    //Moter,
    //FuelGauge,
    //LCD,
    //ppgRawData,
    //ppgLOG,
    //SingleTap,
    //AsrDoubleTap,       // Embedded
    //AsrShake,           // Embedded
    AsrTilt,                // Embedded                     // 5
    AsrSigMotion,           // Embedded                     // 6
    AsrStepDetect,          // Embedded                     // 7
    AsrStepCount,           // Embedded                     // 8
    AsrStepCountWakeup,     // Embedded                     // 9
    AsrActiRecog,           // Triple                       // 10
    AsrBikingDetect,        // Embedded                     // 11
    AsrActiData,            // Triple                       // 12
    AsrSleepAnalysis,       // Triple                       // 13
    //AsrPDR,             // Triple
    //AsrTime,
    //AsrModeManager,
    //AsrPwmMoter,
    //AsrKeyManager,
    //AsrCustomFlash,
    AsrStepStatistics,                                      // 14
    //AsrLcdApi,
    AsrGsensorTypeEnd = AsrStepStatistics,                  // 14
#if 0
    FuelGauge2,
    FuelGauge3,
    FuelGauge4,
    PpgTouch            = 98,
    SpiOled             = 99,
    FingerPpgRaw        = 100,
    FingerPpg,
#endif
    HrSensorTypeStart,                          // 15
    LowLatencyOffBody   = HrSensorTypeStart,    // 15
    HeartRateECG,                               // 16
    StaticPPG,                                  // 17
    HeartRatePPG,                               // 18
    PpgSpo2,                                    // 19
    PpgSdnn,                                    // 20
    //HdPpgRaw,
    AsrPpgRri,                                  // 21
    AsrPpgBp,                                   //blood press                     // 22
    AsrPpgBg,                                   //blood glucose                   // 23
    AsrPpgPressure,                             // 24
    AsrPpgHrv,                                  // 25
    AsrPpgRr,                                   // 26
    AsrPpgCombine,                              // 27
    EngineerModePPG,                            // 28
    AsrHrCalibrate,                             // 29
    AsrHrLeakTest ,                             // 30
    AsrHrIrTest ,                               // 31
    AsrHrBioTest ,                              // 32
    //----------------------------------------------------------
    HrSensorTypeBgStart,                        // 33
    //----------------------------------------------------------
    AsrBgHR = HrSensorTypeBgStart,              // 33
    AsrBgPpgSpo2,                               // 34
    AsrBgPpgSdnn,                               // 35
    AsrBgPpgRri,                                // 36
    AsrBgPpgBp,                                 //background blood press          // 37
    AsrBgPpgBg,                                 //background blood glucose        // 38
    AsrBgPpgPressure,                           // 39
    AsrBgPpgHrv,                                // 40
    AsrBgPpgRr,                                 // 41
    //----------------------------------------------------------
    HrSensorTypeBgEnd   = AsrBgPpgRr,           // 41
    //----------------------------------------------------------
    HrSensorTypeEnd     = HrSensorTypeBgEnd,    // 41, no use

    AsrCompass,                                 // 42
    AsrFallDetect,                              // 43
    Light,                                      // 44
    Barometric,                                 // 45
    Ps,                                         // 46
    Temperature,                                // 47
    Uv,                                         // 48
    Mag,                                        // 49
    Gyro,                                       // 50
    _3in1,                                      // 51
    AsrPpgMet,                                  //metabolic                     // 52
    AsrBgPpgMet,                                //background metabolic          // 53
    AsrDoubleTap,                               //double taps detection         // 54
    AsrGesRecog,                                //gesture recognizer            // 55
    AsrOrientation,                             //gsensor support orientation   // 56
    AsrOrientation_Soft,                        //soft support orientation      // 57
    AsrWakeup,                                  // 58
    Asr24hMonitor,                              // 59
    AsrSoundRecog,                              // 60
    AsrHandwashing,                             // 61
    BgBarometric,                               // 62
    AsrSwimmingAnalysis,                        // 63
    AsrAccelRawData,                            // 64
    AsrGyroRawData,                             // 65
    AsrEllipRow,                                // 66
    AsrVadRaw,                                  // 67
    MaxSensorType,
} SensorType;

#if 1
enum SensorSpecialRate {
    None        = 0,
    OnDemand    = (int)0xFFFFFF00,
    OnChange    = (int)0xFFFFFF01,
    OneShot     = (int)0xFFFFFF02,
};
#endif

enum {
    IOT_ERR_S_SUCCESS           = 0,
    IOT_ERR_S_HARDWARE_IR_TOUCH = 0,
    IOT_ERR_S_FAILURE,
    IOT_ERR_S_SOFTWARE_IR_TOUCH,
    IOT_ERR_S_SENSORHUB_NO_INIT,
};

#define HR_SENSOR_SUPPORT_HW_WEAR_CHECK       (1 << 10)
#define HR_SENSOR_SUPPORT_GLU_MEASURE         (1 << 9)
#define HR_SENSOR_SUPPORT_ME_MEASURE          (1 << 8)
#define HR_SENSOR_SUPPORT_HR_MEASURE          (1 << 7)
#define HR_SENSOR_SUPPORT_SPO2_MEASURE        (1 << 6)
#define HR_SENSOR_SUPPORT_BP_MEASURE          (1 << 5)
#define HR_SENSOR_SUPPORT_HRV_MEASURE         (1 << 4)
#define HR_SENSOR_SUPPORT_RR_MEASURE          (1 << 3)
#define HR_SENSOR_SUPPORT_RRI_MEASURE         (1 << 2)
#define HR_SENSOR_SUPPORT_PRESSURE_MEASURE    (1 << 1)
#define HR_SENSOR_SUPPORT_IRQ_MODE            (1 << 0)

/*
 * ********************************************************************
 * libwatch 不需要访问的，但是AP和shub两头都需要一致性的结构体,
 * eg: sensorTag, defined for AP and sensorhub app
 * ********************************************************************
 */
#if 1
/*
 * heartrate sensor
 * pah8112es, contain several tag, tag_heart, tag_rri and tag_spo2.
 *            tag_heart, output hr result.
 *            tag_rri,   output rri result, for hrv algo.
 *            tag_spo2,  output spo2 and static_hr result.
 * hrs3300,   tag_heart, output hr and bp result.
 * bd1688,    tag_heart, output hr, spo2 and bp result.
 *
 * single chip: ap <-> shub        all need know SensorTag
 * two chips: ap <-> sensorhub app all need know SensorTag
 */

/* list all sensors chip, different evb may only support some of them */
typedef enum {
    TAG_UNKNOW,         /* 0, if dev forgets set tag, it is unknow */

    /* ldo7 常开 */
    TAG_ACCEL,          /* 1 */
    TAG_GYRO,           /* 2 */
    TAG_STEP,           /* 3 */
    TAG_AG,             /* 4 */

    //SENSOR_TYPE_UV    /* ldo7 常开，客户可修改ldo */
    TAG_UV,             /* 5 */

    /* ldo10 用才开 */
    //SENSOR_TYPE_HRM
    TAG_HEART,          /* 6 */
    TAG_SPO2,           /* 7 */
    TAG_PRESSURE,       /* 8 */
    TAG_BP,             /* 9 */
    TAG_HRV,            /* 10 */
    TAG_ME,             /* 11 */
    TAG_GLU,            /* 12 */
    TAG_OFFBODY,        /* 13 */
    TAG_RRI,            /* 14 */
    TAG_RR,             /* 15 */
    TAG_COMBINE,        /* 16 */
    TAG_HR_CALIBRATE,   /* 17 */
    TAG_HR_LEAK,        /* 18 */
    TAG_HR_IR,          /* 19 */
    TAG_HR_BIO,         /* 20 */

    /* ldo9 用才开 */
    //SENSOR_TYPE_COMPAS
    TAG_MAG,            /* 21 */
    //SENSOR_TYPE_ALS
    TAG_ALS,            /* 22 */
    //SENSOR_TYPE_TEMPERATURE
    TAG_TEMPERATURE,    /* 23 */
    //SENSOR_TYPE_BAROMETRIC
    TAG_BAROMETER,      /* 24 */

    /* ldo9 和ldo 10 用才开 */
    //SENSOR_TYPE_PROXIMIT
    TAG_PS,             /* 25 */
    //SENSOR_TYPE_3IN1
    TAG_3IN1,           /* 26 */

    /* 未调试过，未知ldo */
    //SENSOR_TYPE_SAR
    TAG_SAR,            /* 27 */

    /* gsensor的硬件支持设备旋转检测的功能 */
    TAG_ORIENTATION,    /* 28 */

    TAG_WAKEUP,         /* 29 */

    TAG_VAD,            /* 30 */

    TAG_PPG_ACCEL,      /* 31 */

    SENSOR_TAG_MAX,     /* 32 */
} SensorTag;

typedef struct {
    uint16_t sensor_tag;
    uint16_t on;
    union {
        uint32_t wear_status;
    };
} SensorStatusInfo;

typedef struct {
    union {
        /* gsensor calibration data */
        struct {
            float x;
            float y;
            float z;
            int16_t offset_x;
            int16_t offset_y;
            int16_t offset_z;
            int8_t success_flag;
        };
        /* compass calibration data */
        struct {
            float mag_offset_x;
            float mag_offset_y;
            float mag_offset_z;
            float radius;
        };
        /* barometer calibration data */
        struct {
            float baro_offset_value;
            int8_t baro_success_flag;
        };
    };
} Sensor_Calibration_Data;

typedef struct {
    uint16_t difdata;
    uint16_t difdata2;
    uint16_t wear_ref1;
    uint16_t wear_ref2;
    int8_t success_flag;
} Hr_Sensor_Calibration_Data;

/*
 * sensor_drv/hr_sensor/pah815x/pah_sensor/pah_815x_config.h
 * sensor_drv/hr_sensor/pah815x/pah_sensor/pah_815x_main.c
 * ppg数据buffer size 350, 是由默认配置得到的。
 * acc数据buffer size 360, gsensor最大采样率是50hz，最大读数据时间是1200ms，所以gsensor最大数据 =
 * 50 * 1.2 * sizeof(int16_t) * 3(x,y,z) = 360 bytes.
 */

#define MAX_PPG_DEBUG_DATA_SIZE     350
#define MAX_ACC_DEBUG_DATA_SIZE     360
#define HR_SENSOR_DEBUG_DATA_LEN    60    //60s

typedef enum {
    RAW_DATA_NONE,
    RAW_DATA_SAVE_FILE,
    RAW_DATA_REPORT_UI,
} RawDataMethod;

typedef struct {
    uint32_t current_timestamp;
    uint32_t algo_timestamp;
    uint32_t frame_cnt;
    RawDataMethod method;
    uint16_t ppg_cnt;
    uint16_t acc_cnt;
    char ppg_data[MAX_PPG_DEBUG_DATA_SIZE];
    char acc_data[MAX_ACC_DEBUG_DATA_SIZE];
}  __attribute__((aligned(CACHELINE_SIZE))) hr_sensor_ppg_debug_data_t;

typedef enum {
    PRESSURE_OK,
    PRESSURE_INVALID,
    PRESSURE_TIMEOUT,
    PRESSURE_OUT_OF_RANGE,
} air_pressure_status_t;

typedef struct {
    uint64_t timestamp;
    float value;
    air_pressure_status_t status;
} air_pressure_info_t;

/* 返回sensor self测试的结果 */
typedef struct {
    uint32_t chip_id;
    uint32_t success; /* 1:success, 0:fail */
} Sensor_Self_Test_Result;

#endif/* libwatch no need, ap and shub need */

#else
/* Single chip fulmar/3607: shub run on AP chip use the same file from libwatch, libwatch run on AP */
#include "../../../../../../../../third_party/libwatch/watchhal/include/sensor_types.h"
#endif

#endif
