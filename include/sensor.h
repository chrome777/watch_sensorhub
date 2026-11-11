#ifndef __SENSOR_H__
#define __SENSOR_H__

#include "board_config.h"
#include "sensor_board_api.h"
#include "sensor_types.h"
#include "sensor_service.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef SENSOR_HUB_APP
typedef struct {
    int16_t sender_pid;     /**< PID of sending thread. Will be filled in
                                      by msg_send. */
    uint16_t type;          /**< Type field. */
    union {
        void *ptr;          /**< Pointer content field. */
        uint32_t value;     /**< Value content field. */
    } content;              /**< Content of the message. */
} sensorhub_msg_t;
#endif

typedef enum {
    SENSOR_SAMPLING_FREQUENCY_NOT_SET   = 0,
    SENSOR_SAMPLING_FREQUENCY_10HZ      = 10,
    SENSOR_SAMPLING_FREQUENCY_15HZ      = 15,
    SENSOR_SAMPLING_FREQUENCY_25HZ      = 25,
    SENSOR_SAMPLING_FREQUENCY_35HZ      = 35,
    SENSOR_SAMPLING_FREQUENCY_50HZ      = 50,
    SENSOR_SAMPLING_FREQUENCY_100HZ     = 100,
    SENSOR_SAMPLING_FREQUENCY_200HZ     = 200,
    SENSOR_SAMPLING_FREQUENCY_MAX
} SensorOdrHz;

typedef struct {
    uint32_t odr;
    uint32_t period;
    uint32_t save_raw_data;
    uint16_t type;
} SensorItemInfo;

#define GSENSOR_FIFO_WATER_MARK_LEVEL_10     10
#define GSENSOR_FIFO_WATER_MARK_LEVEL_20     20
#define GSENSOR_FIFO_WATER_MARK_LEVEL_30     30

//按fifo从小到大顺序排列，而且odr由高到低排列
//#ifdef SENSOR_HUB_APP
#if 0
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ASRTILT            10 //订阅AsrTilt.        50HZ fifo_wm 10, 200ms, 抬腕亮屏更灵敏
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPCOUNT       20 //订阅AsrStepCount. 50HZ fifo_wm 20, 400ms, 运动计步（BD1688心率50ms打醒一次CR5，hx3918心率40ms打醒一次CR5，并且hx3918心率320ms需要获取8组gsensor数据，所以400ms读到ACC更匹配）
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ACCEL              20 //订阅accel.          50HZ fifo_wm 20, 400ms, 运动模式，eg: 跳绳，仰卧起坐，深蹲，深蹲跳，波比跳，登山者，开合跳
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPSTATISTICS  30 //订阅AsrStepCount. 25HZ fifo_wm 30, 1.2s,  健康计步AsrStepStatistics，睡眠AsrSleepAnalysis，自动姿态识别AsrActiRecog
#else
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ASRTILT            20 //订阅AsrTilt.        50HZ fifo_wm 20, 400ms, 抬腕亮屏
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPCOUNT       20 //订阅AsrStepCount. 50HZ fifo_wm 20, 400ms, 运动计步（BD1688心率50ms打醒一次CR5，hx3918心率40ms打醒一次CR5，并且hx3918心率320ms需要获取8组gsensor数据，所以400ms读到ACC更匹配）
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ACCEL              30 //订阅accel.          50HZ fifo_wm 30, 600ms, 运动模式，eg: 跳绳，仰卧起坐，深蹲，深蹲跳，波比跳，登山者，开合跳
#define GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPSTATISTICS  30 //订阅AsrStepCount. 25HZ fifo_wm 30, 1.2s,  健康计步AsrStepStatistics，睡眠AsrSleepAnalysis，自动姿态识别AsrActiRecog

/* 心率sensor 心率和血氧用polling模式保证和acc数据同步，所以设定的门限值 */
#define GSENSOR_FIFO_IRQ_PERIOD_THRESHOLD_FOR_HR         1000

/**
 * ui ag app和ui ppg app各自采集gsensor raw data 和 ppg
 * ui ag app设置采集方式为文件存储模式DATA_PATH_FILE_UPLOAD, 需要匹配的wm设置如下:
 * case1: ui设置gsensor 25hz的话，ppg 100/200 wm是 10，代码默认使用50hz降采样代替25hz，同case2配置
 * case2: gsensor 50hz， ppg 100/200 wm 20
 * case3：gsensor 100hz，ppg 100/200 wm 30
 * case4：raw data未订阅，独立开启ppg，ppg 100/200 wm 20
 */
#define GSENSOR_FIFO_WATER_MARK_LEVEL_RAW_DATA_50HZ      20 //case2：epi save acc/gyro raw data 50 HZ,  fifo_wm 20, 400ms, 如果ppg是200HZ, ppg 400ms 80*4=320字节, ppg 100hz, ppg 800ms 80*4=320字节, ppg 20hz, ppg 800ms 16*4=64字节
#define GSENSOR_FIFO_WATER_MARK_LEVEL_RAW_DATA_100HZ     40 //case3：epi save acc/gyro raw data 100 HZ, fifo_wm 20, 200ms, 如果ppg是200HZ, ppg 400ms 80*4=320字节, ppg 100hz, ppg 800ms 80*4=320字节, ppg 20hz, ppg 800ms 16*4=64字节
#define GSENSOR_FIFO_WATER_MARK_LEVEL_HR_SENSOR_200HZ 20 //case4：HR sensor 200hz . 50HZ fifo_wm 20, 400ms, 例如HRV, HR sensor 采样率高，以gsensor中断来轮询ppg数据，防止fifo溢出
#endif

//typedef enum SensorType SensorType;
struct SensorDevice_S;

/*define callback func and event flag for sensor hardware irq bottom half handler start*/
#define SENSOR_FLAG_START                       0x0
#define SENSOR_GSENSOR_IRQ_FLAG                 (1 << (SENSOR_FLAG_START + 0))      //receive gsensor hardware irq event flag
#define SENSOR_HR_SENSOR_HRD_IRQ_FLAG           (1 << (SENSOR_FLAG_START + 1))      //receive hr hardware hrd irq event flag
#define SENSOR_HR_SENSOR_SPO2_IRQ_FLAG          (1 << (SENSOR_FLAG_START + 2))      //receive hr hardware spo2 irq event flag
#define SENSOR_GSENSOR_NO_IRQ_FLAG              (1 << (SENSOR_FLAG_START + 3))
#define SENSOR_MSENSOR_IRQ_FLAG                 (1 << (SENSOR_FLAG_START + 4))      //polling simulator mag sensor gpio irq flag
#define SENSOR_HR_SENSOR_OFFBODY_IRQ_FLAG       (1 << (SENSOR_FLAG_START + 5))      //receive hr hardware touch irq event flag
#define SENSOR_ALS_SENSOR_IRQ_FLAG              (1 << (SENSOR_FLAG_START + 6))      //receive light sensor hardware hrv irq event flag
#define SENSOR_BARO_SENSOR_IRQ_FLAG             (1 << (SENSOR_FLAG_START + 7))      //receive barometric sensor hardware irq event flag
#define SENSOR_TEMPERATURE_SENSOR_IRQ_FLAG      (1 << (SENSOR_FLAG_START + 8))      //receive temperature sensor hardware irq event flag
#define SENSOR_HR_SENSOR_RRI_IRQ_FLAG           (1 << (SENSOR_FLAG_START + 9))      //receive hr hardware rri irq event flag
#define SENSOR_HR_SENSOR_PRESSURE_IRQ_FLAG      (1 << (SENSOR_FLAG_START + 10))     //receive hr hardware pressure irq event flag
#define SENSOR_HR_SENSOR_HRV_IRQ_FLAG           (1 << (SENSOR_FLAG_START + 11))     //receive hr hardware hrv irq event flag
#define SENSOR_PS_SENSOR_IRQ_FLAG               (1 << (SENSOR_FLAG_START + 12))     //receive pistance sensor hardware irq event flag
#define SENSOR_UV_SENSOR_IRQ_FLAG               (1 << (SENSOR_FLAG_START + 13))     //receive uv sensor hardware irq event flag
#define SENSOR_3IN1_SENSOR_IRQ_FLAG             (1 << (SENSOR_FLAG_START + 14))     //receive temperature sensor hardware irq event flag
#define SENSOR_HR_SENSOR_GLU_IRQ_FLAG           (1 << (SENSOR_FLAG_START + 15))     //receive hr hardware glu irq event flag
#define SENSOR_HR_SENSOR_ME_IRQ_FLAG            (1 << (SENSOR_FLAG_START + 16))     //receive hr hardware me irq event flag
#define SENSOR_HR_SENSOR_BP_IRQ_FLAG            (1 << (SENSOR_FLAG_START + 17))     //receive hr hardware bp irq event flag
#define SENSOR_HR_SENSOR_RR_IRQ_FLAG            (1 << (SENSOR_FLAG_START + 18))     //receive hr hardware rr irq event flag
#define SENSOR_HR_SENSOR_COMBINE_IRQ_FLAG       (1 << (SENSOR_FLAG_START + 19))     //receive hr hardware combine irq event flag
#define SENSOR_GSENSOR_ORIENTATION_IRQ_FLAG     (1 << (SENSOR_FLAG_START + 20))     //receive gsensor orientation irq event flag
#define SENSOR_GSENSOR_MONITOR_TIMER_ENABLE     (1 << (SENSOR_FLAG_START + 21))     //receive gsensor monitor timer enable event flag
#define SENSOR_GSENSOR_MONITOR_TIMER_DISABLE    (1 << (SENSOR_FLAG_START + 22))     //receive gsensor monitor timer disable event flag
#define SENSOR_VAD_SENSOR_IRQ_FLAG              (1 << (SENSOR_FLAG_START + 23))     //receive vad sensor irq event flag
#define SENSOR_HR_SENSOR_LEAK_IRQ_FLAG          (1 << (SENSOR_FLAG_START + 24))     //receive hr sensor leak test irq event flag
#define SENSOR_HR_SENSOR_IR_IRQ_FLAG            (1 << (SENSOR_FLAG_START + 25))     //receive hr sensor ir test irq event flag
#define SENSOR_HR_SENSOR_BIO_IRQ_FLAG           (1 << (SENSOR_FLAG_START + 26))     //receive hr sensor bio test irq event flag
#define SENSOR_PPG_ACCEL_SENSOR_IRQ_FLAG        (1 << (SENSOR_FLAG_START + 27))     //receive ppg accel irq event flag
#define SENSOR_ERROR_FLAG                       (1 << (SENSOR_FLAG_START + 28))
#define SENSOR_ALL_FLAG                         0x1FFFFFFF

/* 1:enable hardware step, 0:disable hardware step */
#define HW_STEP_EN                              1
/* 1:support hardware step, 0:only support hardware step */
#define HW_STEP                                 1
#define SW_STEP                                 0

/* 1:enable hardware orientation, 0:disable hardware orientation */
#define HW_ORIENTATION_EN                       1
/* 1:support hardware orientation, 0:only support hardware orientation */
#define HW_ORIENTATION                          1
#define SW_ORIENTATION                          0

/*define enum varaible for hr sensor start*/
typedef enum {
    HR_GH3220,
    HR_PAH8112ES,
    MAX_ID,
} HrSensorId;

typedef enum {
    HRM_FUNC,
    SPO2_FUNC,
    VP_CALIBRATION_FUNC,
    VP_ESTIMATION_FUNC,
    HRV_FUNC,
    RR_FUNC,
    STRESS_FUNC,
    NONE_FUNC,
} PAH8112ES_FUNC;

typedef struct {
    float x;
    float y;
    float z;
} GSENSOR_DATA;

typedef struct {
    int number;
    GSENSOR_DATA data[100];
} HR_GSENSOR_DATA;
/*define enum varaible for hr sensor end*/

/*
 * Add this structure to sensor.h near the common sensor control definitions.
 * Both sensor_compass_api.c and magnetic-sensor drivers include sensor.h via
 * the existing sensor framework headers, so this keeps the interface generic
 * and avoids making sensor_compass_api.c depend on qmc6308.h.
 */

typedef struct {
    float accel_x;
    float accel_y;
    float accel_z;

    float yaw;
    Sensor_Calibration_Data calibration_data;

    uint8_t accuracy;
    uint8_t calibration_updated;
} Sensor_Compass_Algo_Data;

#define SENSOR_CTRL_GET_ID               0x101
#define SENSOR_CTRL_SET_RANGE            0x102
#define SENSOR_CTRL_SET_ODR              0x103
#define SENSOR_CTRL_SET_MODE             0x104
#define SENSOR_CTRL_SET_POWER            0x105
#define SENSOR_CTRL_SELF_TEST            0x106
#define SENSOR_CTRL_GET_INT_STATUS       0x107
#define SENSOR_CTRL_CLEAR_INT_STATUS     0x108
#define SENSOR_CTRL_SET_FUNC             0x109
#define SENSOR_CTRL_GET_INFO             0x10A
#define SENSOR_CTRL_ALGO_INIT            0x10B
#define SENSOR_CTRL_ALGO_PROCESS         0x10C
#define SENSOR_CTRL_ALGO_CLEAN_UP        0x10D
#define SENSOR_CTRL_EXEC_CALIBRATION     0x10E
//#define SENSOR_CTRL_FACTORY_CALIBRATION  0x10F
#define SENSOR_CTRL_SUSPEND              0x110
#define SENSOR_CTRL_WEAR_CHECK           0x111
#define SENSOR_CTRL_LIGHT_LEAK_CHECK     0x112
#define SENSOR_CTRL_FT_GRAY_CARD_MODE    0x113
#define SENSOR_CTRL_LAB_TEST_MODE        0x114
#define SENSOR_CTRL_SOFT_RESET           0x115
#define SENSOR_CTRL_GET_POWER_INFO       0x116
#define SENSOR_CTRL_SET_CALIBRATION_DATA 0x117
#define SENSOR_CTRL_SET_ODR_CONFIG       0x118
#define SENSOR_CTRL_GET_RAW_DATA         0x119
#define SENSOR_CTRL_FINISH_SYNC          0x11A
#define SENSOR_CTRL_PPG_SYNC_CONFIG      0x11B
#define SENSOR_CTRL_PPG_SYNC_ENABLE      0x11C
#define SENSOR_CTRL_PPG_SYNC_STATUS      0x11D
#define SENSOR_CTRL_USER_CMD_START       0x100  /* User commands should be greater than 0x100 */

typedef enum {
    SENSOR_CLOSE = 0,
    SENSOR_OPEN = 1 << 0,
    SENSOR_FAIL = 1 << 1,
} SensorState;

typedef enum {
    SENSOR_POLLING_MODE = 1,
    SENSOR_FIFO_MODE,
    SENSOR_FIFO_POLLING,
    SENSOR_ANYMOTION_INT,
    SENSOR_FIFO_INT_AND_POLLING_MODE,
} SensorDataMode;

#ifdef USE_SENSOR_DEBUG_RECORD
typedef enum {
    SENSOR_SUCCESS,
    SENSOR_FAIL,
    SENSOR_RECOVEY,
} Sensor_Result_Type;

typedef struct {
    uint32_t success_flag;//0 成功，1 失败
    uint32_t utc_time;
    uint32_t sensor_r_last_time;
    uint32_t sensor_h_last_time;
    uint32_t state;     //关闭，打开
    uint32_t ref_count; //引用次数
    uint32_t subscribe_array[MaxSensorType];
} sensor_run_record_info_t;
#endif

/* gsensor支持的硬件功能信息结构体 eg:支持硬件计步和硬件旋转检测功能 */
typedef struct {
    uint8_t support_hardware_step;
    uint8_t support_hardware_orientation;
    /* 后续可继续拓展支持的硬件信息 */
} gsensor_support_hardware_info_t;

/* special sensor_algo_init_param is defined for a sensor */
typedef void (*sensor_algo_init_param_func_t)(SensorType type, float *param, uint32_t param_num);

typedef struct {
    sensor_algo_init_param_func_t func;
    float *param;
    uint32_t param_num;
    uint16_t type;
} sensor_algo_init_param_t;

typedef struct {
    i2c_t i2c_dev;
    uint32_t slave_addr;        //i2c salve
    uint32_t pin_conf_index;    /* gsensor int use index 0, hrm use 1-3, als use index 4, baro use index 5, uv use index6 */
    uint32_t gpio_irq_1;
    uint32_t gpio_irq_2;
    uint32_t int_polarity;
    uint32_t gpio_rst;
    uint32_t fifo_max;
    uint8_t chip_id;
    uint8_t pull_mode;    //for pin_conf_index, default is PullNone
} SensorHardWareInfo;

/* gsensor采样范围，eg当寄存器设置±2g时采样范围为SAMPLE_RANGE_4G   */
typedef enum {
    SAMPLE_RANGE_4G = 4,
    SAMPLE_RANGE_8G = 8,
    SAMPLE_RANGE_16G = 16,
    SAMPLE_RANGE_32G = 32, /* 当寄存器设置为±16G时，对应采样范围值为32G */
} accel_sensor_sample_range_t;

typedef struct {
    uint32_t odr;
    uint32_t fifo_wm;
    uint32_t senstive;          //for gsensor
    uint32_t sensor_support_info;
    sensor_algo_init_param_t *algo_init_param;
    uint16_t work_mode;     // 1 direct mode 2 fifo mode 3 anymotion mode
    uint16_t sample_range;
    const SensorHardWareInfo *hardware_info;
    uint16_t sensor_model;
} SensorInfo;

typedef struct {
    int32_t (*init)(struct SensorDevice_S *dev);
    int32_t (*io_read_data)(struct SensorDevice_S *dev);//polling;int;fifo_int
    int32_t (*control)(struct SensorDevice_S *dev, int cmd, void *arg);
} SensorOps;

typedef struct SensorDevice_S {
    uint64_t new_timestamp; /* set timestamp when irq comes, fetch fifo data */
    uint64_t old_timestamp;
    uint64_t interval_time;
    uint64_t timestamp_offset;
    const SensorOps *ops;
    const char *name;
    uint32_t irq_cb_flag;   //irq callback set flag to sensor_run_loop thread
    /* fifo data */
    void *data_buf;
    uint32_t data_len;
    /* configure */
    uint32_t ref_count; //sensor ref_count
    sensor_mutex_t mutex;
    /* info */
    SensorInfo *info;
    void *polling_timer;//Used to support sensor polling mode of operation
    uint32_t polling_period;
    void (*polling_timer_callback)(sensor_timer_cb_para_t);
    sensor_ll_t algo_list;

    void *hardware_info; //使用指针成员方便拓展支持更多的硬件信息,这里使用void类型将兼容所有sensor类型,使用者可根据需求进行强制类型转换
    uint32_t save_raw_data;

    uint16_t state;     // sensor state,close or open
    uint16_t tag;       // sensor id
}SensorDevice;

typedef void (*Sensor_Run_Loop_Event_Callback)(uint32_t flag);
/*define callback func and event flag for sensor hardware irq bottom half handler end*/

void gsensor_adjust_axis_direction(SensorTag tag, uint16_t x_src, uint16_t y_src, uint16_t z_src, \
                                   int16_t *x_dst, int16_t *y_dst, int16_t *z_dst);

int sensor_is_open_or_close(SensorDevice *dev);
void update_sensor_dev_interval_time(SensorDevice *dev, uint32_t fifo_data_number);
uint32_t sensor_open(SensorTag tag, SensorItemInfo item_info, uint8_t index);
uint32_t sensor_close(SensorTag tag, SensorItemInfo item_info);
uint32_t sensor_control(SensorDevice *dev, int cmd, void *arg);
void sensor_mutex_lock(SensorDevice *sensor);
void sensor_mutex_unlock(SensorDevice *sensor);
SensorDevice *get_sensor_device(SensorTag tag);
int gsensor_drv_init(void);
int hr_sensor_drv_init(void);
int spo_sensor_drv_init(void);
int rri_sensor_drv_init(void);
SensorDevice *sensor_register(SensorDevice **devs);
/* each sensor device irq handler will invoke it to set flag for sensor_run_loop thread */
void sensor_irq_cb_set_flag(SensorDevice *sensor);
int32_t sensor_run_loop_init(void);
uint8_t get_sensor_task_state(void);
void sensor_algo_step_process_result_callback(uint32_t flag);
void set_shuting_down_flag(uint8_t flag);
void sensor_init_mutex_create(void);
uint8_t get_shuting_down_flag(void);
#ifdef SENSOR_HUB_APP
void hr_sensor_bhp_irq_handler(void *arg);
#endif
void set_low_power_test_info(SensorStatusInfo *info, uint32_t bytes);
void gsensor_monitor_timer_stop(void);
void gsensor_monitor_timer_start(void);

/* func:设置当前ui显示旋转的角度值 */
void sensor_set_ui_rotate_degree_value(ui_rotate_degree_t value);

/* func:得到当前ui显示旋转的角度值 */
ui_rotate_degree_t sensor_get_ui_rotate_degree_value(void);

uint32_t get_gsensor_irq_count(void);
void set_gsensor_irq_count(uint32_t cnt);

uint32_t calc_polling_time(SensorDevice *sensor, uint32_t odr, uint32_t period);
uint32_t get_sensor_sample_rate(SensorTag tag);

#ifdef __cplusplus
}
#endif

#endif
