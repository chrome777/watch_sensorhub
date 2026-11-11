#include "sensor.h"

#ifndef USE_WATCH_SPORT
#include "sensorhub.h"
#include "accel_sensor_list.h"
#include "hr_sensor_list.h"
#include "sensor_heartrate_api.h"
#include "als_list.h"
#include "msensor_list.h"
#include "temperature_sensor_list.h"
#include "uv_sensor_list.h"
#include "psensor_list.h"
#include "barometric_sensor_list.h"
#include "3in1_sensor_list.h"
#ifdef USE_HR_SENSOR_PAH8112
#include "pah8112es.h"
#endif
#ifdef USE_HR_SENSOR_BD1688
#include "BD_health_math.h"
#endif
#ifdef USE_VAD_SENSOR
#include "vad_sensor_list.h"
#endif
#endif

#ifdef SENSOR_HUB_APP
#include "pin_drv.h"
#include "include/libsensoralg_rom.h"
#include "sensorhub_i2c_config.h"
#include "sasos/thread_project_config.h"
#include "sasos/thread_flags.h"

sasos_bhp_event_t gsensor_bhp_event;
#if defined(USE_LSM6DSO_ORIENTATION) && defined(LSM6DSO_ORIENTATION_EVENT_MAP_INT2)
sasos_bhp_event_t gsensor_orientation_bhp_event;
#endif
sasos_bhp_event_t als_sensor_bhp_event;
sasos_bhp_event_t baro_sensor_bhp_event;
sasos_bhp_event_t mag_sensor_bhp_event;
sasos_bhp_event_t ps_sensor_bhp_event;
sasos_bhp_event_t temp_sensor_bhp_event;
sasos_bhp_event_t uv_sensor_bhp_event;
sasos_bhp_event_t _3in1_sensor_bhp_event;
sasos_bhp_event_t hr_sensor_bhp_event;
#ifdef USE_VAD_SENSOR
sasos_bhp_event_t vad_sensor_bhp_event;
#endif

static int16_t sensor_task_id;
static char sensor_task_stack[SENSOR_RUN_LOOP_TASK_STACK_SIZE];
#else
#ifdef USE_CRANEW_SPORT
#include "sensor_algo_data.h"
#include "step_counter_algo_api.h"
#include "activity_recognizer_algo_api.h"
#include "sensor_heartrate_api.h"
#include "pmu_drv.h"
#include "task.h"
#else
#include "include/sensorhub.h"
#include "../sensor_drv/gsensor/accel_sensor_list.h"
#include "../sensor_drv/hr_sensor/hr_sensor_list.h"
#include "../sensor_drv/hr_sensor/pah8112es/pah8112es.h"
#ifdef USE_HR_SENSOR_BD1688
#include "../sensor_drv/hr_sensor/bd1688/BD_health_math.h"
#endif
#include "lvgl/hal/hal.h"
#include "../libsensoralg/include/sensor_algo_data.h"
#include "../libsensoralg/include/step_counter_algo_api.h"
#include "../libsensoralg/include/activity_recognizer_algo_api.h"
#include "../libsensoralg/sensor_heartrate_api.h"
#include "lv_watch/lv_watch_common.h"


#define SENSOR_RUN_LOOP_TASK_PRIORITY 199
#define SENSOR_RUN_LOOP_TASK_STACK_SIZE  1024 * 8
#endif
static TASK_HANDLE *sensor_task_id;
#endif
static SensorStatusInfo low_power_test_info[SENSOR_TAG_MAX];
static sensor_mutex_t sensor_init_mutex;
static uint8_t sensor_init_mutex_flag;

static uint8_t sensor_task_state;
static uint8_t sensor_is_open;
static uint8_t sensor_is_close;

static sensor_user_event_id_t sensor_event_flag = SENSOR_INVALID_EVENT_ID;

static SensorDevice *gsensor;
static SensorDevice *gyro_sensor;

static SensorDevice *sensor_table[SENSOR_TAG_MAX];      /*all sensor table */
static void *gsensor_monitor_timer;                     /*Used to monitor whether the gsensor interrupt arrives normally */
#define GSENSOR_MONITOR_PERIOD  3000                    /*3s */

static uint8_t accel_data_error_count;

static uint8_t shuting_down_flag;

static uint64_t event_flag_timestamp;

static int sensor_common_data_read(SensorTag tag);

/* 根据UI显示方向设定A+G axis 方向 */
static ui_rotate_degree_t ui_rotate_degree_value = UI_ROTATE_0; /* 全局变量存储每次mcu侧ui的显示方向 */

void sensor_set_ui_rotate_degree_value(ui_rotate_degree_t value)
{
    ui_rotate_degree_value = value;
}

ui_rotate_degree_t sensor_get_ui_rotate_degree_value(void)
{
    return ui_rotate_degree_value;
}

void gsensor_rotation_map(int16_t x, int16_t y, int16_t *x_out, int16_t *y_out)
{
    switch (sensor_get_ui_rotate_degree_value()) {
        case UI_ROTATE_0:
            *x_out = x;
            *y_out = y;
            break;
        case UI_ROTATE_90:
            *x_out = y;
            *y_out = -x;
            break;
        case UI_ROTATE_180:
            *x_out = -x;
            *y_out = -y;
            break;
        case UI_ROTATE_270:
            *x_out = -y;
            *y_out = x;
            break;
        default:
            // fallback
            *x_out = x;
            *y_out = y;
            break;
    }
}

/*
 * ASR evb, default axis.
 * x=-y
 * y=-x
 * z=z
 */
inline void gsensor_adjust_axis_default(uint16_t x_src, uint16_t y_src, uint16_t z_src,
                                        int16_t *x_dst, int16_t *y_dst, int16_t *z_dst)
{
    *x_dst = -y_src;
    *y_dst = -x_src;
    *z_dst = z_src;
}

void gsensor_adjust_axis_direction(SensorTag tag, uint16_t x_src, uint16_t y_src, uint16_t z_src,
                                   int16_t *x_dst, int16_t *y_dst, int16_t *z_dst)
{
    if (!x_dst || !y_dst || !z_dst) {
        return;
    }

    if ((TAG_ACCEL != tag) && (TAG_GYRO != tag)) {
        return;
    }

#ifdef GSENSOR_ADJUST_AXIS_BY_CUSTOM_DEFINED
    gsensor_adjust_axis(x_src, y_src, z_src, x_dst, y_dst, z_dst);
#else
    gsensor_adjust_axis_default(x_src, y_src, z_src, x_dst, y_dst, z_dst);
#endif

    gsensor_rotation_map(*x_dst, *y_dst, x_dst, y_dst);
}
/* 根据UI显示方向设定A+G axis 方向 */

uint8_t get_shuting_down_flag(void)
{
    return shuting_down_flag;
}

void set_shuting_down_flag(uint8_t flag)
{
    shuting_down_flag = flag;
}

void set_low_power_test_info(SensorStatusInfo *info, uint32_t bytes)
{
    if (info) {
        memcpy(low_power_test_info, info, bytes);
    }
}

#ifdef USE_SENSOR_DEBUG_RECORD
SENSOR_FILE_ID sensor_run_record_file;
#define SENSOR_RUN_RECORD_FILE_FORMAT "sensor_%02d.dat"
#define SENSOR_RUN_RECORD_FILE_LEN  64
#define SENSOR_RUN_RECORD_FILE_SIZE 8196
sensor_run_record_info_t sensor_run_record_info;
static uint32_t last_time_sensor_r_task = 0;

void save_sensor_run_record_info(uint8_t sucecss_flag, SensorDevice *dev)
{
    SensorItemInfo *node = NULL;
    uint32_t filesize = 0;
    uint32_t today_sec = 0;
    char file_name[SENSOR_RUN_RECORD_FILE_LEN];
    uint8_t i = 0;
    static uint32_t cur_index = 0;

    if (!dev) {
        return;
    }

    memset(&sensor_run_record_info, 0x0, sizeof(sensor_run_record_info_t));
    memset(file_name, 0x0, sizeof(file_name));
    today_sec = get_today_current_sec_timestamps();

    snprintf(file_name, SENSOR_RUN_RECORD_FILE_LEN, SENSOR_RUN_RECORD_FILE_FORMAT, dev->tag);

    sensor_run_record_file = FDI_fopen(file_name, "rb");
    if (sensor_run_record_file) {
        FDI_fseek(sensor_run_record_file, 0, SEEK_END);
        filesize = FDI_ftell(sensor_run_record_file);
        FDI_fseek(sensor_run_record_file, 0, SEEK_SET);
    }
    FDI_fclose(sensor_run_record_file);

    if (filesize >= SENSOR_RUN_RECORD_FILE_SIZE) {
        sensor_run_record_file = FDI_fopen(file_name, "wb");
        FDI_fseek(sensor_run_record_file, sizeof(sensor_run_record_info_t) * cur_index, SEEK_SET);
        cur_index++;
        if (cur_index >= SENSOR_RUN_RECORD_FILE_SIZE / sizeof(sensor_run_record_info_t)) {
            cur_index = 0;
        }
    }
    else {
        sensor_run_record_file = FDI_fopen(file_name, "ab");
    }

    sensor_run_record_info.success_flag = sucecss_flag;
    sensor_run_record_info.utc_time = today_sec;
    sensor_run_record_info.state = dev->state;
    sensor_run_record_info.ref_count = dev->ref_count;
    sensor_run_record_info.sensor_r_last_time = last_time_sensor_r_task;
    sensor_run_record_info.sensor_h_last_time = get_last_time_sensor_h_task();

    SENSOR_LL_READ(dev->algo_list, node) {
        sensor_run_record_info.subscribe_array[i++] = node->type;
    }

    if (sensor_run_record_file) {
        FDI_fwrite(&sensor_run_record_info, 1, sizeof(sensor_run_record_info_t), sensor_run_record_file);
    }
    FDI_fclose(sensor_run_record_file);
}
#endif

void sensor_algo_step_process_result_callback(uint32_t flag)
{
    if (flag) {/* 表示当前的算法运行process error,由于是循环执行算法当出现一次error的时候这里会进来多次，这里加一个判断 > 5执行一次 */
        if (accel_data_error_count > 5) {
            sensor_send_user_event_flag(sensor_event_flag, SENSOR_GSENSOR_NO_IRQ_FLAG, SENSOR_USER_FLAG_OR);
            accel_data_error_count = 0;
            printf("[sensor] %s, accel data is error", __func__);
        }
        accel_data_error_count++;
    }
}

void update_sensor_dev_interval_time(SensorDevice *dev, uint32_t fifo_data_number)
{
    dev->new_timestamp *= 1000000; /* 单位ns */
    uint64_t origin_new_timestamp = dev->new_timestamp;

    if (dev->old_timestamp) {
        dev->new_timestamp += dev->timestamp_offset; /* 基于offset校正new_timestamp，保证时间戳永远递增 */
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s[%d] num %lu old %llu new %llu offset %llu\n", __func__, __LINE__,
                                                                 fifo_data_number,
                                                                 dev->old_timestamp,
                                                                 dev->new_timestamp,
                                                                 dev->timestamp_offset);
        if (dev->old_timestamp < dev->new_timestamp) {
            dev->interval_time = (dev->new_timestamp - dev->old_timestamp) / fifo_data_number;
        } else {
            if (dev->tag == TAG_ACCEL) {
                /* accel实际的频率为26HZ 52HZ*/
                dev->interval_time = 1000000000 / (dev->info->odr + dev->info->odr / 25); /* 单位ns */
            }
            else {
                dev->interval_time = 1000000000 / dev->info->odr; /* 单位ns */
            }
            uint64_t next_goal_timestamp = dev->old_timestamp + dev->interval_time * fifo_data_number;
            dev->timestamp_offset = next_goal_timestamp - origin_new_timestamp;
            dev->new_timestamp = next_goal_timestamp; /* 更新offset，再次校正new_timestamp，保证时间戳永远递增 */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s[%d] origin %llu goal %llu offset %llu new %llu\n", __func__, __LINE__,
                                                                          origin_new_timestamp,
                                                                          next_goal_timestamp,
                                                                          dev->timestamp_offset,
                                                                          dev->new_timestamp);
        }
    }
    else {
        if (dev->tag == TAG_ACCEL) {
            /* accel实际的频率为26HZ 52HZ*/
            dev->interval_time = 1000000000 / (dev->info->odr + dev->info->odr / 25); /* 单位ns */
        }
        else {
            dev->interval_time = 1000000000 / dev->info->odr; /* 单位ns */
        }
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s[%d] interval_time %llu new %llu\n", __func__, __LINE__, dev->interval_time, dev->new_timestamp);
    }
}

/* get device depends on tag */
SensorDevice *get_sensor_device(SensorTag tag)
{
    SensorDevice *dev = sensor_table[tag];

    return dev;
}

static void set_sensor_device(SensorDevice *dev)
{
    sensor_table[dev->tag] = dev;
}

#if USE_NV_CONTROL_FOR_LOW_POWER_TEST != 0
/* used for low power test, use nvm to control whether sensors/bt/gps/modem permit enable */
bool is_sensor_permitted_probe(SensorDevice *sensor)
{
    printf("sensor this is sensor permitted probe tag = %d, on = %d\n", sensor->tag, low_power_test_info[sensor->tag].on);
    if (low_power_test_info[sensor->tag].on == 0) {
        return false;//enable low power test
    }

    return true;//default disable low power test
}

#endif

/*
 * eg: gsensor supports: STK8321 and LIS2DW12TR, probe the valid one
 * param[0]: the dev list of an sensor type, eg: gsensor
 * power off it defaultly after check chip id, app will open it(power on) when subscribe a sensorType
 * all app subscribe uos thread must be done after sensor probe.
 */
static SensorDevice *sensor_probe(SensorDevice **devs)
{
#if USE_NV_CONTROL_FOR_LOW_POWER_TEST != 0
    uint32_t ret = 0;
#endif
    SensorDevice *sensor = *devs;

    if (sensor == NULL) {
        return NULL;
    }

    while (*devs != NULL) {
        sensor = *devs;
        if (NULL != sensor->ops->init) {
            /* sensor->mutex 用sensor_init_mutex保护，避免竞争  */
            sensor_new_mutex(&sensor->mutex, "sensor_probe");
#ifdef USE_WATCH_SPORT
            if (sensor->tag == TAG_ACCEL && startup_silent_reset()) {
                /* silent reset, gsensor没有下过电，要恢复中断，必须软件重启 */
                ret = sensor_control(sensor, SENSOR_CTRL_SOFT_RESET, NULL);
                if (ret) {
                    printf("%s %s soft reset fail!", __func__, sensor->name);
                }
                sensor_delay_ms(40);
            }
#endif

            sensor_mfp_config(sensor->info->hardware_info->pin_conf_index, sensor->info->hardware_info->pull_mode);

            if (IOT_ERR_SUCCESS == sensor->ops->init(sensor)) {
                /*printf("probe dev name=%s\n", dev->name); */
                sensor->state = SENSOR_CLOSE;

                if (((sensor->info->work_mode == SENSOR_FIFO_POLLING) || (sensor->info->work_mode == SENSOR_POLLING_MODE) || (sensor->info->work_mode == SENSOR_FIFO_INT_AND_POLLING_MODE)) && (sensor->polling_timer == NULL)) {
                    sensor_create_timer(&sensor->polling_timer);
                }
                sensor_ll_init(&(sensor->algo_list), sizeof(SensorItemInfo));
#if USE_NV_CONTROL_FOR_LOW_POWER_TEST == 0
                /* NO low power test supported */
                return sensor;
#else
                /* Low power test supported. gsensor ldo6 is open as default, must init it and suspend it to close ldo6  */
                if (is_sensor_permitted_probe(sensor)) {
                    return sensor;
                }
                else {
                    ret = sensor_control(sensor, SENSOR_CTRL_SUSPEND, NULL);
                    if (ret) {
                        printf("%s %s suspend failed", __func__, sensor->name);
                    }

                    goto err;
                }
#endif
            }
            else {
                /* continue to check next gsensor devie, delete the failed one's mutex */
                sensor_delete_mutex(&sensor->mutex);
            }
        }
        devs++;
    }

#if USE_NV_CONTROL_FOR_LOW_POWER_TEST == 0

    return NULL;
#else
err:

#ifdef SENSOR_HUB_APP
    sensor_open_i2c_pin_config_func(sensor->tag, 0);
#endif

    if (sensor && sensor->polling_timer) {
        sensor_delete_timer(sensor->polling_timer);
        sensor->polling_timer = NULL;
    }

    if (sensor) {
        sensor_delete_mutex(&sensor->mutex);
    }

    return NULL;
#endif
}

/*
 * eg: gsensor supports: STK8321 and LIS2DW12TR, probe the valid one
 * param[0]: the dev list of an sensor type, eg: gsensor
 */
SensorDevice *sensor_register(SensorDevice **devs)
{
    SensorDevice *sensor = NULL;

    sensor = sensor_probe(devs);
    if (sensor == NULL) {
        return sensor;
    }

    set_sensor_device(sensor);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Sensor Register %s success\n", sensor->name);

    return sensor;
}

/*
 * do test can use it to probe all sensors.
 * currently sensor driver init depends on user subscribe request,
 * sensorhub_interface.c sensor_hal_sensors_request() -> sensor.c sensor_open()
 */
#if 0
/* register supported sensors to table */
void sensor_drv_init(void)
{
    int ret = 0;

    ret = accel_sensor_drv_init();
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "accel sensor drv init failed");
    }

    ret = gyro_sensor_drv_init();
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "gyro sensor drv init failed");
    }

    ret = hr_sensor_drv_init();
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hr sensor drv init failed");
    }
}

#endif

uint32_t sensor_control(SensorDevice *dev, int cmd, void *arg)
{
    uint32_t ret = 0;

    if ((!dev) || (!dev->ops->control)) {
        goto error;
    }

    sensor_take_mutex(&dev->mutex);
    ret = dev->ops->control(dev, cmd, arg);
    if (ret) {
        sensor_release_mutex(&dev->mutex);
        goto error;
    }
    sensor_release_mutex(&dev->mutex);

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

/* _sensor_init -> sensor->probe, status is closed */
static int _sensor_init(SensorTag tag)
{
    int ret = IOT_ERR_S_FAILURE;

    if (tag == TAG_ACCEL) {
#ifdef CONFIG_ACC
        ret = accel_sensor_drv_init();
    }
    else if (tag == TAG_GYRO) {
        ret = gyro_sensor_drv_init();
    }
    else if (tag == TAG_STEP) {
        ret = step_sensor_drv_init();
    }
    else if (tag == TAG_ORIENTATION) {
        ret = orientation_sensor_drv_init();
    }
    else if (tag == TAG_WAKEUP) {
        ret = wakeup_sensor_drv_init();
#endif
    }
#ifdef CONFIG_HR
    else if (tag == TAG_HEART) {
        ret = hr_sensor_drv_init();
    }
    else if (tag == TAG_SPO2) {
        ret = spo_sensor_drv_init();
    }
    else if (tag == TAG_RRI) {
        ret = rri_sensor_drv_init();
    }
    else if (tag == TAG_OFFBODY) {
        ret = offbody_sensor_drv_init();
    }
    else if (tag == TAG_PRESSURE) {
        ret = pressure_sensor_drv_init();
    }
    else if (tag == TAG_HRV) {
        ret = hrv_sensor_drv_init();
    }
    else if (tag == TAG_GLU) {
        ret = glu_sensor_drv_init();
    }
    else if (tag == TAG_ME) {
        ret = me_sensor_drv_init();
    }
    else if (tag == TAG_BP) {
        ret = bp_sensor_drv_init();
    }
    else if (tag == TAG_RR) {
        ret = rr_sensor_drv_init();
    }
    else if (tag == TAG_COMBINE) {
        ret = combine_sensor_drv_init();
    }
    else if (tag == TAG_HR_CALIBRATE) {
        ret = cali_sensor_drv_init();
    }
    else if (tag == TAG_HR_LEAK) {
        ret = leak_sensor_drv_init();
    }
    else if (tag == TAG_HR_IR) {
        ret = ir_sensor_drv_init();
    }
    else if (tag == TAG_HR_BIO) {
        ret = bio_sensor_drv_init();
    }
#endif
    else if (tag == TAG_MAG) {
#ifdef CONFIG_MSENSOR
        ret = mag_sensor_drv_init();
#endif
    }
#ifndef USE_WATCH_SPORT
    else if (tag == TAG_ALS) {
#ifdef CONFIG_ALS
        ret = als_sensor_drv_init();
#endif
    }
    else if (tag == TAG_BAROMETER) {
#ifdef CONFIG_BARO
        ret = baro_sensor_drv_init();
#endif
    }
    else if (tag == TAG_PS) {
#ifdef CONFIG_PSENSOR
        ret = ps_sensor_drv_init();
#endif
    }
    else if (tag == TAG_TEMPERATURE) {
#ifdef CONFIG_TEMP
        ret = tps_sensor_drv_init();
#endif
    }
    else if (tag == TAG_UV) {
#ifdef CONFIG_UV
        ret = uv_sensor_drv_init();
#endif
    }
    else if (tag == TAG_3IN1) {
#ifdef CONFIG_3IN1
        ret = _3in1_sensor_drv_init();
#endif
    }
    else if (tag == TAG_VAD) {
#ifdef CONFIG_VAD_SENSOR
        ret = vad_sensor_drv_init();
#endif
    }
    else if (tag == TAG_PPG_ACCEL) {
#ifdef USE_PPG_ACCEL
        ret = ppg_accel_sensor_drv_init();
#endif
    }
#endif
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor drv tag=%d, init failed", tag);
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensor drv tag=%d, init success", tag);
    }

    return ret;
}

static uint32_t gsensor_irq_period;

static void set_gsensor_irq_period(uint32_t period)
{
    gsensor_irq_period = period;
}

static uint32_t get_gsensor_irq_period(void)
{
    return gsensor_irq_period;
}


/* 该函数没有锁保护，只能被sensor_open和sensor_close调用， 3607的配置 */
/*
 * sensor->info->fifo_wm, in driver info is 10 as default value. 取订阅的最高fifo配置。
 * max_odr: 25Hz, 50Hz 取订阅要求最高的频率配置。
 *
 * Accel算法推荐 50HZ，参见multi_sport_service.c
 * case1： fifo depth 原来是5                   25HZ odr， fifo深度 10个points， 40ms*10 = 400ms 一次中断打醒ap
 *
 * case2： 现在从省功耗和性能不影响角度优化：50HZ odr， fifo深度 30个points， 20ms*30 = 600ms 一次中断打醒ap， 更省功耗, 精度更高
 *
 * case2相比case1：gsenor 工作时钟是一样的，50HZ和25HZ只是抽样的odr，gsensor功耗上无区别
 *                 但是fifo中断打醒ap的间隔是影响功耗的。 case2打醒时间600ms > 400ms                              -------case2优。
 *                 从相同的时间采集的点个数多，精度高，算法准比较。 case2 30/600 > 10/400                             -------case2优。
 *
 * 计数的7中运动测试: 跳绳100次，仰卧起坐20次，深蹲，深蹲跳，波比跳，登山者，开合跳
 */
/*
 * 抬腕亮屏， 参setting_sport_gensture.c
 * 算法推荐50HZ
 * case1： fifo depth 原来是5                    25HZ odr， fifo深度 10个points， 40ms*10 = 400ms 一次中断打醒ap
 *
 * case2： 现在从省功耗和性能不影响角度优化：50HZ odr， fifo深度 20个points， 20ms*20 = 400ms 一次中断打醒ap， 更省功耗, 精度更高
 *
 * case3： 50HZ， fifo=10，  200ms打醒，抬腕反应最快。功耗一天太高。不考虑
 * case4： 50HZ， fifo=30，600ms打醒，如果600ms里的30个数据没有采集到上升趋势，再等下一个600ms，1.2s才判断出抬腕，时间太长。不考虑
 *
 * case2相比case1：gsenor 工作时钟是一样的，50HZ和25HZ只是抽样的odr，gsensor功耗上无区别
 *                 但是fifo中断打醒ap的间隔是影响功耗的。 case2打醒时间400ms == 400ms
 *                 从相同的时间采集的点个数多，精度高，算法准比较。 case2 20/400 > 10/400                             -------case2优。
 *
 *
 * 3607
 * 遍历algo_list上是否挂载AsrTilt(抬腕亮屏)type，有则设定gsensor的fifo wm为20，eg: 50Hz，Da267(watch) 400ms准时唤醒一次; stk8321(evb)不准时484ms
 * 如果设定为30 开始，比如关闭抬腕亮屏且不在运动模式， 有软计步和睡眠，eg: 25Hz， Da267(watch) 1.2s唤醒一次。节省功耗
 * 当index = 0, tag为accel时，需要遍历挂载在algo_list上所有type，寻找最大的odr并设置
 *
 * AsrTilt       50HZ fifo_wm 20, 400ms, 抬腕亮屏
 * AsrStepCount  50HZ fifo_wm 20, 400ms, 运动计步（BD1688心率50ms打醒一次CR5，hx3918心率40ms打醒一次CR5，并且hx3918心率320ms需要获取8组gsensor数据，所以400ms读到ACC更匹配）
 * Accel         50HZ fifo_wm 30, 600ms, 运动模式，eg: 跳绳，仰卧起坐，深蹲，深蹲跳，波比跳，登山者，开合跳
 * others        25HZ fifo_wm 30, 1.2s,  健康计步，睡眠，自动姿态识别
 */
static void gsensor_dynamic_adjustment_odr_and_fifo_watermark(SensorDevice *sensor, uint8_t flag)
{
    uint8_t max_odr = 50;//default 50HZ
    uint8_t fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_10;
    SensorItemInfo *node = NULL;
    uint32_t gsensor_polling_time = 0;
    int AsrTilt_is_requested = 0;
    int AsrStepCount_is_requested = 0;
    int Accel_is_requested = 0;
    int AsrFalldetect_is_requested = 0;
#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
    int AsrAccelRawData_is_requested = 0;
    int AsrGyroRawData_is_requested = 0;
#endif
    int ret = 0;

    if (!sensor) {
        return;
    }

    // 如果链表的节点排列是Accel, AsrTilt, AsrStepCount, AsrStepStatistics_soft ，acc 最多可以被下面4中type订阅,
    // 所以得按等级从小到大判读，找到最小的fifo配置。比如抬腕开了。就需要按抬腕的fifo要求，快速响应。
    SENSOR_LL_READ(sensor->algo_list, node) {
        if (node && (node->type == AsrTilt)) {
            AsrTilt_is_requested = 1;
        }

        if (node && (node->type == AsrStepCount)) {
            AsrStepCount_is_requested = 1;
        }

        if (node && (node->type == Accel)) {
            Accel_is_requested = 1;
        }

        if (node && (node->type == AsrFallDetect)) {
            AsrFalldetect_is_requested = 1;
        }

#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
        if (node && (node->type == AsrAccelRawData)) {
            AsrAccelRawData_is_requested = 1;
        }

        if (node && (node->type == AsrGyroRawData)) {
            AsrGyroRawData_is_requested = 1;
        }
#endif
    }

#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
    raw_data_setting_t setting = get_sensorhub_raw_data_setting();

    /**
     * case1: ui ag app设置采集方式为蓝牙实时上传模式DATA_PATH_BLE_DIRECT，不写入文件
     * 不会采集ppg，只需要保证ag raw data数据采集，ag raw data采集频率支持25/50/100hz
     * case2: ui ag app设置采集方式为文件存储模式DATA_PATH_FILE_UPLOAD，先存文件再上传
     * ag raw data的wm需要和ppg进行匹配，使用默认配置
     */
    if ((AsrAccelRawData_is_requested || AsrGyroRawData_is_requested)) {
        if (setting.data_path == DATA_PATH_BLE_DIRECT) {
            fifo_depth = setting.raw_data_len;
            if (setting.raw_data_rate == SENSOR_SAMPLING_FREQUENCY_100HZ) {
                max_odr = SENSOR_SAMPLING_FREQUENCY_100HZ;  // 100hz
            }
            else if (setting.raw_data_rate == SENSOR_SAMPLING_FREQUENCY_50HZ) {
                max_odr = SENSOR_SAMPLING_FREQUENCY_50HZ;  // 50hz
            }
            else if (setting.raw_data_rate == SENSOR_SAMPLING_FREQUENCY_25HZ) {
                max_odr = SENSOR_SAMPLING_FREQUENCY_25HZ;  // 25hz
            }
        } else {
            if (setting.raw_data_rate == SENSOR_SAMPLING_FREQUENCY_100HZ) {
                fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_RAW_DATA_100HZ;
                max_odr = SENSOR_SAMPLING_FREQUENCY_100HZ;  // 100hz
            }
            else if (setting.raw_data_rate == SENSOR_SAMPLING_FREQUENCY_50HZ || setting.raw_data_rate == SENSOR_SAMPLING_FREQUENCY_25HZ) {
                fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_RAW_DATA_50HZ;
                max_odr = SENSOR_SAMPLING_FREQUENCY_50HZ;  // 50hz
            }
        }
    }
    else
#endif
    if (AsrTilt_is_requested) {
        if (GSENSOR_FIFO_WATER_MARK_LEVEL_ASRTILT > fifo_depth) {
            fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_ASRTILT;
        }
    }
    else if ((AsrStepCount_is_requested) || (AsrFalldetect_is_requested)) {   /* 暂时设定跌落检测和计步采样频率和fifo深度一致 */
        if (GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPCOUNT > fifo_depth) {
            fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPCOUNT;
        }
    }
#ifdef CONFIG_HR
    else if (get_current_hr_sensor_device() && get_current_hr_sensor_device()->tag == TAG_HRV) {
            fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_HR_SENSOR_200HZ;
    }
#endif
    else if (Accel_is_requested) {
        if (GSENSOR_FIFO_WATER_MARK_LEVEL_ACCEL > fifo_depth) {
            fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_ACCEL;
        }
    }
    else {
        //eg: GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPSTATISTICS
        fifo_depth = GSENSOR_FIFO_WATER_MARK_LEVEL_ASRSTEPSTATISTICS;
        max_odr = 25;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s[%d] fifo_depth %u max_odr %u\n", __func__, __LINE__, fifo_depth, max_odr);
    if (fifo_depth > sensor->info->hardware_info->fifo_max) {
        fifo_depth = sensor->info->hardware_info->fifo_max;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_WARNING, "%s[%d] fifo_depth exceeded fifo_max %u!\n", __func__, __LINE__, fifo_depth, sensor->info->hardware_info->fifo_max);
    }

    if ((sensor->info->fifo_wm != fifo_depth) || flag) {
        sensor->info->fifo_wm = fifo_depth;
        ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_MODE, NULL);/* set work mode */
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open set mode failed, tag = %d, fifo_wm = %d", sensor->tag, sensor->info->fifo_wm);
        }
        /* 遍历algo_list上是否挂载AsrTilt和Accel两种type，有则设定gsensor的fifo wm为10，否则设定为30 结束*/
    }

    /* 当index = 0, tag为accel时，需要遍历挂载在algo_list上所有type，寻找最大的odr并设置, 如果两个订阅分别要odr为25Hz，50Hz，取最大的50Hz*/
    if ((sensor->info->odr != max_odr) || flag) {
        sensor->info->odr = max_odr;

        ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_ODR, NULL);/*find the max odr and set odr */
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open set odr failed, tag = %d, max_odr = %d", sensor->tag, sensor->info->odr);
        }
    }


    /* 计算acc的采集数据频率，eg: 400ms, 600ms, 1200ms */
    set_gsensor_irq_period((uint32_t)fifo_depth * (1000 / sensor->info->odr));

    if (sensor->info->work_mode == SENSOR_FIFO_POLLING) {
        gsensor_polling_time = (sensor->info->fifo_wm * 1000) / sensor->info->odr;

        if ((sensor->polling_timer) && (sensor->polling_timer_callback)) {
#ifdef SENSOR_HUB_APP
            sensor->polling_timer_callback(NULL);
#else
            sensor->polling_timer_callback(0);
#endif
            sensor_stop_timer(sensor->polling_timer);
            sensor_start_timer(sensor->polling_timer, (void *)sensor->polling_timer_callback, NULL, gsensor_polling_time, gsensor_polling_time);
        }
    }

    if (sensor->tag == TAG_ACCEL) {
        sensor_send_user_event_flag(sensor_event_flag, SENSOR_GSENSOR_MONITOR_TIMER_ENABLE, SENSOR_USER_FLAG_OR);/* gsensor 被打开无论第一次中断是否触发都应启动中断监控定时器 */
    }
}

void sensor_init_mutex_create(void)
{
    if (sensor_init_mutex_flag == 0) {
        sensor_init_mutex_flag = 1;
        sensor_new_mutex(&sensor_init_mutex, "sensor_run_loop");/*sensor init mutex for different task open sensor to protect the temporary resource */
    }
}

static void sensor_common_irq_handler(SensorTag tag)
{
    SensorDevice *dev = get_sensor_device(tag);

    if (!dev) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, sensor %d no open!", __func__, tag);
        return;
    }

    if (dev->irq_cb_flag) {
        sensor_send_user_event_flag(sensor_event_flag, dev->irq_cb_flag, SENSOR_USER_FLAG_OR);
    }
}

static uint32_t judge_wear_check_support_mode(SensorDevice *sensor)
{
    uint32_t support_mode;
    uint32_t ret = IOT_ERR_S_FAILURE;

    if (sensor) {
        sensor->ops->control(sensor, SENSOR_CTRL_GET_INFO, &support_mode);
        if (support_mode & HR_SENSOR_SUPPORT_HW_WEAR_CHECK) {
            ret = IOT_ERR_S_HARDWARE_IR_TOUCH;
        }
        else {
            ret = IOT_ERR_S_SOFTWARE_IR_TOUCH;
        }
#ifdef SENSOR_HUB_APP
        set_ir_touch_source(ret);
#endif
    }

    return ret;
}

uint32_t get_sensor_sample_rate(SensorTag tag)
{
    SensorDevice *sensor = get_sensor_device(tag);
    if (!sensor) {
        return 0;
    }

    return sensor->info->odr;
}

uint32_t calc_polling_time(SensorDevice *sensor, uint32_t odr, uint32_t period)
{
    uint32_t polling_time = period;

    if (sensor->info->work_mode == SENSOR_FIFO_POLLING) { /* 目前只有二供气压计mspc110设定为SENSOR_FIFO_POLLING模式 */
        if (sensor->info->fifo_wm == 0) {
            sensor->info->fifo_wm = 10; /* 防止定时器的polling_time的值为0 */
        }

        polling_time = (sensor->info->fifo_wm * 1000) / odr;
    }
    else if (sensor->info->work_mode == SENSOR_POLLING_MODE) { /* 地磁、温度、光感sensor不具有fifo功能设定为SENSOR_POLLING_MODE */
        if (period == 0) {
            polling_time = sensor->polling_period; /* 如果外部传入的period的值为0，则使用sensor驱动代码内部设定的period */
        }
        else {
            if (sensor->tag == TAG_MAG) {
                polling_time = sensor->polling_period; /* 由于TAG_MAG地磁参数电子罗盘算法库的要求产生数据的频率要求20HZ，原始采样需要按照驱动中定义的时间周期20ms获取数据 */
            }
        }
    }

    return polling_time;
}

/* has mutex can be invoked */
/*
 * parameter0 tag: indicate the hardware sensor device
 * parameter1 type: indicate the fusion sensor device about algorithm
 * parameter2 index: 0 is master hardware sensor device, 1,2..... is slave hardware sensor device\
                    master sensor deivice attach sensortype to subscribe
                    list,slave sensor don't attach sensortype to subscribe list
 *
 *                                SensorType1                SensorType2
 * SensorTag:                     [0] ACC                  [0] HR   [1] ACC
 * master tag has algo:              algo                    algo2
 * one sensorType, one algo, bind to master sensorTag
 */
uint32_t sensor_open(SensorTag tag, SensorItemInfo item_info, uint8_t index)
{
    uint32_t arg;
    uint32_t ret = IOT_ERR_S_SUCCESS;
    SensorDevice *sensor = NULL;
    SensorItemInfo *node = NULL;
    uint32_t polling_time = 0;

    sensor_take_mutex(&sensor_init_mutex);
    sensor_is_open = 1;

retry:
    sensor = get_sensor_device(tag);
    if (!sensor) {
        _sensor_init(tag);
    }

    sensor = get_sensor_device(tag);
    if (!sensor) {
        if ((tag != TAG_STEP) && (tag != TAG_ORIENTATION)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open device tag:%d fail!\n", tag);
            goto error;  /*avoid sensor init failed cause operate null pointer */
        }
        else {
            /* if tag_step or tag_orientation register failed,use tag_accel to retry */
            tag = TAG_ACCEL;
            sensor_type_remap_to_sensor_tag(item_info.type, tag);
            goto retry;
        }
    }

    sensor_release_mutex(&sensor_init_mutex);

    sensor_take_mutex(&sensor->mutex);

    if (sensor->state & SENSOR_OPEN) {
        goto success;
    }

    /* open sensor */
    if (sensor->info->hardware_info->fifo_max > 0 && sensor->data_buf == NULL) {
        /* Allocate memory for the sensor buffer */
#ifdef A_G_DATA_ALTERNATING_INPUT
        if (sensor->tag == TAG_ACCEL) {
            sensor->data_buf = malloc(sizeof(struct sensor_dat_point_t) * sensor->info->hardware_info->fifo_max * 2);
        }
        else {
            sensor->data_buf = malloc(sizeof(struct sensor_dat_point_t) * sensor->info->hardware_info->fifo_max);
        }
#else
        sensor->data_buf = malloc(sizeof(struct sensor_dat_point_t) * sensor->info->hardware_info->fifo_max);
#endif
        if (NULL == sensor->data_buf) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open malloc buf is null,tag = %d, type = %d", tag, item_info.type);
            goto error;
        }
    }

    if (!sensor->ops->control) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open control function null,tag = %d, type = %d", tag, item_info.type);
        goto error;
    }

    /* 心率是原厂算法是最高不超过 20hz
     * 配置心率的采样率，采样率是从request接口配置进去的，支持可选的20hz 25hz 50hz 100hz，
     * 佩戴监测的采样率采用的是默认的20hz，不另做配置。
     * 其他的采样率现在也只是用的默认值，
     * 使用心率的绿光ppg画脉搏包络图需要心率>=50Hz，ui界面显示4~5个周期。心率频率升高，gcc频率也要和心率频率一样才是匹配的。
     * 心率500Hz，gcc也应该50Hz匹配，如果 gcc 是25HZ，代码要修改odr，升高到50Hz
     */
    arg = item_info.odr;
    ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_ODR_CONFIG, &arg);/*set odr before power.*/
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open set odr config failed,tag = %d, type = %d", tag, item_info.type);
        goto error;
    }

    arg = 1;
    ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_POWER, &arg);/*enable sensor */
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open set power failed,tag = %d, type = %d", tag, item_info.type);
        goto error;
    }

    ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_RANGE, NULL);/*set range */
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open set range failed,tag = %d, type = %d", tag, item_info.type);
        goto error;
    }

    ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_MODE, NULL);/* set work mode */
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open set mode failed,tag = %d, type = %d", tag, item_info.type);
        goto error;
    }

    ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_ODR, NULL);/*set odr */
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor open set odr failed,tag = %d, type = %d", tag, item_info.type);
        goto error;
    }
    sensor->state |= SENSOR_OPEN;

    if (tag == TAG_OFFBODY) {
        sensor->polling_period = item_info.period;
    }

    /*
     * 1 当sensor被设定为SENSOR_FIFO_POLLING模式时，是由于该sensor具有fifo功能而不具有中断功能，此时polling的周期period = odr * fifo_watermark。
     * 订阅者可以通过改变odr参数来改变polling周期。
     * 2 当sensor被设定为SENSOR_POLLING_MODE时，是由于该sensor不具有fifo功能。sensor驱动设定sensor的工作模式为on-shot模式（发起一次读数据sensor采集一次数据）
     * 此时polling的周期period等于订阅者传递的订阅参数period。
     * 3 由于TAG_MAG地磁参数电子罗盘算法库的要求产生数据的频率要求20HZ，原始采样需要按照驱动中定义的时间周期20ms获取数据，不建议用户通过订阅者改变原始采样周期
     * 其中item_info.odr为外部传入的频率，sensor->info为驱动代码中设定的频率。
     * A+G sensor、心率sensor和气压计一供lps22hhtr采用SENSOR_FIFO_MODE即fifo+中断模式
     */
    if ((sensor->polling_timer) && (sensor->polling_period)) {
        if (sensor->info->work_mode == SENSOR_FIFO_POLLING || sensor->info->work_mode == SENSOR_POLLING_MODE) {
            if (sensor->info->work_mode == SENSOR_FIFO_POLLING && item_info.odr == 0) {
                item_info.odr = SENSOR_SAMPLING_FREQUENCY_25HZ; /* 防止被除数为0 */
            }
            polling_time = calc_polling_time(sensor, item_info.odr, item_info.period);
        }
        else {
            goto success; /* 非polling工作模式下不启动polling定时器 */
        }
        sensor_start_timer(sensor->polling_timer, (void *)sensor->polling_timer_callback, NULL, polling_time, polling_time);
    }

success:
    sensor->ref_count++;

    /* add master sensorTag on algo_list node type */
    if ((index == 0) || (tag == TAG_GYRO)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensor open add type to algo list, tag = %d, type = %d\n", tag, item_info.type);
        node = sensor_ll_ins_head(&(sensor->algo_list));
        SENSOR_ASSERT(node);
        node->type = item_info.type;
        node->odr = item_info.odr;
    }

    if ((tag == TAG_ACCEL) || (tag == TAG_GYRO)) {
        gsensor_dynamic_adjustment_odr_and_fifo_watermark(sensor, 0);
    }
#ifdef CONFIG_HR
    else if (tag == TAG_OFFBODY) {
        ret = judge_wear_check_support_mode(sensor);
    }
#endif
    else {

        /* 支持所有设定fifo mode的sensor动态调节odr,这里不需要再次调用set odr */

    }

#ifdef USE_SENSOR_DEBUG_RECORD
    save_sensor_run_record_info(SENSOR_SUCCESS, sensor);
#endif

    sensor_is_open = 0;
    sensor_release_mutex(&sensor->mutex);

    return ret;

error:
    sensor_open_i2c_pin_config_func(tag, 0);
    sensor_is_open = 0;

    if (sensor) {
#ifdef USE_SENSOR_DEBUG_RECORD
        save_sensor_run_record_info(SENSOR_FAIL, sensor);
#endif
        sensor_release_mutex(&sensor->mutex);
    }
    else {
        sensor_release_mutex(&sensor_init_mutex);
    }

    return IOT_ERR_S_FAILURE;
}

uint32_t sensor_close(SensorTag tag, SensorItemInfo item_info)
{
    uint32_t arg = 0;
    uint32_t ret = IOT_ERR_SUCCESS;
    SensorDevice *sensor = NULL;
    SensorItemInfo *node = NULL;

    sensor = get_sensor_device(tag);

    if ((!sensor) || (sensor->ref_count == 0)) {
        return ret;
    }

    sensor_take_mutex(&sensor->mutex);
    sensor_is_close = 1;

    SENSOR_LL_READ(sensor->algo_list, node) {
        if (item_info.type == node->type) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensor close remove type on algo_list, tag = %d, type = %d", tag, item_info.type);
            sensor_ll_remove(&(sensor->algo_list), node);
            sensor_ll_mem_free(node);
            break;
        }
    }

    /* ACCEL和GYRO在release的时候都做一次odr和fw的决策，这样能够使得dev->info->fw恢复正常值 */
    if ((tag == TAG_ACCEL) || (tag == TAG_GYRO)) {
        gsensor_dynamic_adjustment_odr_and_fifo_watermark(sensor, 0);
    }

    sensor->ref_count--;
    if (sensor->ref_count > 0) {
        goto exit;
    }

    if (sensor->polling_timer) {
        sensor_stop_timer(sensor->polling_timer);
    }

    if ((sensor->tag == TAG_ACCEL) && (gsensor_monitor_timer)) {
        sensor_send_user_event_flag(sensor_event_flag, SENSOR_GSENSOR_MONITOR_TIMER_DISABLE, SENSOR_USER_FLAG_OR);
    }

    if (!sensor->ops->control) {
        ret = IOT_ERR_S_FAILURE;
        goto exit;
    }

    ret = sensor->ops->control(sensor, SENSOR_CTRL_SET_POWER, &arg); /*disable sensor */
    sensor->state = SENSOR_CLOSE;
    //sensor_mfp_config(sensor->info->pin_conf_index, PullFloat);

exit:
#ifdef USE_SENSOR_DEBUG_RECORD
    if (ret) {
        save_sensor_run_record_info(SENSOR_FAIL, sensor);
    }
    else {
        save_sensor_run_record_info(SENSOR_SUCCESS, sensor);
    }
#endif
#ifdef SENSOR_HUB_APP
    sensor_open_i2c_pin_config_func(tag, 0);
#endif

    sensor_is_close = 0;
    sensor_release_mutex(&sensor->mutex);

    return ret;
}

/* 只能在sensor run loop 进程中调用。防止进D2在sensor run loop中设置了sensor_task_state */
static uint32_t sensor_read(SensorDevice *sensor)
{
    uint32_t ret = 0;

    if ((!sensor) || (!sensor->ops->io_read_data)) {
        goto error;
    }
    sensor_take_mutex(&sensor->mutex);
    ret = sensor->ops->io_read_data(sensor);
    if (ret) {
        sensor_release_mutex(&sensor->mutex);
        goto error;
    }
    sensor_release_mutex(&sensor->mutex);

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

/*each sensor device irq handler will invoke it to set flag for sensor_run_loop thread */
void sensor_irq_cb_set_flag(SensorDevice *sensor)
{
    if (!sensor) {
        return;
    }

    sensor_send_user_event_flag(sensor_event_flag, sensor->irq_cb_flag, SENSOR_USER_FLAG_OR);
}

uint8_t get_sensor_task_state(void)
{
    return sensor_task_state | sensor_is_open | sensor_is_close;
}

static void gsensor_monitor_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_send_user_event_flag(sensor_event_flag, SENSOR_GSENSOR_NO_IRQ_FLAG, SENSOR_USER_FLAG_OR);
}

void gsensor_monitor_timer_stop(void)
{
    if (gsensor_monitor_timer) {
        sensor_stop_timer(gsensor_monitor_timer);
    }
}

void gsensor_monitor_timer_start(void)
{
    if (gsensor_monitor_timer == NULL) {
        sensor_create_timer(&gsensor_monitor_timer);
    }

    if (gsensor_monitor_timer != NULL) {
        sensor_start_timer(gsensor_monitor_timer, (void *)gsensor_monitor_timer_callback, NULL, GSENSOR_MONITOR_PERIOD, GSENSOR_MONITOR_PERIOD);
    }
}

/*
   只能在sensor run loop 进程中调用。防止进D2在sensor run loop中设置了sensor_task_state
   sensor_recovery
   qma6001p and da215s
   Attempt to recover from sudden non working scenarios
 */
static int32_t sensor_recovery(SensorDevice *dev)
{
    uint32_t ret = 0;
    uint8_t sensor_on = 0;

    if ((dev) && (dev->state & SENSOR_OPEN) && ((dev->tag == TAG_ACCEL) || (dev->tag == TAG_GYRO))) {

        sensor_take_mutex(&dev->mutex);

        dev->old_timestamp = 0;
        dev->new_timestamp = sensor_get_ms(); /* 这里new_timestamp不能清零，防止在sensor出现异常不来中断retry恢复回来的第一组数据时间戳异常 */
        /* dev->interval_time使用之前sensor正常工作时计算出的interval_time,这里只更新old_timestamp防止因为长时间中断不来出现interval_time计算失真 */
        sensor_i2c_recovery(dev->tag);
        sensor_on = 0;
        ret |= dev->ops->control(dev, SENSOR_CTRL_SET_POWER, &sensor_on);
        sensor_on = 1;
        ret |= dev->ops->control(dev, SENSOR_CTRL_SET_POWER, &sensor_on);
        ret |= dev->ops->control(dev, SENSOR_CTRL_SET_RANGE, NULL);

        gsensor_dynamic_adjustment_odr_and_fifo_watermark(dev, 1);

        sensor_release_mutex(&dev->mutex);

        /* 无论sensor以什么工作模式工作，在sensor recovery时都可以调用sensor_read函数获取数据，获取到的数据发送给sensorhub task */
        ret |= sensor_common_data_read(dev->tag);
    }


    return ret;
}

#if defined(GSENSER_DATA) && defined(CONFIG_HR)
static uint32_t gsensor_irq_count;
static int gsensor_acc_shift = -1;

static int get_power_of_two(uint32_t n)
{
    if (n == 0) {
        return -1;
    }

    if ((n & (n - 1)) != 0) {
        return -1;
    }

    int exponent = 0;

    while (n > 1) {
        n >>= 1;
        exponent++;
    }

    return exponent;
}

//sentive=512, +-16g, 512 * 16 = 2^13, valid bit is 13, add sign = 14, 1G=512, 16G = 8192 = 2^13.
static int convert_gsensor_accuracy_shift_to_standard(SensorDevice *dev, uint32_t standard)
{
    if (gsensor_acc_shift >= 0) {
        return gsensor_acc_shift;
    }

    if (standard == dev->info->senstive) {
        gsensor_acc_shift = 0;
        return gsensor_acc_shift;
    }

    int standard_power = get_power_of_two(standard);
    int sensor_power = get_power_of_two(dev->info->senstive);

    gsensor_acc_shift = standard_power - sensor_power;
    return gsensor_acc_shift;
}
#if 0
static int convert_gsensor_accuracy_shift(SensorDevice *dev)
{
    if (gsensor_acc_shift >= 0) {
        return gsensor_acc_shift;
    }

    //targer:+-1G 8bit
    int one_g_bits, range_power = 0, acc_power = 0;
    int half_range = dev->info->sample_range / 2;
    uint32_t accuracy = (dev->info->senstive * dev->info->sample_range);

    range_power = get_power_of_two(half_range);
    if (range_power < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] half_range %d no meet!", __func__, half_range);
        return -1;
    }

    acc_power = get_power_of_two(accuracy);
    if (acc_power < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] accuracy %d no meet!", __func__, accuracy);
        return -1;
    }

    if (acc_power < 8 || !range_power) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] gsensor accuracy %d half_range %d no meet!", __func__, accuracy, half_range);
        return -1;
    }

    //最高位表示符号位
    //acc_power--;
    one_g_bits = acc_power - range_power;
    gsensor_acc_shift = one_g_bits - 8;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] gsensor range:%d, accuracy:%d, gsensor_acc_shift:%d!", __func__, dev->info->sample_range, accuracy, gsensor_acc_shift);

    return gsensor_acc_shift;
}
#endif
uint32_t get_gsensor_irq_count(void)
{
    return gsensor_irq_count;
}

void set_gsensor_irq_count(uint32_t cnt)
{
    gsensor_irq_count = cnt;
}

static void gsensor_covert_raw_data_for_hr(SensorDevice *dev)
{
    int16_t raw[3];
    int16_t data_for_hr = 0;
    int16_t data_for_hr_x = 0;
    int16_t data_for_hr_y = 0;
    int16_t data_for_hr_z = 0;
    int16_t temp_x, temp_y;
    uint32_t count = 0;
    uint32_t i = 0;
    int shift;

    sensor_take_mutex(&dev->mutex);
    count = dev->data_len;
    if (count == 0) {
        sensor_release_mutex(&dev->mutex);
        return;
    }
    else if (count >= dev->info->hardware_info->fifo_max) {
        count = dev->info->hardware_info->fifo_max;
    }

    struct sensor_dat_point_t data_buf[count];

    memcpy((void *)data_buf, dev->data_buf, sizeof(struct sensor_dat_point_t) * count);
    sensor_release_mutex(&dev->mutex);

    SensorDevice *hr_dev;

    hr_dev = get_current_hr_sensor_device();
    if (hr_dev == NULL) {
        return;
    }

    for (i = 0; i < count; i++) {
        if (data_buf[i].axis == TripleAxisGyroscope) {
            continue;
        }

        if (hr_dev->info->sensor_model == HR_SENSOR_BD1688) {
            raw[0] = (int16_t)(data_buf[i].x);
            raw[1] = (int16_t)(data_buf[i].y);
            raw[2] = (int16_t)(data_buf[i].z);
            data_for_hr = abs(raw[0] << 2) + abs(raw[1] << 2) + abs(raw[2] << 2);
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr, sizeof(data_for_hr));
        }
        else if (hr_dev->info->sensor_model == HR_SENSOR_HX3918) {
            // interval_time value maybe 19, 20, 21, 22...
            if (dev->interval_time < 30) {
                if (i % 2) {
                    continue;
                }
            }

            shift = convert_gsensor_accuracy_shift_to_standard(dev, 4096);
            if (shift > 0) {
                data_for_hr_x = (int16_t)(data_buf[i].x) << shift;
                data_for_hr_y = (int16_t)(data_buf[i].y) << shift;
                data_for_hr_z = (int16_t)(data_buf[i].z) << shift;
            }
            else {
                data_for_hr_x = (int16_t)(data_buf[i].x) >> abs(shift);
                data_for_hr_y = (int16_t)(data_buf[i].y) >> abs(shift);
                data_for_hr_z = (int16_t)(data_buf[i].z) >> abs(shift);
            }

            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_x, sizeof(data_for_hr_x));
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_y, sizeof(data_for_hr_y));
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_z, sizeof(data_for_hr_z));
        }
        else if (hr_dev->info->sensor_model == HR_SENSOR_VC9213) {
            //target +-1G 8bit, 1g = 2^8=256.
            shift = convert_gsensor_accuracy_shift_to_standard(dev, 256);
            temp_x = -data_buf[i].y;
            temp_y = -data_buf[i].x;
            if (shift > 0) {
                data_for_hr_x = (int16_t)(temp_x) << shift;
                data_for_hr_y = (int16_t)(temp_y) << shift;
                data_for_hr_z = (int16_t)(data_buf[i].z) << shift;
            }
            else {
                data_for_hr_x = (int16_t)(temp_x) >> abs(shift);
                data_for_hr_y = (int16_t)(temp_y) >> abs(shift);
                data_for_hr_z = (int16_t)(data_buf[i].z) >> abs(shift);
            }
#if 0
            shift = convert_gsensor_accuracy_shift(dev);
            if (shift < 0) {
                return;
            }
            data_for_hr_x = (int16_t)(data_buf[i].y) >> shift;
            data_for_hr_y = (int16_t)(data_buf[i].x) >> shift;
            data_for_hr_z = (int16_t)(data_buf[i].z) >> shift;
#endif
#if 0
            if (sensor_get_ui_rotate_degree_value() == UI_ROTATE_0) {    //left
                data_for_hr_x = 0 - ((int16_t)(data_buf[i].y) >> shift);
                data_for_hr_y = 0 - ((int16_t)(data_buf[i].x) >> shift);
                data_for_hr_z = (int16_t)(data_buf[i].z) >> shift;
            }
            else if (sensor_get_ui_rotate_degree_value() == UI_ROTATE_180) {    //right
                data_for_hr_x = 0 - ((int16_t)(data_buf[i].y) >> shift);
                data_for_hr_y = (int16_t)(data_buf[i].x) >> shift;
                data_for_hr_z = (int16_t)(data_buf[i].z) >> shift;
            }
#endif
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_x, sizeof(data_for_hr_x));
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_y, sizeof(data_for_hr_y));
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_z, sizeof(data_for_hr_z));
        }
        else if (hr_dev->info->sensor_model == HR_SENSOR_PAH8151HU) {
            data_for_hr_x = (int16_t)(data_buf[i].x);
            data_for_hr_y = (int16_t)(data_buf[i].y);
            data_for_hr_z = (int16_t)(data_buf[i].z);

            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_x, sizeof(data_for_hr_x));
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_y, sizeof(data_for_hr_y));
            add_gsensor_data_to_hr_ring_buf((char *)&data_for_hr_z, sizeof(data_for_hr_z));
        }
    }
}
#endif

static void gsensor_no_irq_recovery(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[sensor] enter gsensor monitor timer callback\n");

    gsensor = get_sensor_device(TAG_ACCEL);

#ifdef USE_SENSOR_DEBUG_RECORD
    save_sensor_run_record_info(SENSOR_RECOVEY, gsensor);
#endif

    if (sensor_recovery(gsensor)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "retry sensor recovery gsensor failed");
    }

#ifdef SENSOR_HUB_APP
    gyro_sensor = get_sensor_device(TAG_GYRO);
    if (sensor_recovery(gyro_sensor)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "retry sensor recovery gyro failed");
    }
#endif
}

int sensor_is_open_or_close(SensorDevice *dev)
{
    return (dev && (dev->state & SENSOR_OPEN)) ? 1 : 0;
}

static int sensor_reset(SensorTag tag)
{
    uint8_t arg = 0;
    int ret = IOT_ERR_S_FAILURE;

    SensorDevice *dev = get_sensor_device(tag);

    if (!dev) {
        return ret;
    }

    if (dev->state == SENSOR_CLOSE) {
        return IOT_ERR_S_SUCCESS;
    }

    sensor_take_mutex(&dev->mutex);

    /* 关闭和重新打开一次sensor对sensor做一次reset */
    ret = dev->ops->control(dev, SENSOR_CTRL_SET_POWER, &arg);
    arg = 1;
    ret = dev->ops->control(dev, SENSOR_CTRL_SET_POWER, &arg);

    if ((dev->tag == TAG_BAROMETER) || (dev->tag == TAG_TEMPERATURE)) {
        ret |= dev->ops->control(dev, SENSOR_CTRL_SET_MODE, NULL);
        ret |= dev->ops->control(dev, SENSOR_CTRL_SET_ODR, NULL);
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, sensor %d reset failed!", __func__, dev->tag);
        dev->state |= SENSOR_FAIL;
    }
    sensor_release_mutex(&dev->mutex);

    return ret;
}

static int sensor_common_data_read(SensorTag tag)
{
    int ret = IOT_ERR_S_FAILURE;
    SensorDevice *dev = get_sensor_device(tag);

    if (dev) {
        ret = sensor_read(dev);
        if (!ret) {
            sensor_send_event_to_sensorhub(dev);
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, sensor %d read failed!", __func__, tag);
        }
    }

    return ret;
}

void gsensor_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_ACCEL);
}

#if defined(USE_LSM6DSO_ORIENTATION) && defined(LSM6DSO_ORIENTATION_EVENT_MAP_INT2)
void gsensor_orientation_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_ORIENTATION);
}
#endif

void msensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_MAG);
}

void als_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_ALS);
}

void baro_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_BAROMETER);
}

void ps_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_PS);
}

void temperature_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_TEMPERATURE);
}

void uv_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_UV);
}

void _3in1_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_3IN1);
}

#ifdef SENSOR_HUB_APP
void hr_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    SensorDevice *dev = get_current_hr_sensor_device();
    if (dev) {
        sensor_common_irq_handler(dev->tag);
    }
}
#endif

#ifdef USE_VAD_SENSOR
void vad_sensor_bhp_irq_handler(void *arg)
{
    (void)arg;
    sensor_common_irq_handler(TAG_VAD);
}
#endif

static void set_new_timestamp_for_sensor_device(SensorDevice *dev)
{
    if (!dev) {
       return;
    }
    dev->new_timestamp = event_flag_timestamp;
}

#ifdef SENSOR_HUB_APP
static void *sensor_run_loop_thread(void *param)
#else
static void sensor_run_loop_thread(void *param)
#endif
{
    (void)param;
    int ret = 0;
    uint32_t flag = 0;
    SensorDevice *dev = NULL;

    while (!sensor_task_id) {
        sensor_delay_ms(25);
    }

    sensor_user_event_flag_clear(sensor_event_flag, SENSOR_ALL_FLAG);

    while (1) {
        sensor_task_state = 0;
#ifdef USE_CRANEW_SPORT
        mcu_sys_lock_release(MCU_SYS_LOCK_USER_SENSOR);
#endif

        flag = sensor_wait_user_event_flag(sensor_event_flag, SENSOR_ALL_FLAG, SENSOR_USER_FLAG_OR_CLEAR, SENSOR_USER_FLAG_WAIT_FOREVER);

        sensor_task_state = 1;
        event_flag_timestamp = sensor_get_ms();

#ifdef USE_SENSOR_DEBUG_RECORD
        last_time_sensor_r_task = get_today_current_sec_timestamps();
#endif

        if (get_shuting_down_flag()) {
            break;
        }

        if (flag & SENSOR_GSENSOR_MONITOR_TIMER_ENABLE) {
            gsensor_monitor_timer_start();
        }

        if (flag & SENSOR_GSENSOR_MONITOR_TIMER_DISABLE) {
            gsensor_monitor_timer_stop();
        }

        if (flag & SENSOR_GSENSOR_NO_IRQ_FLAG) {/* no irq come mean gsensor is not working and need to recovery gsensor */
            gsensor_no_irq_recovery();
        }

        if (flag & SENSOR_GSENSOR_IRQ_FLAG) {

#ifdef USE_LSM6DSO_WAKEUP
            dev = get_sensor_device(TAG_WAKEUP);
            set_new_timestamp_for_sensor_device(dev);
            if (sensor_is_open_or_close(dev)) {
                sensor_common_data_read(TAG_WAKEUP);
            }
#endif

#ifdef LSM6DSO_ORIENTATION_EVENT_MAP_INT1
            dev = get_sensor_device(TAG_ORIENTATION);
            set_new_timestamp_for_sensor_device(dev);
            if (sensor_is_open_or_close(dev)) {
                sensor_common_data_read(TAG_ORIENTATION);
            }
#endif
            dev = get_sensor_device(TAG_ACCEL);
            set_new_timestamp_for_sensor_device(dev);
            if (sensor_is_open_or_close(dev)) {
                gsensor_monitor_timer_stop();

                if (!sensor_common_data_read(TAG_ACCEL)) {
/*
 * 运动心率和血氧为了准确，需要得到同步的acc数据，所以心率sensor只有心率和血氧，放弃了中断模式，改用了polling查询模式。
 * 使用gcc的中断，控制心率的读取心率和血氧数据的周期。
 * 因为acc的周期目前有400ms，600ms，1200ms几种周期，
 * 心率采集数据800ms~1200ms都可以，所以
 * 如果ACC是400ms，就400*2ms为心率周期，
 * 如果ACC是600ms，就600*2ms为心率周期，
 * 如果ACC是1200ms，就1200ms为心率周期
 */
#if defined(GSENSER_DATA) && defined(CONFIG_HR)
                    if (get_start_gsensor_data_to_hr_sensor_flag()) {
                        gsensor_covert_raw_data_for_hr(dev);
                        gsensor_irq_count++;
                        if ((hr_need_sync_acc_data()) && ( \
                                (get_current_hr_sensor_device()->info->odr > SENSOR_SAMPLING_FREQUENCY_100HZ) || \
                                (get_gsensor_irq_period() > GSENSOR_FIFO_IRQ_PERIOD_THRESHOLD_FOR_HR) || \
                                ((gsensor_irq_count - 1) % 2 == 0))) {
                            get_current_hr_sensor_device()->new_timestamp = dev->new_timestamp / 1000000;
                            sensor_common_data_read(get_current_hr_sensor_device()->tag);
                        }
                    }
#endif
                }
                else {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, accel sensor read error!", __func__);
                }

                gsensor_monitor_timer_start();
            }
#ifndef A_G_DATA_ALTERNATING_INPUT
            dev = get_sensor_device(TAG_GYRO);
            set_new_timestamp_for_sensor_device(dev);
            if (sensor_is_open_or_close(dev)) {
                sensor_common_data_read(TAG_GYRO);
            }
#endif
            dev = get_sensor_device(TAG_STEP);
            set_new_timestamp_for_sensor_device(dev);
            if (sensor_is_open_or_close(dev)) {
                sensor_common_data_read(TAG_STEP);
            }
        }

#if defined(USE_LSM6DSO_ORIENTATION) && defined(LSM6DSO_ORIENTATION_EVENT_MAP_INT2)
        if (flag & SENSOR_GSENSOR_ORIENTATION_IRQ_FLAG) {
            dev = get_sensor_device(TAG_ORIENTATION);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_ORIENTATION);
        }
#endif

        if (flag & SENSOR_MSENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_MAG);
            set_new_timestamp_for_sensor_device(dev);
            ret = sensor_common_data_read(TAG_MAG);
            if (ret) {
                sensor_reset(TAG_MAG);
            }
        }

        if (flag & SENSOR_ALS_SENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_ALS);
            set_new_timestamp_for_sensor_device(dev);
            ret = sensor_common_data_read(TAG_ALS);
            if (ret) {
                sensor_reset(TAG_ALS);
            }
        }

        if (flag & SENSOR_BARO_SENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_BAROMETER);
            set_new_timestamp_for_sensor_device(dev);
            ret = sensor_common_data_read(TAG_BAROMETER);
            if (ret) {
                sensor_reset(TAG_BAROMETER);
            }
        }

        if (flag & SENSOR_PS_SENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_PS);
            set_new_timestamp_for_sensor_device(dev);
            ret = sensor_common_data_read(TAG_PS);
            if (ret) {
                sensor_reset(TAG_PS);
            }
        }

        if (flag & SENSOR_TEMPERATURE_SENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_TEMPERATURE);
            set_new_timestamp_for_sensor_device(dev);
            ret = sensor_common_data_read(TAG_TEMPERATURE);
            if (ret) {
                sensor_reset(TAG_TEMPERATURE);
            }
        }

        if (flag & SENSOR_UV_SENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_UV);
            set_new_timestamp_for_sensor_device(dev);
            ret = sensor_common_data_read(TAG_UV);
            if (ret) {
                sensor_reset(TAG_UV);
            }
        }

#ifdef USE_VAD_SENSOR
        if (flag & SENSOR_VAD_SENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_VAD);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_VAD);
        }
#endif

#ifdef USE_PPG_ACCEL
        if (flag & SENSOR_PPG_ACCEL_SENSOR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_PPG_ACCEL);
            set_new_timestamp_for_sensor_device(dev);
            /* Retrieve accelerometer data without sending it to the sensorhub task */
            if (dev) {
                ret = sensor_read(dev);
                if (ret) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, sensor %d read failed!", __func__, dev->tag);
                }
            }
        }
#endif
        if (flag & SENSOR_HR_SENSOR_HRD_IRQ_FLAG) {
            dev = get_sensor_device(TAG_HEART);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_HEART);
        }
        else if (flag & SENSOR_HR_SENSOR_SPO2_IRQ_FLAG) {
            dev = get_sensor_device(TAG_SPO2);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_SPO2);
        }
        else if (flag & SENSOR_HR_SENSOR_RRI_IRQ_FLAG) {
            dev = get_sensor_device(TAG_RRI);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_RRI);
        }
        else if (flag & SENSOR_HR_SENSOR_OFFBODY_IRQ_FLAG) {
            dev = get_sensor_device(TAG_OFFBODY);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_OFFBODY);
        }
        else if (flag & SENSOR_HR_SENSOR_PRESSURE_IRQ_FLAG) {
            dev = get_sensor_device(TAG_PRESSURE);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_PRESSURE);
        }
        else if (flag & SENSOR_HR_SENSOR_HRV_IRQ_FLAG) {
            dev = get_sensor_device(TAG_HRV);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_HRV);
        }
        else if (flag & SENSOR_HR_SENSOR_GLU_IRQ_FLAG) {
            dev = get_sensor_device(TAG_GLU);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_GLU);
        }
        else if (flag & SENSOR_HR_SENSOR_BP_IRQ_FLAG) {
            dev = get_sensor_device(TAG_BP);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_BP);
        }
        else if (flag & SENSOR_HR_SENSOR_RR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_RR);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_RR);
        }
        else if (flag & SENSOR_HR_SENSOR_LEAK_IRQ_FLAG) {
            dev = get_sensor_device(TAG_HR_LEAK);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_HR_LEAK);
        }
        else if (flag & SENSOR_HR_SENSOR_IR_IRQ_FLAG) {
            dev = get_sensor_device(TAG_HR_IR);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_HR_IR);
        }
        else if (flag & SENSOR_HR_SENSOR_BIO_IRQ_FLAG) {
            dev = get_sensor_device(TAG_HR_BIO);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_HR_BIO);
        }
        else if (flag & SENSOR_HR_SENSOR_COMBINE_IRQ_FLAG) {
            dev = get_sensor_device(TAG_COMBINE);
            set_new_timestamp_for_sensor_device(dev);
            sensor_common_data_read(TAG_COMBINE);
        }
#ifdef USE_CRANEW_SPORT
        mcu_sys_lock_request(MCU_SYS_LOCK_USER_SENSOR);
#endif
    }

#ifdef SENSOR_HUB_APP
    return NULL;
#endif
}

#ifndef SENSOR_HUB_APP
/*
 * 1. algo有默认的参数;
 * 2. 如果algo默认参数还是需要调整作为所有sensor适用的，配置在algo_init_for_all_sensors;
 * 3. 如果gsensor根据不同sensor调试后，需要改参数，sensor_int在sensor_open完成probe后，调用每个sensor驱动里的algo_init_for_sensor里改配置.
 */
static void algo_init_for_all_sensors(void)
{
    sensor_algo_set_log_level(ALGO_LOG_LEVEL_OFF);
}
#endif

/*
 * sensor_i2c_dev_all_init() 整个系统生命周期只能调用一次
 */
void sensor_i2c_dev_all_init(void)
{
#if defined SENSOR_HUB_APP
    /* i2c pin 上下电初始化必须先跑。函数没有i2c的锁保护。所以只能初始化执行一次 */
    //sensor_i2c_pin_init();

    /* sasos初始化i2c的，新建立锁保护。也只能初始化执行一次， i2c恢复请使用sensor_i2c_recovery */
    /* move callback in sasos as default, 如果sasos里的函数后期调试中有需要改的，可以外部修改callback debug. sensor_i2c0_pin_reset */
    sensor_i2c_init(SYS_I2C0, NULL, NULL);
    sensor_i2c_init(SYS_I2C1, NULL, NULL);
    sensor_i2c_init(SYS_I2C2, NULL, NULL);
    sensor_i2c_init(SYS_I2C3, NULL, NULL);

#elif defined USE_CRANEW_SPORT
    sensor_i2c_init(HS0_I2C);
    sensor_i2c_init(HS3_I2C);
    sensor_i2c_init(HS5_I2C);
    sensor_i2c_init(HS2_I2C);
#elif defined CUSTOM_PRODUCT_ASR3607_3GELEC
    if (is_asr3607_3gelec_v1r1()) {
        sensor_i2c_init(I2C_MASTER_CI2C0);
    }
    else {
        sensor_i2c_init(I2C_MASTER_CI2C0);
        sensor_i2c_init(I2C_MASTER_CI2C3);
    }
#else
    sensor_i2c_init(I2C_MASTER_CI2C0);
    sensor_i2c_init(I2C_MASTER_CI2C3);
#endif
}

int32_t sensor_run_loop_init(void)
{
    memset(low_power_test_info, 0x0, sizeof(low_power_test_info));
    for (uint32_t i = 0; i < SENSOR_TAG_MAX; i++) {
        low_power_test_info[i].sensor_tag = i;
        low_power_test_info[i].on = 1;
    }

    sensor_init_mutex_create();

    sensor_event_flag = sensor_create_user_event_flag();
    if (sensor_event_flag == SENSOR_INVALID_EVENT_ID) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor run loop create event flag failed");
        return IOT_ERR_S_FAILURE;
    }

#ifdef SENSOR_HUB_APP

#ifdef CONFIG_GSENSOR_USE_SPI
    /* watchone evb使用ssp1，未与其他shub_i2c引脚复用 */
    sensor_spi_cs_config(TAG_ACCEL);
    sensor_spi_init(gsensor_spi_info_get());
#endif

    /* 整个系统生命周期只能调用一次 */
    sensor_i2c_dev_all_init();

    //libsensoralg_init_for_all_sensors();
    /*
     * gsensor fifo 中断模式
     * 心率，磁力计，气压计，温度计等其他的sensor， ui需要查询的时候订阅，并采用ui给perieod polling模式
     * 但中断也可以使能，如果订阅了某个边界监听，超过某个边界值，底层还是可以中断上报到cm55. 这个按后期ui是否有需求再增加支持。
     * 所有的sensor的中断脚无论软件上是否使用都应该配置为输入模式，防止AP侧默认的gpio为输出高电平对sensor的中断脚行程电势差，造成sensor工作异常
     */
#ifdef CONFIG_ACC
    sasos_bhp_event_init(&gsensor_bhp_event, EVENT_PRIO_MEDIUM, gsensor_irq_handler, NULL);
    sasos_gpio_init_int(AG_SENSOR_GPIO_INT1, GPIO_IN_PU, GPIO_RISING, sasos_bhp_event_isr_cb, &gsensor_bhp_event);
#if defined(USE_LSM6DSO_ORIENTATION) && defined(LSM6DSO_ORIENTATION_EVENT_MAP_INT2)
    sasos_bhp_event_init(&gsensor_orientation_bhp_event, EVENT_PRIO_MEDIUM, gsensor_orientation_irq_handler, NULL);
    sasos_gpio_init_int(AG_SENSOR_GPIO_INT2, GPIO_IN_PU, GPIO_RISING, sasos_bhp_event_isr_cb, &gsensor_orientation_bhp_event);
#endif
#endif

#ifdef CONFIG_HR
    sasos_bhp_event_init(&hr_sensor_bhp_event, EVENT_PRIO_MEDIUM, hr_sensor_bhp_irq_handler, NULL);
    sasos_gpio_init_int(HR_SENSOR_GPIO_INT1, GPIO_IN_PU, GPIO_RISING, sasos_bhp_event_isr_cb, &hr_sensor_bhp_event);
#endif

#ifdef CONFIG_MSENSOR
    sasos_bhp_event_init(&mag_sensor_bhp_event, EVENT_PRIO_MEDIUM, msensor_bhp_irq_handler, NULL);
#endif

#ifdef CONFIG_BARO
    sasos_bhp_event_init(&baro_sensor_bhp_event, EVENT_PRIO_MEDIUM, baro_sensor_bhp_irq_handler, NULL);
    /* 气压计lps22hhtr使用了fifo中断，msp110没有中断引脚  */
    sasos_gpio_init_int(BARO_SENSOR_GPIO_INT1, GPIO_IN_PU, GPIO_RISING, sasos_bhp_event_isr_cb, &baro_sensor_bhp_event);
    //sasos_gpio_init(BARO_SENSOR_GPIO_INT1, GPIO_IN_PU);
#endif

#ifdef CONFIG_TEMP
    sasos_bhp_event_init(&temp_sensor_bhp_event, EVENT_PRIO_MEDIUM, temperature_sensor_bhp_irq_handler, NULL);
#endif

#ifdef CONFIG_ALS
    sasos_bhp_event_init(&als_sensor_bhp_event, EVENT_PRIO_MEDIUM, als_sensor_bhp_irq_handler, NULL);
#ifndef ALS_SENSOR_INT_UNCONNECT_ON_SHUB_CHIP
    /* 光感暂时没有使用到中断为避免异常情况发生，shub侧关闭gpio中断配置，仅将gpio配置为输入引脚 */
    //sasos_gpio_init_int(ALS_SNESOR_GPIO_INT1, GPIO_IN_PU, GPIO_RISING, sasos_bhp_event_isr_cb, &als_sensor_bhp_event);
    sasos_gpio_init(ALS_SNESOR_GPIO_INT1, GPIO_IN_PU);
#endif
#endif

#ifdef CONFIG_PSENSOR
    sasos_bhp_event_init(&ps_sensor_bhp_event, EVENT_PRIO_MEDIUM, ps_sensor_bhp_irq_handler, NULL);
#endif

#ifdef CONFIG_UV
    sasos_bhp_event_init(&uv_sensor_bhp_event, EVENT_PRIO_MEDIUM, uv_sensor_bhp_irq_handler, NULL);
#ifndef UV_SENSOR_INT_UNCONNECT_ON_SHUB_CHIP
    /* uv传感器暂时没有使用到中断为避免异常情况发生，shub侧关闭gpio中断配置，仅将gpio配置为输入引脚 */
    //sasos_gpio_init_int(UV_SENSOR_GPIO_INT1, GPIO_IN_PU, GPIO_RISING, sasos_bhp_event_isr_cb, &uv_sensor_bhp_event);
    sasos_gpio_init(UV_SENSOR_GPIO_INT1, GPIO_IN_PU);
#endif
#endif

#ifdef CONFIG_3IN1
    sasos_bhp_event_init(&_3in1_sensor_bhp_event, EVENT_PRIO_MEDIUM, _3in1_sensor_bhp_irq_handler, NULL);
#ifndef _3IN1_SENSOR_UNCONNECT_ON_SHUB_CHIP
    /* 3in1传感器暂时没有使用到中断为避免异常情况发生，shub侧关闭gpio中断配置，仅将gpio配置为输入引脚 */
    //sasos_gpio_init_int(_3IN1_SENSOR_GPIO_INT1, GPIO_IN_PU, GPIO_RISING, sasos_bhp_event_isr_cb, &_3in1_sensor_bhp_event);
    sasos_gpio_init(_3IN1_SENSOR_GPIO_INT1, GPIO_IN_PU);
#endif
#endif

#ifdef USE_VAD_SENSOR
    sasos_bhp_event_init(&vad_sensor_bhp_event, EVENT_PRIO_MEDIUM, vad_sensor_bhp_irq_handler, NULL);
    sasos_gpio_init_int(VAD_SENSOR_GPIO_INT, GPIO_IN_PU, GPIO_FALLING, sasos_bhp_event_isr_cb, &vad_sensor_bhp_event);
#endif

    sensor_task_id = sasos_thread_create(sensor_task_stack, SENSOR_RUN_LOOP_TASK_STACK_SIZE, SENSOR_RUN_LOOP_TASK_PRIORITY, THREAD_CREATE_STACKTEST, sensor_run_loop_thread, NULL, "sensor_run_loop");
    if (sensor_task_id < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor run loop create task failed!");
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor run loop create task success!, pid = %d\n", sensor_task_id);
    }
#else
    algo_init_for_all_sensors();

    sensor_task_id = uos_create_task(sensor_run_loop_thread, NULL, 0, SENSOR_RUN_LOOP_TASK_STACK_SIZE, SENSOR_RUN_LOOP_TASK_PRIORITY, "sensor_run_loop");
    if (sensor_task_id == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor run loop create self task failed");
        return IOT_ERR_S_FAILURE;
    }
#endif

    return IOT_ERR_SUCCESS;
}
