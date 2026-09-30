#include "sensor_fall_detection_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "fall_detection_algo_api.h"
#endif

#include "sensorhub_interface.h"
#include "asr_subsampler.h"

#ifdef CONFIG_ALG_FALL_DETECTION_EPICAIGO

#include "../include/asr_porting.h"

#define FALL_BUF_SIZE_MAX    64   /* 最多缓存两组数组 */
#define ALGO_BUF_SIZE (1024 * 25)
#define ALGO_ACCEL_SAMPLE_RATE (50)       // 算法输入数据要求accel采样率50hz
//#define ALGO_BARO_SAMPLE_RATE (7)       // 算法输入数据要求baro采样率7hz

static char fall_buf[FALL_BUF_SIZE_MAX];
static tsrb_t fall_rb;
static struct sensor_dat_point_t fall_data;
static SensorDevice *local_dev;
static EpiFallDetContext *ctx;
static Subsampler subsampler_accel;
//static Subsampler subsampler_baro;

static void sensor_algo_fall_detection_callback(FALL_Re ReFALL)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;

    fall_data.axis = SingleAxisSensorEvent;
    fall_data.idata = (int32_t)ReFALL.fall_class;
    uint32_t utc_time = pmic_rtc_get_utc_sec();
    fall_data.utc_time = (uint64_t)utc_time;

    /* algo如果返回false，不要打醒mcu */
    if (!fall_data.idata) {
        return;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "this_is_epi_fall_detect : %u\n ", ReFALL.fall_class);

#ifdef SAVE_DATASET
    if (get_sensortype_allow_to_save_or_not((uint32_t)AsrFallDetect) == OPEN_TYPE) {
        trigger_save_fall_detection_sensor_data(utc_time);
    }
#endif

    local_dev = get_sensor_device(TAG_ACCEL);
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrFallDetect == node->type) {
            item = get_sensor_item(AsrFallDetect);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&fall_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
}

void sensor_algo_fall_detection_init_api(SensorType type)
{
    (void)type;
    (void)type;
    if (ctx) return;
    sensor_data_subsampler_init(&subsampler_accel, ALGO_ACCEL_SAMPLE_RATE);
    //sensor_data_subsampler_init(&subsampler_baro, ALGO_BARO_SAMPLE_RATE);
    ctx = (EpiFallDetContext *)malloc(sizeof(EpiFallDetContext));
    if (!ctx) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() ctx malloc failed!\n", __func__);
        return;
    }

    fall_cnn_init(ctx);//algorithm initial

    Fall_Register_Callback(ctx, sensor_algo_fall_detection_callback);//call back
}

void sensor_algo_fall_detection_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&fall_rb, &(fall_buf[0]), FALL_BUF_SIZE_MAX);
    item->rb = &fall_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_fall_detection_cleanup_api(SensorType type)
{
    (void)type;
    sensor_data_subsampler_reset(&subsampler_accel);
    memset(&subsampler_accel, 0, sizeof(subsampler_accel));
    //sensor_data_subsampler_reset(&subsampler_baro);
    //memset(&subsampler_baro, 0, sizeof(subsampler_baro));

    fall_cnn_cleanup(ctx);
    if (ctx) {
        free(ctx);
        ctx = NULL;
    }
}

void sensor_algo_fall_detection_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;

    if (ctx == NULL || data == NULL) {
        return;
    }

    SensorData input_data;
    memset(&input_data, 0, sizeof(SensorData));
    sensor_data_t *sensordataf = (sensor_data_t *)data;

    if (sensordataf->type == SENSOR_TYPE_ACCELEROMETER && sensor_data_subsampler_pick_or_not(&subsampler_accel, sensordataf->timestamp)) {
        input_data.type = 1;
        input_data.timestamp = sensordataf->timestamp;  //算法库要求输入ns
        input_data.x = sensordataf->x;                  //算法库要求输入m/s2
        input_data.y = sensordataf->y;
        input_data.z = sensordataf->z;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() %d %llu %f %f %f\n", __func__, input_data.type, input_data.timestamp, input_data.x, input_data.y, input_data.z);
        fall_cnn_inference(ctx, &input_data);
    }
    /*
    if (sensordataf->type == SENSOR_TYPE_BAROMETER && sensor_data_subsampler_pick_or_not(&subsampler_baro, sensordataf->timestamp)) {
        input_data.type = 6;
        input_data.timestamp = sensordataf->timestamp;
        input_data.x = sensordataf->x;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() %d %lu %f\n", __func__, input_data.type, input_data.timestamp, input_data.x);
        cnn_inference(ctx, &input_data);
    }
    */
}

//当前epi跌倒检测算法不需要订阅气压计
uint32_t sensor_algo_fall_detection_need_barometer(void)
{
    return 0;
}
#endif
