
#include "sensor_twotap_detection_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "twotap_detection_algo_api.h"
#endif

#include "sensorhub_interface.h"
#include "asr_subsampler.h"
#ifdef SAVE_DATASET
#include "component/include/circular_dataset.h"
#endif

#ifdef CONFIG_ALG_TWOTAP_DETECTION_EPICAIGO

#include "../include/asr_platfrom.h"

#define TWOTAP_BUF_SIZE_MAX    64   /* 最多缓存两组数组 */
#define ALGO_BUF_SIZE (1024 * 25)
#define ALGO_SAMPLE_RATE (25)       // 算法输入数据要求采样率25hz

static char twotap_buf[TWOTAP_BUF_SIZE_MAX];
static tsrb_t twotap_rb;
static struct sensor_dat_point_t twotap_data;
static SensorDevice *local_dev;
static ww_pinch_context_t *ctx;
static Subsampler subsampler_fall;

//extern void asr_printf(const char *fmt, ...);
static void sensor_algo_twotap_detection_callback(GESTURE_Re ReGESTURE)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;

    twotap_data.axis = SingleAxisSensorEvent;
    twotap_data.idata = (int32_t)ReGESTURE.Gesture_class;
    //epi的twotap algo不需要timestamp，固定认为需要保持采样值是25Hz， 如果是抬腕亮屏提升了50Hz，走进算法前必要降采样到25Hz

    /* 捏指算法是ui控制，进入需要的app， 比如秒表时订阅，退出app时release， 所以process不需要加条件控制了， algo如果返回false，不要打醒mcu */
    if (!twotap_data.idata || !sensorhub_get_lcd_status()) {
        return;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "this_is_epi_twotap : %d\n ",   twotap_data.idata);

#ifdef SAVE_DATASET
    if (twotap_data.idata && get_sensortype_allow_to_save_or_not((uint32_t)AsrDoubleTap)) {
        set_sensortype_trigger_a_save(AsrDoubleTap);
        if (judge_save_buf_condition(DOUBLETAP_AG_DATA, CIRCULAR_DATASET_OPMODE_FULL_COVER)) {
            save_dataset_buf_and_change_mode(DOUBLETAP_AG_DATA, AsrDoubleTap, pmic_rtc_get_utc_sec());
        }
    }
#endif

    local_dev = get_sensor_device(TAG_ACCEL);
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrDoubleTap == node->type) {
            item = get_sensor_item(AsrDoubleTap);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&twotap_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
}

void sensor_algo_twotap_detection_init_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    if (ctx) {
        return;
    }
    sensor_data_subsampler_init(&subsampler_fall, ALGO_SAMPLE_RATE);
    ctx = malloc(sizeof(ww_pinch_context_t));
    if (!ctx) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() ctx malloc failed!\n", __func__);
        return;
    }
    ctx->algo_buf_ptr = malloc(ALGO_BUF_SIZE);
    if (!ctx->algo_buf_ptr) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() ctx->algo_buf_ptr malloc failed!\n", __func__);
        return;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() ctx->algo_buf_ptr:%p\n", __func__, ctx->algo_buf_ptr);

    ctx->algo_buf_size = ALGO_BUF_SIZE;
    int ret = cnn_init(ctx);//algorithm initial
    if (ret != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "cnn_init failed\n");
        return;
    }
}

void sensor_algo_twotap_detection_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&twotap_rb, &(twotap_buf[0]), TWOTAP_BUF_SIZE_MAX);
    item->rb = &twotap_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_twotap_detection_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    sensor_data_subsampler_reset(&subsampler_fall);
    memset(&subsampler_fall, 0, sizeof(subsampler_fall));
    if (ctx && ctx->algo_buf_ptr) {
        free(ctx->algo_buf_ptr);
        ctx->algo_buf_ptr = NULL;
    }
    if (ctx) {
        free(ctx);
        ctx = NULL;
    }
}

/* 捏指算法是ui控制，进入需要的app， 比如秒表时订阅，退出app时release， 所以process不需要加条件控制了， algo是每次计算结果都会callback */
void sensor_algo_twotap_detection_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;

    if (ctx == NULL || ctx->algo_buf_ptr == NULL || data == NULL) {
        return;
    }

    sensor_data_t *sensordataf = (sensor_data_t *)data;

    /* 息屏不计算了， twotap是抬腕亮屏以后，才可以亮屏使用的 */
    if (!sensorhub_get_lcd_status()) {
        return;
    }

    if (sensordataf->type == SENSOR_TYPE_ACCELEROMETER && sensor_data_subsampler_pick_or_not(&subsampler_fall, sensordataf->timestamp)) {
        float rawdata[3];
        rawdata[0] = sensordataf->x;
        rawdata[1] = sensordataf->y;
        rawdata[2] = sensordataf->z;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() %f %f %f\n", __func__, rawdata[0], rawdata[1], rawdata[2]);
        Gesture_Register_Callback(ctx, sensor_algo_twotap_detection_callback); //callback
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() ctx->algo_buf_ptr:%p\n", __func__, ctx->algo_buf_ptr);
        cnn_inference(ctx, rawdata);
    }
}
#endif
