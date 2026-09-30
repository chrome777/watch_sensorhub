
#include "sensor_twotap_detection_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "twotap_detection_algo_api.h"
#endif
#include "sensorhub_interface.h"

#ifdef SAVE_DATASET
#include "component/include/circular_dataset.h"
#endif

#ifdef CONFIG_ALG_TWOTAP_DETECTION

#define TWOTAP_BUF_SIZE_MAX    64 /* 最多缓存两组数组 */
#define ALGO_FAST_TEST 0

static char twotap_buf[TWOTAP_BUF_SIZE_MAX];
static tsrb_t twotap_rb;
static struct sensor_dat_point_t twotap_data;
static SensorDevice *local_dev;
twotap_detection_algo_context_t twotap_detection_algo_context;

//extern void asr_printf(const char *fmt, ...);

static void sensor_algo_twotap_detection_callback(bool flag)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;

    twotap_data.axis = SingleAxisSensorEvent;
    twotap_data.idata = (int32_t)flag;

    /* 捏指算法是ui控制，进入需要的app， 比如秒表时订阅，退出app时release， 所以process不需要加条件控制了， algo如果返回false，不要打醒mcu */
    if (!twotap_data.idata || !sensorhub_get_lcd_status()) {
        return;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "this_is_asr_twotap : %d\n ", flag);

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

    twotap_detection_algo_context.context.log_print = printf;
    twotap_detection_algo_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    sensor_algo_twotap_detection_context_set_default_value(&twotap_detection_algo_context);
    twotap_detection_algo_context.operation_cache = malloc(sensor_algo_twotap_detection_get_operation_cache_size(&twotap_detection_algo_context));

    sensor_algo_twotap_detection_init(&twotap_detection_algo_context);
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
    if (twotap_detection_algo_context.operation_cache) {
        free(twotap_detection_algo_context.operation_cache);
    }
    memset(&twotap_detection_algo_context, 0, sizeof(twotap_detection_algo_context));
}

/* 捏指算法是ui控制，进入需要的app， 比如秒表时订阅，退出app时release， 所以process不需要加条件控制了， algo是每次计算结果都会callback */
void sensor_algo_twotap_detection_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;

    /* 息屏不计算了， twotap是抬腕亮屏以后，才可以亮屏使用的 */
    if (!sensorhub_get_lcd_status()) {
        return;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() line %d\n", __func__, __LINE__);
    sensor_algo_twotap_detection_process(&twotap_detection_algo_context, data, sensor_algo_twotap_detection_callback);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s() line %d\n", __func__, __LINE__);
}
#endif
