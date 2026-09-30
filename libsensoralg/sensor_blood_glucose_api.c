#include "sensor_blood_glucose_api.h"
#include "libsensoralg_rom.h"
#include "sensorhub_task.h"
#include "../sensor_drv/hr_sensor/hr_sensor_list.h"
#ifdef USE_CONFIG_24H_MONITOR
#include "blood_glucose.h"
#endif


#ifdef USE_BG_ALGO

#define BLOOD_GLUCOSE_BUF_SIZE_MAX    64

static char blood_glucose_buf[BLOOD_GLUCOSE_BUF_SIZE_MAX];
static tsrb_t blood_glucose_rb;
static struct sensor_dat_point_t blood_glucose_data;
static SensorDevice *local_dev = NULL;
static int frame_index = 0;
static blood_glucose_algo_context_t blood_glucose_algo_context;

static void sensor_algo_blood_glucose_callback(float res)
{
    Sensor_Request_Info *node = NULL;
    Sensor_Item *item = NULL;
    item = get_sensor_item(AsrPpgBg);

    blood_glucose_data.axis = TripleAxisSensorEvent;
    blood_glucose_data.x = res;
    blood_glucose_data.timestamp = pmic_rtc_get_utc_sec();

    frame_index = 0;

    local_dev = get_sensor_device(TAG_GLU);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "blood_glucose is:%f\n", res);

    sensor_take_mutex(&item->mutex);
    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        sensor_release_mutex(&item->mutex);
        return;
    }

    SENSOR_LL_READ(item->subscribe_cb_list, node) {
#if defined(USE_BG_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_GLUCOSE)
        if (AsrPpgBg == node->type) {
            wt_update_blood_glucose_val(AsrPpgBg, &blood_glucose_data, 1);
            wt_send_oneday_sensor_data(TAG_GLU);
        }
#endif
    }
    sensor_release_mutex(&item->mutex);
}

void sensor_algo_blood_glucose_init_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);

    sensor_algo_blood_glucose_context_set_default_value(&blood_glucose_algo_context);
    uint32_t algo_size = sensor_algo_blood_glucose_get_operation_cache_size(&blood_glucose_algo_context);
    blood_glucose_algo_context.operation_cache = malloc(algo_size);
    sensor_algo_blood_glucose_init(&blood_glucose_algo_context);
}

void sensor_algo_blood_glucose_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&blood_glucose_rb, &(blood_glucose_buf[0]), BLOOD_GLUCOSE_BUF_SIZE_MAX);
    item->rb = &blood_glucose_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_blood_glucose_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
#ifdef USE_CONFIG_24H_MONITOR
    reset_repeat_time();
#endif
    free(blood_glucose_algo_context.operation_cache);
    blood_glucose_algo_context.operation_cache = NULL;
}

void sensor_algo_blood_glucose_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)data;
    (void)size;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    int ret = 0;
    hr_sensor_raw_data_t raw_data = {0};
    float *input_data = NULL;

    SensorDevice *dev = get_sensor_device(TAG_GLU);
    if (!dev || blood_glucose_algo_context.operation_cache == NULL) {
        return;
    }
    input_data = malloc(blood_glucose_algo_context.frame_len * sizeof(float));
    if (!input_data) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() input_data malloc error!\n", __func__);
        return;
    }

    ret = dev->ops->control(dev, SENSOR_CTRL_GET_RAW_DATA, &raw_data);
    if (ret || !raw_data.buf) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() get raw data error!\n", __func__);
        free(input_data);
        return;
    }
    uint32_t *tmp_ppg_data = (uint32_t *)raw_data.buf;
    int data_size = 0;
    for (int i = 0;i < (int)raw_data.count && i < (int)blood_glucose_algo_context.frame_len;i++) {
        /* ppg数据范围不会导致精度丢失 */
        data_size++;
        input_data[i] = (float)tmp_ppg_data[i];
    }

    if (frame_index >= 1) {
        sensor_algo_blood_glucose_process(&blood_glucose_algo_context, input_data, data_size, sensor_algo_blood_glucose_callback);
    }
    frame_index++;
    free(input_data);
}

#endif  // USE_BG_ALGO

