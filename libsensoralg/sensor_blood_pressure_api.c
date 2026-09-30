#include "sensor_blood_pressure_api.h"
#include "libsensoralg_rom.h"
#include "sensorhub_task.h"
#include "../sensor_drv/hr_sensor/hr_sensor_list.h"
#ifdef USE_CONFIG_24H_MONITOR
#include "blood_pressure.h"
#endif


#ifdef USE_VP_ALGO

#define BLOOD_PRESSURE_BUF_SIZE_MAX    64

static char blood_pressure_buf[BLOOD_PRESSURE_BUF_SIZE_MAX];
static tsrb_t blood_pressure_rb;
static struct sensor_dat_point_t blood_pressure_data;
static SensorDevice *local_dev = NULL;
static int frame_index = 0;
static blood_pressure_algo_context_t blood_pressure_algo_context;

static void sensor_algo_blood_pressure_callback(blood_pressure_result_t res)
{
    Sensor_Request_Info *node = NULL;
    Sensor_Item *item = NULL;
    item = get_sensor_item(AsrPpgBp);

    blood_pressure_data.axis = TripleAxisSensorEvent;
    blood_pressure_data.x = res.dbp;
    blood_pressure_data.y = res.sbp;
    blood_pressure_data.timestamp = pmic_rtc_get_utc_sec();

    frame_index = 0;

    local_dev = get_sensor_device(TAG_BP);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "blood pressure sbp:%f, dbp:%f\n", res.sbp, res.dbp);

    sensor_take_mutex(&item->mutex);
    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        sensor_release_mutex(&item->mutex);
        return;
    }

    SENSOR_LL_READ(item->subscribe_cb_list, node) {
#if defined(USE_VP_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_PRESSURE)
        if (AsrPpgBp == node->type) {
            wt_update_blood_pressure_val(AsrPpgBp, &blood_pressure_data, 1);
            wt_send_oneday_sensor_data(TAG_BP);
        }
#endif
    }
    sensor_release_mutex(&item->mutex);
}

static void sensor_algo_24h_blood_pressure_callback(blood_pressure_result_t res)
{
    Sensor_Request_Info *node = NULL;
    Sensor_Item *item = NULL;
    item = get_sensor_item(AsrBgPpgBp);

    blood_pressure_data.axis = TripleAxisSensorEvent;
    blood_pressure_data.x = res.dbp;
    blood_pressure_data.y = res.sbp;
    blood_pressure_data.timestamp = pmic_rtc_get_utc_sec();

    frame_index = 0;

    local_dev = get_sensor_device(TAG_BP);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "24h blood pressure sbp:%f, dbp:%f\n", res.sbp, res.dbp);

#if defined(USE_VP_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_PRESSURE)
    add_algo_data_to_ring_buf(item, (char *)&blood_pressure_data, 1);
    sensor_item_exec_callback(item);
#endif
}


void sensor_algo_blood_pressure_init_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);

    sensor_algo_blood_pressure_context_set_default_value(&blood_pressure_algo_context);
    uint32_t algo_size = sensor_algo_blood_pressure_get_operation_cache_size(&blood_pressure_algo_context);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s, algo_size:%d\n", __func__, algo_size);
    blood_pressure_algo_context.operation_cache = malloc(algo_size);
    sensor_algo_blood_pressure_init(&blood_pressure_algo_context);
}

void sensor_algo_blood_pressure_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&blood_pressure_rb, &(blood_pressure_buf[0]), BLOOD_PRESSURE_BUF_SIZE_MAX);
    item->rb = &blood_pressure_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_blood_pressure_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    free(blood_pressure_algo_context.operation_cache);
    blood_pressure_algo_context.operation_cache = NULL;
}

void sensor_algo_blood_pressure_process_api(SensorType type, void *data, uint32_t size)
{
    (void)data;
    (void)size;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s()\n", __func__);
    int ret = 0;
    hr_sensor_raw_data_t raw_data = {0};
    float *input_data = NULL;

    SensorDevice *dev = get_sensor_device(TAG_BP);
    if (!dev || blood_pressure_algo_context.operation_cache == NULL) {
        return;
    }
    input_data = malloc(blood_pressure_algo_context.frame_len * sizeof(float));
    if (!input_data) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() input_data malloc error!\n", __func__);
        return;
    }

    ret = dev->ops->control(dev, SENSOR_CTRL_GET_RAW_DATA, &raw_data);
    if (ret || !raw_data.buf) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s() get raw data error!\n", __func__);
        goto FINISH;
    }
    uint32_t *tmp_ppg_data = (uint32_t *)raw_data.buf;
    int data_size = 0;

    if (frame_index == 0) {
        frame_index++;
        goto FINISH;
    }

    for (int i = 0;i < (int)raw_data.count && i < (int)blood_pressure_algo_context.frame_len;i++) {
        /* ppg数据范围不会导致精度丢失 */
        data_size++;
        input_data[i] = (float)tmp_ppg_data[i];
    }

    if (type == AsrPpgBp) {
        sensor_algo_blood_pressure_process(&blood_pressure_algo_context, input_data, data_size, sensor_algo_blood_pressure_callback);
    }
    else if (type == AsrBgPpgBp) {
        sensor_algo_blood_pressure_process(&blood_pressure_algo_context, input_data, data_size, sensor_algo_24h_blood_pressure_callback);
    }

    frame_index++;
FINISH:
    free(input_data);
}

#endif  // USE_VP_ALGO

