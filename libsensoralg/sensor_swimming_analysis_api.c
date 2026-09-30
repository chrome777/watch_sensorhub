#include "sensor_swimming_analysis_api.h"
#include "sensor_algo_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "swimming_analysis_algo_api.h"
#endif

#ifdef ALGO_SUPPORT_SWIMMING_ANALYSIS_FUNC

#ifdef ALGO_SUPPORT_SWIMMING_ANALYSIS_IN_SHUB
#include "watchtwo/include/swimming_analysis_algo.h"
#endif

#define SWIMMING_BUF_SIZE_MAX    256
static char swimming_buf[SWIMMING_BUF_SIZE_MAX];
static tsrb_t swimming_rb;
static struct sensor_dat_point_t swimming_data;
static SensorDevice *local_dev;
swimming_analysis_algo_context_t swimming_analysis_context;

void sensor_algo_swimming_analysis_callback(swimming_analysis_res_t *algoresult)
{
    if (!algoresult) return;

    unsigned int utc_timestamp = pmic_rtc_get_utc_sec();

    if (SWIMMING_STATUS_START == algoresult->status) {
        swimming_data.utc_time = utc_timestamp;
    } else if (SWIMMING_STATUS_TRIP_FINISHED == algoresult->status) {
        Sensor_Item *item = NULL;
        SensorItemInfo *node = NULL;

        swimming_data.axis = (int16_t)algoresult->swimming_type;
        swimming_data.ix = (int32_t)algoresult->trips;
        swimming_data.iy = (int32_t)algoresult->strokes;
        if (swimming_data.utc_time) {
            swimming_data.iz = utc_timestamp - swimming_data.utc_time;
            swimming_data.utc_time = utc_timestamp;
        } else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s[%d] trip finished without start time\n", __func__, __LINE__);
            swimming_data.iz = (int32_t)algoresult->duration_s;
        }

        local_dev = get_sensor_device(TAG_ACCEL);
        SENSOR_LL_READ(local_dev->algo_list, node) {
            if (AsrSwimmingAnalysis == node->type) {
                item = get_sensor_item(AsrSwimmingAnalysis);
                if (item) {
                    add_algo_data_to_ring_buf(item, (char *)&swimming_data, 1);
                    sensor_item_exec_callback(item);
                }
            }
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "this_is_swimming:st %d type %d trips %d sk %d dur %d\n", algoresult->status, algoresult->swimming_type, algoresult->trips,algoresult->strokes, algoresult->duration_s);
}

void sensor_algo_swimming_analysis_init_api(SensorType type)
{
    (void)type;
    sensor_algo_swimming_analysis_context_set_default_value(&swimming_analysis_context);
    swimming_analysis_context.operation_cache = malloc(sensor_algo_swimming_analysis_get_operation_cache_size(&swimming_analysis_context));
    swimming_analysis_context.context.log_print = printf;
    swimming_analysis_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    if (swimming_analysis_context.operation_cache == NULL)
          return;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "operation_cache %p malloc size : %u\n ",
                     (void *)swimming_analysis_context.operation_cache, sensor_algo_swimming_analysis_get_operation_cache_size(&swimming_analysis_context));

    sensor_algo_swimming_analysis_init(&swimming_analysis_context, sensor_algo_swimming_analysis_callback);
    sensor_algo_swimming_analysis_set_poollen(&swimming_analysis_context, sensor_get_swimming_poolLen());
}

void sensor_algo_swimming_analysis_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&swimming_rb, &(swimming_buf[0]), SWIMMING_BUF_SIZE_MAX);
    item->rb = &swimming_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_swimming_analysis_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s[%d]\n", __func__, __LINE__);

    //关闭前如果发现有可以上报的趟数，需要立即上报，然后再关闭，避免丢失数据
    sensor_algo_swimming_analysis_check_residue(&swimming_analysis_context);

    if (swimming_analysis_context.operation_cache != NULL) {
        free(swimming_analysis_context.operation_cache);
    }
    memset(&swimming_analysis_context, 0, sizeof(swimming_analysis_context));
}

/*
 *
 */
void sensor_algo_swimming_analysis_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;
    if (swimming_analysis_context.operation_cache && data) {
        sensor_algo_swimming_analysis_process(&swimming_analysis_context, data);
    }
}

#endif
