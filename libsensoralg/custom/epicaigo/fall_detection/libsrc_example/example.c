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
static char fall_buf[FALL_BUF_SIZE_MAX];
static tsrb_t fall_rb;

static void sensor_algo_fall_detection_callback(FALL_Re ReFALL)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s", __FUNCTION__);
}

void sensor_algo_fall_detection_init_api(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s", __FUNCTION__);
}

void sensor_algo_fall_detection_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&fall_rb, &(fall_buf[0]), FALL_BUF_SIZE_MAX);
    item->rb = &fall_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_fall_detection_cleanup_api(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s", __FUNCTION__);
}

void sensor_algo_fall_detection_process_api(SensorType type, void *data, uint32_t size)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s", __FUNCTION__);
}

//当前epi跌倒检测算法不需要订阅气压计
uint32_t sensor_algo_fall_detection_need_barometer(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s", __FUNCTION__);
    return 0;
}

#endif
