#include "sensor_algo_api.h"
#ifdef SENSOR_HUB_APP
#include "lv_tsrb.h"
#else
#ifdef USE_CRANEW_SPORT
#include "tsrb.h"
#else
#include "lvgl/src/lv_misc/lv_tsrb.h"
#include "lv_watch/lv_apps/setting_sport/setting_sport_mode_mgr.h"
#endif
#endif

static int sensor_hal_judge_sensors_odr_is_valid(int odr)
{
    if (odr >= SENSOR_SAMPLING_FREQUENCY_MAX) {
        odr = SENSOR_SAMPLING_FREQUENCY_200HZ;
    }
    if (odr <= SENSOR_SAMPLING_FREQUENCY_10HZ) {
        odr = SENSOR_SAMPLING_FREQUENCY_10HZ;
    }

    return odr;
}

/*
 * 当进行脱腕检测时，有两种检测方式，1：硬件ir touch中断检测，2：软件心率算法结果数据。
 * sensor_hal_sensors_request()通过type LowLatencyOffBody 来订阅，
 * 返回0表示订阅硬件ir touch成功，例如原相的sensor；
 * 返回2表示不支持硬件检测，使用软件检测，例如三基的sensor。
 * 三基的软件ir touch检测有两种途径，1：心率app主动测量；2：后台心率检测，每10分钟一次；3：提供了佩戴监测的软件接口。
 * 无论硬件检测还是软件检测，ir touch值都是通过point.z从算法cb出去的，更新脱腕状态 llobStatus。
 * 如果是软件ir touch检测，订阅成功的话，wear_watch_is_offwrist()默认返回false。
 * 如果是硬件ir touch检测，订阅成功的话，wear_watch_is_offwrist()根据llobStatus值判断脱腕状态。
 * param period单位为ms，轮询模式下从订阅者那里传下来获取数据的周期时间
 */
int _sensor_hal_sensors_request(void **req_handle, SensorType type, int odr, int period, Sensor_Callback func, void *user_data, uint8_t always_on_flag, int sensor_request_item, uint32_t save_raw_data)
{
    int ret = IOT_ERR_SUCCESS;
    Sensor_Request_Info *node = NULL;
    Sensor_Item *item = NULL;
    SensorItemInfo item_info;
    bool need_open_sensor = false;
    int temp_odr = 0;

    (void)user_data;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s : sensor type = %d\n", __func__, type);

    if (*req_handle) {
        return IOT_ERR_SUCCESS;
    }

    item = get_sensor_item(type);
    if (item == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_take_mutex(&item->mutex);

    temp_odr = sensor_hal_judge_sensors_odr_is_valid(odr);
    item_info.type = type;
    item_info.odr = temp_odr;
    item_info.period = period;
    item_info.save_raw_data = save_raw_data;

    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        need_open_sensor = true;
    }

    node = sensor_ll_ins_head(&(item->subscribe_cb_list));
    SENSOR_ASSERT(node);

    node->type = type;
    node->callback = func;
    node->always_on_flag = always_on_flag;
    node->request_item = sensor_request_item;
    node->odr = odr;

    /* 无符号整型与有符号整型进行比较，应先将有符号整型强制转换成无符号整型 若传入负值则转换溢出，无法得出正确结果 */
    if ((item->period == 0) || (item->period >= (uint32_t)period)) {//period always records the smallest one
        item->period = period;
    }

    *req_handle = node;

    sensor_release_mutex(&item->mutex);

    if (need_open_sensor) {
        ret = sensorhub_interface_open_sensor(item_info);
        if (ret == IOT_ERR_S_FAILURE) {
            goto error;
        }
    }

    return ret;

error:
    sensor_take_mutex(&item->mutex);
    *req_handle = NULL;
    sensor_ll_remove(&(item->subscribe_cb_list), node);
    sensor_ll_mem_free(node);
    sensor_release_mutex(&item->mutex);

    return ret;
}

int _sensor_hal_sensors_release(void *req_handle, SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s : sensor type = %d\n", __func__, type);

    int ret = IOT_ERR_SUCCESS;
    Sensor_Request_Info *node = NULL;
    Sensor_Item *item = NULL;
    bool need_close_sensor = false;
    SensorItemInfo item_info;

    if (!req_handle) {
        return IOT_ERR_S_FAILURE;
    }

    item = get_sensor_item(type);
    if (item == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_take_mutex(&item->mutex);

    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s list is null,type = %d", __func__, type);
        sensor_release_mutex(&item->mutex);

        return IOT_ERR_SUCCESS;
    }

    SENSOR_LL_READ(item->subscribe_cb_list, node) {
        if ((Sensor_Request_Info *)req_handle == node) {
            item_info.type = type;
            item_info.odr = node->odr;
            sensor_ll_remove(&(item->subscribe_cb_list), node);
            sensor_ll_mem_free(node);
            break;
        }
    }

    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        need_close_sensor = true;
    }
    sensor_release_mutex(&item->mutex);

    if (need_close_sensor) {
        ret = sensorhub_interface_close_sensor(item_info);
    }

    return ret;
}

int _sensor_hal_sensors_release_all(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s : sensor type = %d\n", __func__, type);

    int ret = IOT_ERR_SUCCESS;
    Sensor_Request_Info *node = NULL;
    Sensor_Item *item = NULL;
    SensorItemInfo item_info;

    item = get_sensor_item(type);
    if (item == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_take_mutex(&item->mutex);

    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s list is null, type = %d", __func__, type);
        sensor_release_mutex(&item->mutex);

        return IOT_ERR_SUCCESS;
    }

    SENSOR_LL_READ(item->subscribe_cb_list, node) {
        item_info.type = type;
        item_info.odr = node->odr;
        sensor_ll_remove(&(item->subscribe_cb_list), node);
        sensor_ll_mem_free(node);
    }

    sensor_release_mutex(&item->mutex);

    ret = sensorhub_interface_close_sensor(item_info);
    return ret;
}


/*
 * para0: data is buf,SensorType is offset 0,rb is offset 4
 * para1: size is rb data count
 */
uint32_t _sensor_hal_get_sensor_data(void *data, size_t size, SensorType *type,
                                     enum sensor_axis_type_t *axis, struct sensor_dat_point_t *points, size_t count,
                                     size_t *points_filled, uint8_t flag)
{
    (void)flag;
    struct sensor_dat_point_t *temp_points = NULL;
    char *c_buf = NULL;

    if ((count == 0) || (!points) || (!data)) {
        goto error;
    }
    *type = *((SensorType *)data);
    c_buf = (char *)data;
    c_buf += sizeof(SensorType);
    *points_filled = count;

    for (uint32_t i = 0; i < size; i++) {
        temp_points = (struct sensor_dat_point_t *)c_buf;
        *axis = temp_points->axis;
        memcpy(&points[i], c_buf, sizeof(struct sensor_dat_point_t));
        c_buf += sizeof(struct sensor_dat_point_t);
    }

    return 0;
error:
    return -1;
}

/*
 * para0: data is buf,SensorType is offset 0,rb is offset 4
 * para1: size is rb data count
 * return: rb data count
 */
uint32_t get_need_count(void *data, size_t size)
{
    if (!data) {
        return 0;
    }

    return size;
}
