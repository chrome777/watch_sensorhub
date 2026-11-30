#include "sensor_algo_api.h"
#include "sensor_heartrate_api.h"
#include "hr_sensor_list.h"
#include "sensor_activity_recognizer_api.h"

#ifdef SENSOR_HUB_APP
#include "shub_rpc_ap.h"
#include "sensorhub_interface.h"
#include "sensorhub_rpc_client.h"
#include "sleep/sleep.h"
#else
#include "sensor_algo_data.h"
#endif

#ifdef USE_HR_SENSOR_PAH8151HU
#include "pah_815x_main.h"
#endif

#ifdef USE_HR_SENSOR_PAH8112
#include "pah8112es.h"
#include "pah_comm.h"
#define ppg_data_out pah_ppg_data_t
#endif

#ifdef USE_HR_SENSOR_VC9213
#include "vc921x_driver_config.h"
#endif

#ifdef USE_CONFIG_24H_MONITOR
#include "oxygen.h"
#include "blood_pressure.h"
#include "sensorhub_pressure.h"
#include "heart_abnormal.h"
#include "oxygen_abnormal.h"
#include "blood_pressure_abnormal.h"
#include "rr_abnormal.h"
#endif

static struct sensor_dat_point_t heartrate_result;
static char heartrate_buf[HEARTRATE_BUF_SIZE_MAX];
static tsrb_t heartrate_rb;
static SensorDevice *local_dev;
static SensorType cur_sensor_type;
static uint8_t g_wear_check_enable_flag = 1;
static char heart_sensor_rb_init_flag;
static uint8_t last_wear_status;

uint8_t level_2_cnt;
uint8_t level_3_cnt;
uint32_t level_2_hr_sum;
uint32_t level_3_hr_sum;
uint8_t bg_hr_is_valid;
uint8_t last_valid_heartrate_result;

void set_bg_hr_is_valid(uint8_t is_valid)
{
    bg_hr_is_valid = is_valid;
}

uint8_t get_bg_hr_is_valid(void)
{
    return bg_hr_is_valid;
}

void set_last_valid_heartrate_result(uint8_t value)
{
    last_valid_heartrate_result = value;
}

uint8_t get_last_valid_heartrate_result(void)
{
    return last_valid_heartrate_result;
}

static void set_cur_sensor_type(SensorType type)
{
    cur_sensor_type = type;
}

SensorType get_cur_sensor_type(void)
{
    return cur_sensor_type;
}

#ifdef GSENSER_DATA
/* for save gsensor raw data start */
static char gsensor_data_rb_buf[512];
static tsrb_t gsensor_data_rb;

static uint8_t start_gsensor_data_to_hr_sensor_flag;

void set_start_gsensor_data_to_hr_sensor_flag(uint8_t flag)
{
    start_gsensor_data_to_hr_sensor_flag = flag;

    if (flag) {
        uint32_t size = tsrb_avail(&gsensor_data_rb);
        if (size > 0) {
            drop_gsensor_data_in_hr_ring_buf(size);
        }
    }
}

uint8_t get_start_gsensor_data_to_hr_sensor_flag(void)
{
    return start_gsensor_data_to_hr_sensor_flag;
}

void drop_gsensor_data_in_hr_ring_buf(uint32_t size)
{
    if (!tsrb_empty(&gsensor_data_rb) && size > 0) {
        tsrb_drop(&gsensor_data_rb, size);
    }
}

void add_gsensor_data_to_hr_ring_buf(char *data, uint8_t size)
{
    if (data == NULL) {
        return;
    }
    tsrb_add(&gsensor_data_rb, data, size);
}

uint32_t get_gsensor_data_count_from_hr_ring_buf(void)
{
    uint32_t data_count = 0;

    if (tsrb_empty(&gsensor_data_rb)) {
        data_count = 0;
    }
    else {
        data_count = tsrb_avail(&gsensor_data_rb) / sizeof(uint16_t);
    }

    return data_count;
}

void get_gsensor_data_from_hr_ring_buf(uint32_t data_count, char *data_buf)
{
    if (data_buf == NULL) {
        return;
    }
    tsrb_get(&gsensor_data_rb, data_buf, data_count * sizeof(uint16_t));
}
/* for save gsensor raw data end */
#endif

#if ((defined USE_HR_SENSOR_PAH8151HU || defined USE_HR_SENSOR_PAH8112) && defined DEBUG_PPG_DATA)

static uint32_t debug_frame_cnt;

/*
 * max ppg and acc size
 * ppg 200hz, wm 50; acc 50hz, wm 20. acc polling ppg, so 400ms read ppg.
 * 400ms -> ppg = 80 * sizeof(uint32_t) = 320bytes; acc = 20 * 3 * sizeof(int16_t) = 120bytes.
 * 1min = (320 + 120) * (60*1000/400) = 64.5k.
 */
static hr_sensor_ppg_debug_data_t ppg_debug_data[HR_SENSOR_DEBUG_DATA_LEN];

void fill_debug_data(SensorDevice *dev, void *hr_ppg_data, void *acc_data, uint32_t acc_num, uint64_t last_timestamp)
{
    ppg_data_out *ppg_data = NULL;

#if (defined USE_HR_SENSOR_PAH8151HU)
    (void)last_timestamp;
    ppg_data = (ppg_data_out *)hr_ppg_data;
#elif (defined USE_HR_SENSOR_PAH8112)
    ppg_data = (pah_ppg_data_t *)hr_ppg_data;
#endif
    if (!ppg_data) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s no ppg data!\n", __func__);
        return;
    }

    if (dev->save_raw_data) {
        ppg_debug_data[debug_frame_cnt].current_timestamp = pmic_rtc_get_utc_sec();
        ppg_debug_data[debug_frame_cnt].algo_timestamp = (uint32_t)(dev->new_timestamp);
        ppg_debug_data[debug_frame_cnt].frame_cnt++;
        ppg_debug_data[debug_frame_cnt].method = dev->save_raw_data;
#if (defined USE_HR_SENSOR_PAH8151HU)
        memcpy(ppg_debug_data[debug_frame_cnt].ppg_data, ppg_data->ppg_raw_data, ppg_data->ch_num * ppg_data->sample_num_per_ch * sizeof(uint32_t));
        ppg_debug_data[debug_frame_cnt].ppg_cnt = ppg_data->ch_num * ppg_data->sample_num_per_ch;
#elif (defined USE_HR_SENSOR_PAH8112)
        memcpy(ppg_debug_data[debug_frame_cnt].ppg_data, ppg_data->buf, ppg_data->ch_num * ppg_data->fifo_data_num_per_ch * sizeof(uint32_t));
        ppg_debug_data[debug_frame_cnt].ppg_cnt = ppg_data->ch_num * ppg_data->fifo_data_num_per_ch;
#endif
        if (acc_data != NULL && acc_num > 0) {
            memcpy(ppg_debug_data[debug_frame_cnt].acc_data, acc_data, acc_num * 3 * sizeof(int16_t));
            ppg_debug_data[debug_frame_cnt].acc_cnt = acc_num;
        }

        debug_frame_cnt++;

        if (dev->save_raw_data == RAW_DATA_REPORT_UI) {
            sensorhub_rpc_send_debug_data((char *)ppg_debug_data, sizeof(ppg_debug_data[0]));
            debug_frame_cnt = 0;
        }
        else if (debug_frame_cnt >= HR_SENSOR_DEBUG_DATA_LEN) {
            sensorhub_rpc_send_debug_data((char *)ppg_debug_data, sizeof(ppg_debug_data[0]) * debug_frame_cnt);
            debug_frame_cnt = 0;
        }
    }
}

void finish_debug_data(SensorDevice *dev)
{
    if (dev->save_raw_data) {
        if (debug_frame_cnt) {
            sensorhub_rpc_send_debug_data((char *)ppg_debug_data, sizeof(ppg_debug_data[0]) * debug_frame_cnt);
            debug_frame_cnt = 0;
        }
        memset(ppg_debug_data, 0, sizeof(ppg_debug_data));
    }
}

#endif

void set_wear_check_enable_flag(uint8_t value)
{
    g_wear_check_enable_flag = value;
}

uint8_t get_wear_check_enable_flag(void)
{
    return g_wear_check_enable_flag;
}

uint8_t is_valid_hr_result(void)
{
    uint8_t ret = 0;

#ifdef CONFIG_HR
    for (int i = 0; i < HR_SENSOR_DATA_LEN - 1; i++) {
        if (hr_sensor_result[i] > 0) {
            ret = 1;
            break;
        }
    }
#endif
    return ret;
}

#ifdef SENSOR_HUB_APP
static int g_ir_touch_source;

static int get_ir_touch_source(void)
{
    return g_ir_touch_source;
}

void set_ir_touch_source(int flag)
{
    g_ir_touch_source = flag;
}

bool wear_watch_is_offwrist(void)
{
    bool flag = false;
    void *llob_handle = NULL;
    int ret;
    uint32_t wear_status = 0;

    if (!g_wear_check_enable_flag) {
        return false;
    }

    if (get_ir_touch_source() == IOT_ERR_S_HARDWARE_IR_TOUCH) {
        if (hr_sensor_result[4] == 0) {
            flag = true;
        }
    }
    else if (get_ir_touch_source() == IOT_ERR_S_SOFTWARE_IR_TOUCH) {
        sensorhub_rpc_sensor_power(TAG_OFFBODY, 1);

        ret = _sensor_hal_sensors_request(&llob_handle, LowLatencyOffBody, 1, 0, NULL, &wear_status, false, 0x011, 0);
        if (ret == IOT_ERR_S_FAILURE) {
            flag = true;
        }
        else {
            _sensor_hal_sensors_release(llob_handle, LowLatencyOffBody);
            llob_handle = NULL;
            if (!wear_status) {
                flag = true;
            }
        }

        sensorhub_rpc_sensor_power(TAG_OFFBODY, 0);
    }

    return flag;
}

uint8_t judge_sensor_type_is_24h(uint16_t type)
{
    uint8_t ret = 0;

    if (type >= HrSensorTypeBgStart && type <= HrSensorTypeBgEnd) {
        ret = 1;
    }

    return ret;
}
#endif

//polling mode. 同步执行直接返回结果。
uint8_t wear_check_by_hr_check(void)
{
    uint32_t wear_check = 0;

    SensorDevice *sensor = get_sensor_device(TAG_OFFBODY);

    if (sensor) {
        sensor_control(sensor, SENSOR_CTRL_WEAR_CHECK, &wear_check);
    }

    return (uint8_t)wear_check;
}

uint32_t get_sensor_support_mode(uint16_t tag)
{
    uint32_t support_mode = 0;

    SensorDevice *sensor = get_sensor_device(tag);

    if (sensor) {
        sensor_control(sensor, SENSOR_CTRL_GET_INFO, &support_mode);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "get_sensor_support_mode:0x%x\n", support_mode);

    return support_mode;
}

void hr_sensor_device_register(SensorDevice *dev)
{
    local_dev = dev;
}

SensorDevice *get_current_hr_sensor_device(void)
{
    return local_dev;
}

static uint8_t smooth_hr_value(uint8_t value)
{
    static uint8_t last_valid_hr = 0;

    if (last_valid_hr == 0) {
        last_valid_hr = value;
    }
    else if (value > last_valid_hr + 15) {
        last_valid_hr += 10;
    }
    else if (value < last_valid_hr - 15) {
        last_valid_hr -= 10;
    }
    else {
        last_valid_hr = value;
    }

    return last_valid_hr;
}

static uint8_t filter_hr_bg_value(uint8_t value, uint8_t level)
{
    if (level == 2) {
        level_2_cnt++;
        level_2_hr_sum += value;
    }
    else if (level == 3) {
        level_3_cnt++;
        level_3_hr_sum += value;
    }
    else {
        return 0;
    }

    if (level_3_cnt == 5) {
        return level_3_hr_sum / 5;
    }
    else if (level_2_cnt + level_3_cnt == 11) {
        return (level_2_hr_sum + level_3_hr_sum) / 11;
    }
    else {
        return 0;
    }
}

void sensor_algo_heartrate_out(SensorType type, void *data)
{
    Sensor_Item *item = NULL;

    item = get_sensor_item(type);
    if (!item) {
        return;
    }

    heartrate_result.timestamp = pmic_rtc_get_utc_sec();
    heartrate_result.axis = TripleAxisSensorEvent;

    if (type == HeartRatePPG || type == AsrBgHR || type == StaticPPG) {
        if (get_hr_sensor_model(HR_SENSOR_PAH8151HU) || get_hr_sensor_model(HR_SENSOR_PAH8112)) {
            if (type == AsrBgHR) {
                uint8_t hr_val = *(((uint8_t *)data) + 0);
                uint8_t hr_trust = *(((uint8_t *)data) + 1);
                hr_val = filter_hr_bg_value(hr_val, hr_trust);
                if (hr_val == 0) {
                    return;
                }
#ifdef CONFIG_ALG_SLEEP_INTEGRATION
                else if (is_sleep()) {
                    heartrate_result.x = (float)smooth_hr_value(hr_val);
                }
#endif
                else {
                    heartrate_result.x = (float)hr_val;
                }
                set_last_valid_heartrate_result((uint8_t)heartrate_result.x);
#ifdef CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO
                if (is_static_motion_state()) {
                    falcon_judge_abnormal_hr_data(heartrate_result.timestamp, (uint8_t)heartrate_result.x);
                }
#endif
            }
            else {
                heartrate_result.x = (float)(*(((uint8_t *)data) + 0));
            }
        }
        else {
            heartrate_result.x = (float)(*(((uint8_t *)data) + 0));
        }
        heartrate_result.z = (float)(*(((uint8_t *)data) + 4));
        set_bg_hr_is_valid(1);
    }
    else if (type == PpgSpo2 || type == AsrBgPpgSpo2) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 1));
        heartrate_result.y = 0.0f;
        heartrate_result.z = 0.0f;
        if (get_hr_sensor_model(HR_SENSOR_PAH8112)) {
            heartrate_result.y = (float)(*(((uint8_t *)data) + 2));
            heartrate_result.z = (float)(*(((uint8_t *)data) + 3));
        }
#ifdef CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO
        if (is_static_motion_state() && type == AsrBgPpgSpo2) {
            falcon_judge_abnormal_spo2_data(heartrate_result.timestamp, (uint8_t)heartrate_result.x);
        }
#endif
    }
    else if (type == AsrPpgRri || type == AsrBgPpgRri) {
        uint16_t temp = *((uint8_t *)data + 0) | (*((uint8_t *)data + 1) << 8);
        heartrate_result.timestamp = sensor_get_ms() * 1000000;  //ms -> ns
        heartrate_result.axis = SensorAxisRRI;
        heartrate_result.x = (float)temp;
#ifdef USE_HRV_SERVICE_ALGO
        temp = *((uint8_t *)data + 2) | (*((uint8_t *)data + 3) << 8);
        heartrate_result.z = (float)temp;
#endif
    }
    else if (type == AsrPpgBp || type == AsrBgPpgBp) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 2));     //dbp
        heartrate_result.y = (float)(*(((uint8_t *)data) + 3));     //sbp
#ifdef CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO
        if (is_static_motion_state() && type == AsrBgPpgBp) {
#if defined(USE_VP_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_PRESSURE)
            falcon_judge_abnormal_bp_data(heartrate_result.timestamp, (uint8_t)heartrate_result.y, (uint8_t)heartrate_result.x);
#endif
        }
#endif
    }
    else if (type == LowLatencyOffBody) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 4));
    }
    else if (type == EngineerModePPG) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 1));     //spo2
        heartrate_result.y = (float)(*(((uint8_t *)data) + 0));     //hr/static hr
        heartrate_result.z = (float)(*(((uint8_t *)data) + 4));     //touch
    }
    else if (type == AsrBgPpgPressure || type == AsrPpgPressure) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 2));
    }
    else if (type == AsrPpgHrv) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 0));    //static hr.
    }
    else if (type == AsrBgPpgHrv) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 3));    //sdnn.
    }
    else if (type == AsrBgPpgBg || type == AsrPpgBg) {}
    else if (type == AsrBgPpgMet || type == AsrPpgMet) {}
    else if (type == AsrBgPpgRr || type == AsrPpgRr) {
        heartrate_result.x = (float)(*(((uint8_t *)data) + 3));
#ifdef CONFIG_ALG_ACTIVITY_RECOGNIZER_EPICAIGO
        if (is_static_motion_state() && type == AsrBgPpgRr) {
#if defined(USE_RR_ALGO) && defined(USE_CONFIG_24H_MONITOR)
            falcon_judge_abnormal_rr_data(heartrate_result.timestamp, (uint8_t)heartrate_result.x);
#endif
        }
#endif
    }
    else if (type == AsrPpgCombine) {
        /*
         * points.ix:[31:24]0, [23:16]bg, [15:8]rr, [7:0]pressure
         * points.iy:[31:24]sbp, [23:16]dbp, [15:8]spo2, [7:0]=hr
         *
         * Custom can extend hr_sensor_result and points.ix,iy,iz.
         */

        uint32_t hr_data = (uint32_t)(*(((uint8_t *)data) + 0));
        uint32_t spo2_data = (uint32_t)(*(((uint8_t *)data) + 1));
        uint32_t dbp_data = (uint32_t)(*(((uint8_t *)data) + 2));
        uint32_t sbp_data = (uint32_t)(*(((uint8_t *)data) + 3));
        heartrate_result.iy = hr_data | (spo2_data << 8) | (dbp_data << 16) | (sbp_data << 24);
        heartrate_result.ix = 0;
    }
    else if (type == AsrHrLeakTest || type == AsrHrIrTest) {
        uint8_t leak =    (uint8_t)(*(((uint8_t *)data) + 0));
        uint8_t current = (uint8_t)(*(((uint8_t *)data) + 1));
        uint8_t ps =      (uint8_t)(*(((uint8_t *)data) + 2));
        uint8_t ret =     (uint8_t)(*(((uint8_t *)data) + 3));

        heartrate_result.ix = leak;
        heartrate_result.iy = current;
        heartrate_result.iz = ps;

        if (get_hr_sensor_model(HR_SENSOR_PAH8151HU)) {
            if (ret) {
                heartrate_result.ix |= (1 << 8);
                heartrate_result.iy |= (1 << 8);
                heartrate_result.iz |= (1 << 8);
            }
        }
#ifdef USE_HR_SENSOR_VC9213
        else if (get_hr_sensor_model(HR_SENSOR_VC9213)) {
            //bit 8, 0: success, 1: fail.
            if (leak > LEAK_PRE_MAX_THRESHOLD) {
                heartrate_result.ix |= (1 << 8);
            }

            if (current < LEAK_CUR_MIN_THRESHOLD) {
                heartrate_result.iy |= (1 << 8);
            }

            if (type == AsrHrIrTest) {
               if (ps < IR_PS_TOUCH_MIN_THRESHOLD) {
                   heartrate_result.iz |= (1 << 8);
               }
            }
            else {
                if (ps > IR_PS_AIR_MAX_THRESHOLD) {
                    heartrate_result.iz |= (1 << 8);
                }
            }
        }
#endif
    }
    else if (type == AsrHrBioTest) {
        if (get_hr_sensor_model(HR_SENSOR_VC9213)) {
            uint8_t bio_low_8_bit =  (uint8_t)(*(((uint8_t *)data) + 3));
            uint8_t bio_high_8_bit = (uint8_t)(*(((uint8_t *)data) + 4));

            heartrate_result.ix = (bio_high_8_bit << 8) | bio_low_8_bit;
        }
    }

#ifdef USE_CONFIG_24H_MONITOR
    Sensor_Request_Info *node = NULL;
    int no_need_cb = 0;
    sensor_take_mutex(&item->mutex);

    if (sensor_ll_is_empty(&(item->subscribe_cb_list))) {
        sensor_release_mutex(&item->mutex);
        return;
    }

    SENSOR_LL_READ(item->subscribe_cb_list, node) {
#ifdef USE_SPO2_ALGO
        if (node->type == PpgSpo2) {
            no_need_cb = 1;
            wt_update_oxygen_val(PpgSpo2, &heartrate_result, 1);
            wt_send_oneday_sensor_data(TAG_SPO2);
        }
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
        if (node->type == AsrPpgBp) {
            no_need_cb = 1;
            wt_update_blood_pressure_val(AsrPpgBp, &heartrate_result, 1);
            wt_send_oneday_sensor_data(TAG_BP);
        }
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
        if (node->type == AsrPpgPressure) {
            no_need_cb = 1;
            falcon_save_pressure_data((unsigned)heartrate_result.x, false);
            wt_send_oneday_sensor_data(TAG_PRESSURE);
        }
#endif
    }

    sensor_release_mutex(&item->mutex);
    if (no_need_cb == 1) {
        return;
    }
#endif

    add_algo_data_to_ring_buf(item, (char *)&heartrate_result, 1);
    sensor_item_exec_callback(item);
}

void update_wear_status_to_ap(SensorDevice *dev, bool always_output)
{
    if (dev->tag != TAG_OFFBODY || always_output) {
        if (last_wear_status != hr_sensor_result[4]) {
            last_wear_status = hr_sensor_result[4];
            sensor_algo_heartrate_out(LowLatencyOffBody, (void *)hr_sensor_result);
        }
    }
}

static void sensor_algo_heartrate_control(SensorType type, uint32_t cmd, void *arg)
{
    SensorTag tag = get_sensor_tag_by_sensor_type(type);
    SensorDevice *dev = get_sensor_device(tag);

    if (dev) {
        sensor_control(dev, cmd, arg);
    }
}

void sensor_algo_heartrate_init(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry heart algo init\n ");

    if (get_hr_sensor_model(HR_SENSOR_PAH8151HU) || get_hr_sensor_model(HR_SENSOR_PAH8112)) {
        if (type == AsrBgHR) {
            level_2_cnt = 0;
            level_3_cnt = 0;
            level_2_hr_sum = 0;
            level_3_hr_sum = 0;
            set_bg_hr_is_valid(0);
        }
    }

    sensor_algo_heartrate_control(type, SENSOR_CTRL_ALGO_INIT, (void *)sensor_algo_heartrate_out);
    set_cur_sensor_type(type);
}

void sensor_algo_heartrate_tsrb_init(Sensor_Item *item)
{
    if (heart_sensor_rb_init_flag == 0) {
        heart_sensor_rb_init_flag = 1;
        tsrb_init(&heartrate_rb, &(heartrate_buf[0]), HEARTRATE_BUF_SIZE_MAX);
#ifdef GSENSER_DATA
        tsrb_init(&gsensor_data_rb, gsensor_data_rb_buf, sizeof(gsensor_data_rb_buf));
#endif
    }

    item->rb = &heartrate_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_heartrate_clean_up(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry heart algo cleanup\n ");

    sensor_algo_heartrate_control(type, SENSOR_CTRL_ALGO_CLEAN_UP, &type);
}

void sensor_algo_heartrate_process(SensorType type, void *data, uint32_t size)
{
    (void)data;
    (void)size;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry heart algo process\n ");

    sensor_algo_heartrate_control(type, SENSOR_CTRL_ALGO_PROCESS, &type);
}
