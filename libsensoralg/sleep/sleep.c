#ifdef CONFIG_ALG_SLEEP_INTEGRATION

#define TEMP 0
#define FALCON_SAVE_MORE_DAT_ONCE 1

/*********************
*      INCLUDES
*********************/
#include "sleep.h"
#include "sensorhub.h"
#include "sensor_heartrate_api.h"
#include "sensorhub_rpc_client.h"
#include "sensorhub_common_interface.h"

static sleep_manager_t g_sleep_manager = { 0 };
static sleep_setting_info_t g_sleep_set_info = { 0 };


static uint8_t PostureVal = 99;

static bool g_sleep_monitor_onoff = true;
static bool g_sensors_data_test_flg = false;

#define Hal_Charger_Get_Status sensor_get_charge_status
#define Hal_Rtc_Is_App_Time_Sync sasos_rtc_time_synchronized

sensor_rtc_time utc_to_rtc(uint32_t timestamps)
{
    uint32_t clock_ = convert_utc_to_local_sec_timestamps(timestamps);
    sensor_rtc_time clk = { 0 };

    TIMESTAMP_2_DATETIME(clock_, &clk);
    return clk;
}

const char *utc_to_rtc_string(uint32_t utc_time)
{
    sensor_rtc_time rtc_time = utc_to_rtc(utc_time);
    static char rtc_string[20];

    snprintf(rtc_string, 20, "%02d-%02d-%02d_%02d:%02d:%02d",
             rtc_time.tm_year, rtc_time.tm_mon, rtc_time.tm_mday, rtc_time.tm_hour, rtc_time.tm_min, rtc_time.tm_sec);
    return rtc_string;
}

sleep_setting_info_t *get_sleep_set_info(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "rpc sync sleep setting = %u %u %u %u %u %u %u",
        g_sleep_set_info.monitor_on_off,
        g_sleep_set_info.sleep_target,
        g_sleep_set_info.ideal_time_en,
        g_sleep_set_info.start_hour,
        g_sleep_set_info.start_min,
        g_sleep_set_info.end_hour,
        g_sleep_set_info.end_min);
    return &g_sleep_set_info;
}

void set_sleep_set_info(sleep_setting_info_t *info)
{
    if (NULL != info) {
        memcpy(&g_sleep_set_info, info, sizeof(sleep_setting_info_t));
    }
}

void set_sleep_set_monitor_on_off(uint32_t on_or_off)
{
    g_sleep_set_info.monitor_on_off = on_or_off;
}

/* nvm 判断配置是不是开了睡眠检测 */
bool monitor_is_on(void)
{
    sleep_setting_info_t *cur_sleep_info = get_sleep_set_info();

    SLEEP_LOGD("%s = %d", __func__, cur_sleep_info->monitor_on_off);
    return cur_sleep_info->monitor_on_off;
}

void reset_last_time_postureval(void)
{
    PostureVal = 99;
}

static bool current_activity_type_is_considered_biking(uint8_t type)
{
    switch(type) {
        case ACTIVITY_TYPE_WALKING:
        case ACTIVITY_TYPE_FASTWALKING:
        case ACTIVITY_TYPE_RUNNING:
        case ACTIVITY_TYPE_INSANE:
        case ACTIVITY_TYPE_BIKING:
        case ACTIVITY_TYPE_SWIMMING:
            return true;
        default:
            break;
    }
    return false;
}

bool wt_update_motion_state(struct sensor_dat_point_t *points)
{
    bool ret = false;
    if (!points) {
        SLEEP_LOGE("%s return for invalid data point.\n", __func__);
        return ret;
    }

    int axis_type = (int)points->axis;

    uint8_t tempRateVal = (uint8_t)(points->fdata);

    uint32_t timestamp = pmic_rtc_get_utc_sec();

    /*
     * 允许将activity_data上报mcu的条件
     * 1、auto_pause_enable_for_bike为false，也就是默认情况下都允许上报。
     * 2、auto_pause_enable_for_bike为true，并且当前activity的识别结果为骑行运动或者静止
     *    之所以在shub这里就要筛选，是因为骑行运动的暂停恢复不需要其他状态上报导致不必要的唤醒。
     */
    if (!sensor_get_auto_pause_enable_for_bike()) {
        if (tempRateVal == 99) {
            tempRateVal = 0;
        }
    }

    SLEEP_LOGD("axis_type = %d, lastdata = %d, data = %d, timestamp = %d", axis_type, PostureVal, tempRateVal, timestamp);

    switch (axis_type) {
        case SingleAxisSensorEvent:
            if (tempRateVal != PostureVal) {
                if (sensor_get_auto_pause_enable_for_bike()) {
                    if (((PostureVal == ACTIVITY_TYPE_IDLE || PostureVal == ACTIVITY_TYPE_UNDEFINED) && current_activity_type_is_considered_biking(tempRateVal)) ||
                        (tempRateVal == ACTIVITY_TYPE_IDLE && current_activity_type_is_considered_biking(PostureVal)))
                    {
                        ret = true;
                        PostureVal = tempRateVal;
                    }
                } else {
                    ret = true;
                    PostureVal = tempRateVal;
                    save_active_posture_data_task(PostureVal, timestamp);
                }
            }
            break;
        case SingleAxisIntSensorEvent:
            break;
        case TripleAxisSensorEvent:
            break;
        case CompressedTripleAxisSensorEvent:
            break;
        default:
            break;
    }

    return ret;
}

/*
 //实际测试
 case1： 这一次98到深睡的间隔是12分钟。如果把98当做起夜，画出来是12分钟，但是其实用户只是看了几秒时间。但是深睡的事件是acc的算法决定什么时出来的。所以这里就多增加了12分钟的清醒。会降低睡眠总时间的统计。
[043] fromtime: 2026-02-26 03:06:00, totime: 2026-02-26 03:06:00, Value: 9
[044] fromtime: 2026-02-26 03:27:00, totime: 2026-02-26 03:27:00, Value: 98
[045] fromtime: 2026-02-26 03:39:00, totime: 2026-02-26 03:39:00, Value: 10

case2： 这一次98出现，2min后清醒期7出现了，当做起夜矩形画出细细的一条。很难看。
[057] fromtime: 2026-02-26 05:29:00, totime: 2026-02-26 05:29:00, Value: 8
[058] fromtime: 2026-02-26 05:32:00, totime: 2026-02-26 05:32:00, Value: 98
[059] fromtime: 2026-02-26 05:34:00, totime: 2026-02-26 05:34:00, Value: 7

以前引入98是为了出睡的时间想接近华为。现在客户对出睡的时间没有高要求。宁愿让清醒的时间段少。全用ACC的监测到的0来控制出睡眠。
所以ui不在需要给算法通知98了。

refer to master work_mode.c
void work_mode_sleep_exit_by_ui(void)
{
#if SLEEP_ENABLE_CHECK_UI_SLEEP_END //0，再不会发98了， DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END，这里也收不到了，不打断睡眠
    ui_out_of_sleep_to_sensorhub();
#endif
}
*/
/*
 * 睡眠状态入口，基本3分钟进来一次
 */
void save_active_posture_data_task(uint32_t data, uint32_t timestamp)
{
    SLEEP_LOGD("data = %d, timestamp = %d", data, timestamp);
    static uint32_t last_activity_state = 0;
    static uint32_t last_timestamp = 0;

    // 初始化
    if (!g_sleep_manager.is_initialized) {
        sleep_manager_init(&g_sleep_manager);
    }

    /* 如果低电量从normal模式切换成持久模式, 睡眠就退出了, 发起end，[setting_sport_mode_mgr.c] setting_sport_persistent_mode_enter_handle() */
    /* 关机或者持久模式直接写文件，不进行状态判断 */
    if (data != DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END) {
        /* on key和滑动只有在睡眠中才保存 */
        if (data == DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END && !is_sleep_recording(&g_sleep_manager)) {
            return;
        }

        if (false == falcon_sensorhub_sensor_data_test_flag_get()) {

            /* 状态判断：在不同的情况加不同的数值，方便debug */
#ifdef CONFIG_HR
            /* 脱腕检测，未佩戴+100*/
            if (is_sleep_status(data) && wear_watch_is_offwrist()) {
                //printf("current state is offwrist,judge level is [%d].\n", g_wear_check_level);
                /* hr no value eah 10min */
                data += 100;
                //printf("%s %s %d, offwrist change sleep to undefined\n", "[SLEEP]", __FUNCTION__, __LINE__);
            }

            /* 充电状态 */
            else
#endif
            if (is_sleep_status(data) && HAL_CHG_CONNECTED == Hal_Charger_Get_Status()) {
                data += 200;
            }

            /* 如果第一次进睡眠, 在ui不让进入睡眠的场景。不能开始睡眠计算， 比如在使用4G播放音乐，在ble call    ，
             * setting_sport_mode.c setting_sport_sleep_monitor_set_by_ui_suspend.
             */
            else if (!is_sleep_recording(&g_sleep_manager) && !sleep_start_permit_get()) {
                data += 300;
            }
            /* 如果自动睡眠监测关闭，立即finish睡眠，加400，制造成非walk和static的data， 会立即finish */
            else if (!monitor_is_on()) {
                data += 400;
            }
            /* 按option key, powerkey, 或者抬腕自动亮屏了以后并滑动了屏幕行为。认定是清醒后做的事情， 会发起DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END 出睡眠。此后的一次眼动认为清醒。加500 */
            else if (last_activity_state == DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END && data == DATA_MANAGER_ACTIVITY_TYPE_REM) {
                data += 500;
            }

            /* bd1688对柔软织物无法检测出脱腕，比如放被单上可以入睡眠，如果深睡一段持续了1.5小时，认为是脱腕，深睡后来的潜睡加上600，出睡眠。后续逻辑会删除深睡1.5小时的记录 */
            else if (last_activity_state == DATA_MANAGER_ACTIVITY_TYPE_DEEPSLEEP && timestamp - last_timestamp > SLEEP_AWAKE_DEEPSLEEP_MAX_TIME) {
                data += 600;
            }
            /* 蓝牙未认证或者没有联网 +700 此时认为时间未同步 */
            else if (!Hal_Rtc_Is_App_Time_Sync()) {
                data += 700;
            }
        }
    }

    last_activity_state = data;
    last_timestamp = timestamp;

    /* 睡眠时间对齐 */
    if (is_sleep_status(data) || is_sleep_recording(&g_sleep_manager)) { /* case: 睡眠结束时间是非睡眠，用is_sleep_recording加上这个状态 */
        /* 求睡眠质量分段的，睡眠duration ui显示到分钟，所以与睡眠质量有关的记录，对齐到分钟，求余去秒 */
        timestamp = align_to_minute(timestamp);
    }

    sleep_state_record_t input = { data, timestamp };

    sleep_error_t result = sleep_manager_process_input(&g_sleep_manager, &input);
    if (result != SLEEP_ERROR_OK) {
        SLEEP_LOGE("sleep manager process input error!\n\n");
    }

}

/* 将UTC时间求于对齐到整分钟,   符合from，to时间限定，去余 */
/* case: 使用秒计算各个阶段的时间时四舍五入与总时间无法对齐 */
uint32_t align_to_minute(uint32_t utc_seconds)
{
    return utc_seconds - (utc_seconds % 60);
}


/*
 * ui结合场景设置的睡眠监控逻辑开关, 不同与nvm读取的monitor_is_on().
 * monitor_is_on()如果false是会finish睡眠的。
 * g_sleep_monitor_onoff 如果是false，是不让睡眠开始。不会让已经开始的睡眠finish。
 *
 * setting_sport_sleep_monitor_set_by_ui_suspend(), set true
 * 只有自动监测睡眠开了，并且没有使用4G听音乐， 没有打ble 打电话，才允许第一次进入睡眠
 */
void sleep_start_permit(bool status)
{
    SLEEP_LOGD("%s:status=%d \n", __func__, status);
    g_sleep_monitor_onoff = status;
}

/*
 * 亮屏的时候，如果不在睡眠的4个状态（清醒/眼动/潜睡/深睡），把
 * 睡眠的过程中是允许抬腕亮屏看时间的，睡眠的后阶段还运行walk状态上报的，所以这个flag不会去屏蔽亮屏就去掉睡眠的状态上报
 */
bool sleep_start_permit_get(void)
{
    SLEEP_LOGD("%s:status=%d \n", __func__, g_sleep_monitor_onoff);
    return g_sleep_monitor_onoff;
}

/* cmd and test */
void falcon_sensorhub_sensor_data_test_flag_set(bool flag)
{
    g_sensors_data_test_flg = flag;
    SLEEP_LOGD("flag:%d", flag);
}

bool falcon_sensorhub_sensor_data_test_flag_get(void)
{
    return g_sensors_data_test_flg;
}

__attribute__((unused)) static const sleep_state_point_t sleep_test_data[] =
{
    { 1707052051, 109 },
    { 1707052334, 8 },
    { 1707052956, 9 },
    { 1707057258, 10 },
    { 1707057540, 9 },
    { 1707059066, 10 },
    { 1707059790, 98 },
    { 1707060027, 108 },
    { 1707060647, 110 },
    { 1707061663, 109 },
    { 1707062002, 108 },
    { 1707062228, 307 },
    { 1707062283, 300 },
    { 1707062476, 99 },
    { 1707062681, 0 },
    { 1707064033, 7 },
    { 1707064145, 10 },
    { 1707064932, 9 },
    { 1707065381, 8 },
    { 1707065998, 9 },
    { 1707066166, 8 },
    { 1707066784, 10 },
    { 1707067793, 9 },
    { 1707068466, 10 },
    { 1707069869, 9 },
    { 1707070542, 10 },
    { 1707070935, 9 },
    { 1707072227, 10 },
    { 1707072787, 8 },
    { 1707073290, 9 },
    { 1707075869, 10 },
    { 1707077047, 9 },
    { 1707077216, 8 },
    { 1707077496, 7 },
    { 1707077665, 8 },
    { 1707078113, 10 },
    { 1707078786, 9 },
    { 1707079795, 10 },
    { 1707080131, 9 },
    { 1707081199, 10 },
    { 1707081534, 9 },
    { 1707082150, 10 },
    { 1707082319, 9 },
    { 1707083049, 8 },
    { 1707083664, 9 },
    { 1707084729, 10 },
    { 1707086294, 9 },
    { 1707086964, 10 },
    { 1707087299, 8 },
    { 1707088191, 9 },
    { 1707088773, 98 },
    { 1707089027, 508 },
    { 1707089195, 9 },
    { 1707089755, 0 },
    { 1707090374, 7 },
    { 1707090599, 10 },
    { 1707091024, 98 },
    { 1707091050, 109 },
    { 1707092068, 110 },
    { 1707093653, 9 },
    { 1707093993, 8 },
    { 1707094276, 9 },
    { 1707094801, 98 },
    { 1707094955, 0 },
    { 1707096858, 99 },
    { 1707096940, 0 },
    { 1707104310, 107 },
    { 1707104478, 0 },
    { 1707105211, 7 },
    { 1707105380, 10 },
    { 1707107336, 98 },
    { 1707107467, 109 },
    { 1707108314, 110 },
};

__attribute__((unused)) static const sleep_state_point_t sleep_test_data2[] =
{
    { 1756655820, 7 },
    { 1756657950, 9 },
    { 1756659810, 8 },
    { 1756661280, 9 },
    { 1756662770, 10 },
    { 1756664130, 9 },
    { 1756665490, 10},
    { 1756666020, 9 },
    { 1756656470, 8 },
    { 1756666740, 98 },
    { 1756672020, 8 },
    { 1756672440, 7 },
    { 1756673520, 8 },
    { 1756674000, 7 },
    { 1756675380, 8 },
    { 1756675980, 7 },
    { 1756676400, 7 },
    { 1756678020, 8 },
    { 1756678860, 7 },
    { 1756679220, 8 },
    { 1756679460, 7 },
    { 1756679640, 9 },
    { 1756680600, 10 },
    { 1756683720, 9 },
    { 1756684260, 8 },
    { 1756684800, 9 },
    { 1756685160, 8 },
    { 1756685280, 9 },
    { 1756686120, 10 },
    { 1756686600, 9 },
    { 1756686900, 8 },
    { 1756687020, 7 },
    { 1756687200, 0 },
    { 1756687200 + 3600 * 3, 98 },
    { 1756687200 + 3600 * 3 + 40, 7 },
    { 1756687200 + 3600 * 3 + 80, 8 },
    { 1756687200 + 3600 * 3 + 160, 9 },
    { 1756687200 + 3600 * 3 + 320, 10 },
    { 1756687200 + 3600 * 3 + 640, 9 },
    { 1756687200 + 3600 * 3 + 1280, 8 },
    { 1756687200 + 3600 * 3 + 2560, 7 },
    { 1756687200 + 3600 * 3 + 3000, 0 },

    { 1756687200 + 3600 * 4 + 40, 7 },
    { 1756687200 + 3600 * 4 + 580, 8 },
    { 1756687200 + 3600 * 4 + 820, 9 },
    { 1756687200 + 3600 * 4 + 1080, 10 },
    { 1756687200 + 3600 * 4 + 1280, 9 },
    { 1756687200 + 3600 * 4 + 2560, 7 },
    { 1756687200 + 3600 * 4 + 3000, 0 },

    { 1756687200 + 3600 * 5 + 40, 7 },
    { 1756687200 + 3600 * 5 + 80, 8 },
    { 1756687200 + 3600 * 5 + 1280, 9 },
    { 1756687200 + 3600 * 5 + 2880, 10 },
    { 1756687200 + 3600 * 5 + 3000, 9 },
    { 1756687200 + 3600 * 5 + 4000, 0 },
};

void sensorhub_sleep_data_gen_test(void *test_data, uint32_t count)
{
    if ((NULL == test_data) || (count <= 0)) {
        return;
    }

    sleep_state_point_t *p_test_data = test_data;
    uint32_t utc_seconds = pmic_rtc_get_utc_sec();
    uint32_t today_utc_zero = get_today_utc_zero_sec_timestamps();
    SLEEP_LOGD("today_utc_zero %d utc_time %d", today_utc_zero, utc_seconds);
    uint32_t add_time = 0;
    while (p_test_data[count - 1].timestamp + add_time < today_utc_zero) {
        add_time += SEC_IN_ONE_DAY;
    }

    sleep_manager_init(&g_sleep_manager); // 假数据前, 清空睡眠
    falcon_sensorhub_sensor_data_test_flag_set(true);
    for (uint8_t i = 0; i < count; i++) {
        save_active_posture_data_task(p_test_data[i].state, p_test_data[i].timestamp + add_time);
    }

    falcon_sensorhub_sensor_data_test_flag_set(false);
}

void sleep_execute_shell_cmd(sleep_cmd_type_t cmd)
{
    switch (cmd) {
        case SLEEP_CMD_START:
            SLEEP_LOGD("SLEEP_CMD_START");
            falcon_sensorhub_sensor_data_test_flag_set(true);
            save_active_posture_data_task(DATA_MANAGER_ACTIVITY_TYPE_LIGHTSLEEP, pmic_rtc_get_utc_sec());
            break;
        case SLEEP_CMD_STOP:
            SLEEP_LOGD("SLEEP_CMD_STOP");
            falcon_sensorhub_sensor_data_test_flag_set(false);
            save_active_posture_data_task(DATA_MANAGER_ACTIVITY_TYPE_STATIC, pmic_rtc_get_utc_sec());
            break;
        case SLEEP_CMD_GET_STATUS: {
            SLEEP_LOGD("SLEEP_CMD_GET_STATUS");
            SLEEP_LOGI("sleep status = %d", is_sleep_recording(&g_sleep_manager) ? 1: 0);
#ifdef CONFIG_HR
            SLEEP_LOGI("is offwrist = %d", wear_watch_is_offwrist() ? 1: 0);
#endif
            SLEEP_LOGI("Hal_Charger_Get_Status = %d", Hal_Charger_Get_Status() ? 1: 0);
            SLEEP_LOGI("sleep_start_permit_get = %d", sleep_start_permit_get() ? 1: 0);
            SLEEP_LOGI("monitor_is_on = %d", monitor_is_on() ? 1: 0);
            SLEEP_LOGI("Hal_Rtc_Is_App_Time_Sync = %d", Hal_Rtc_Is_App_Time_Sync() ? 1: 0);
            uint32_t utc_seconds = pmic_rtc_get_utc_sec();
            uint32_t today_utc_zero = get_today_utc_zero_sec_timestamps();
            SLEEP_LOGI("today_utc_zero %d utc_time %d", today_utc_zero, utc_seconds);
            sleep_setting_info_t *sleep_setting_info = get_sleep_set_info();
            SLEEP_LOGI("sleep_setting_info start_hour %02d start_min %02d; end_hour %02d end_min %02d ideal_time_en %d",
                sleep_setting_info->start_hour, sleep_setting_info->start_min, sleep_setting_info->end_hour, sleep_setting_info->end_min, g_sleep_set_info.ideal_time_en);
            sleep_param_t *sleep_param = get_sleep_param();
            SLEEP_LOGI("sleep_param min %d max %d max_deep %d day_merge %d night_merge %d no_merge_period_s %d",
                sleep_param->sleep_min_duration_s,
                sleep_param->sleep_max_duration_s,
                sleep_param->sleep_max_deep_durations_s,
                sleep_param->sleep_day_merge_threshold_s,
                sleep_param->sleep_night_merge_threshold_s,
                sleep_param->sleep_no_merge_period_s);
            break;
        }
        case SLEEP_CMD_FAKE_DATA:
            SLEEP_LOGD("SLEEP_CMD_FAKE_DATA");
            sensorhub_sleep_data_gen_test((void *)sleep_test_data2, sizeof(sleep_test_data2) / sizeof(sleep_test_data2[0]));
            break;
        case SLEEP_CMD_SHOW_SHUB_DATA:
            SLEEP_LOGD("SLEEP_CMD_SHOW_SHUB_DATA");
            for (uint32_t i = 0; i < g_sleep_manager.state_records.count; i++) {
                SLEEP_LOGD("->> state %d, time %d\n", g_sleep_manager.state_records.records[i].state, g_sleep_manager.state_records.records[i].time);
            }
            sleep_ui_print_all_segments(&g_sleep_manager);
            break;
        default:
            SLEEP_LOGE("Unknown sleep command: %d\n", cmd);
            break;
    }
}

sleep_error_t get_sleep_data_ptr(rpc_shub_sleep_data_t *sleep_data)
{
    return sleep_manager_get_sleep_info(&g_sleep_manager, sleep_data);
}

void send_sleep_data_to_ap(void)
{
    if (sensorhub_rpc_send_sleep_data() == 0) {
        sleep_manager_clear_all_records(&g_sleep_manager);
    }
}

int sensorhub_sync_sleep_data_during_setup(rpc_shub_sleep_data_t *sleep_data)
{
    SLEEP_LOGD(": setup data");
    if (!g_sleep_manager.is_initialized) {
        sleep_manager_init(&g_sleep_manager);
    }
    return sleep_manager_sync_sleep_data_during_setup(&g_sleep_manager, sleep_data);
}

void terminate_sleep_on_low_battery_or_shutdown(void)
{
    uint32_t timestamp = pmic_rtc_get_utc_sec();

    SLEEP_LOGD("data = %d, timestamp = %d", DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END, timestamp);
    save_active_posture_data_task(DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END, timestamp);
}

void ui_out_of_sleep_event(void)
{
    uint32_t timestamp = pmic_rtc_get_utc_sec();

    SLEEP_LOGD("data = %d, timestamp = %d", DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END, timestamp);
    save_active_posture_data_task(DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END, timestamp);
}

void check_sleep_data_update(void)
{
    SLEEP_LOGD(": check");
    if (sleep_manager_has_new_data(&g_sleep_manager)) {
        send_sleep_data_to_ap();
    }
    else {
        SLEEP_LOGD("Sleep data has not been updated");
    }
}

bool is_sleep(void)
{
    return is_sleep_recording(&g_sleep_manager);
}

void sensorhub_sync_sleep_param(sleep_param_t *sleep_param)
{
    SLEEP_LOGD(": sync sleep param");
    sleep_param_init(sleep_param);
}

#endif
