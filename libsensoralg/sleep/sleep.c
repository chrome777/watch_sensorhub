/*
 * 1. 睡眠模块不用 sleep_mutex，靠原子状态机 sleep_state 移交活链所有权（SLEEP_STATE_RESTORING / IDLE / BUSY / SHUTTING_DOWN）：
 *    - 恢复期（RESTORING）：rpc_response 线程独占活链，直接收帧并执行 END；sensorhub 线程不读写活链、不发同步。
 *    - 运行期：sensorhub 线程 CAS 取得 BUSY 后读写活链，用完置回 IDLE；取不到 BUSY 的输入暂存到 sleep_held_inputs，只在 flush_unsynced_sleep_data 中按到达顺序放行。
 *    - 关机期（SHUTTING_DOWN）：terminate_sleep_on_low_battery_or_shutdown 在 rpc_response 线程 CAS 抢占，原地输入 PERSISTENT_MODE_SLEEP_END（97）并同步给 MCU；sensorhub 正忙（BUSY）时最多等 10 ms，超时放弃本次；恢复期或已关机则直接跳过。关机期不 flush，暂存的输入不再处理。
 *    - rpc_response 线程不直接读写运行期状态：synctime、shell 命令、UI 退出睡眠等异步入口只经 send_event_to_sensorhub 转发。
 * 2. 删除与同步分开：删除不主动发同步，结果由下一轮同步的 START / UPDATE 带给 MCU；同步要立即，触发源见 flush_unsynced_sleep_data 的注释。
 *    删除时机：过期删除要求开机满 1 小时（用户可能每天关机，按 1 天算永远删不掉）；收到 synctime 时删除，抢不到 BUSY 则这次不删；
 *    数据输入入口在开机满 1 小时后每 24 小时做一次 7 天兜底（synctime=0）；亮屏、补发、关机低电不删。删除的保留范围见 sleep_manager.c。
 * 3. synctime 是 MCU 在睡眠数据上传服务器成功、索引时间写入 sync_time.dat 之后回报的时间，不是本地落盘时间；shub→MCU 同步成功不代表已有 synctime。
 * 4. 睡眠假数据测试（SLEEP_CMD_FAKE_DATA）回放 10 天，每天一段夜间睡眠和一段小睡，共 20 段（2025-08-22 晚至 2025-09-01）。
 *    add_time 从 0 开始逐次累加 24 小时，直到末条样本不早于今天本地零点；保持原始时分，允许当天未来数据。
 *    夜间样本条数、起止时间和阶段分布随机生成后固定，便于重复对照；分段不重叠，相邻输入时间严格大于 3 分钟。
 *    所有分段均含深睡且符合默认时长限制；覆盖四阶段、不同次数夜醒、30/31 分钟小睡，以及充电/脱腕/持久模式结束。
 *    MCU 侧先清空旧 *_activity.dat 并复位写时间与落盘水位；shub 重建管理器后连续输入，期间不重置、不主动清理过期数据。
 *    shortcut: 回放不推进 RTC 或开机时长，也不模拟佩戴检测；7 天兜底仍由运行期清理入口触发，跨日调度需另做时间模拟。
 *
 * 关键流程：
 * - 恢复收尾 sensorhub_finish_sleep_restore（rpc_response 线程）：sleep_manager_finish_restore -> sleep_state 置 IDLE -> 发 EVENT_SENSORHUB_SYNC_SLEEP_DISPLAY_PAGE_TO_AP。
 * - flush_unsynced_sleep_data（sensorhub 线程，由恢复收尾、亮屏、请求睡眠页触发）：放行暂存输入 -> 刷新 sleep_type -> 有新数据则 sleep_sync_send。
 * - 失败处理：sleep_sync_send 失败不重试、不设重试定时器，等下一次同步触发；持续失败通过日志暴露。
 * - 睡眠结束 -> 同步给 MCU -> MCU 上传服务器 -> 更新索引时间并落盘 -> 回报 synctime -> 管理器删除过期数据。
 */

#ifdef CONFIG_ALG_SLEEP_INTEGRATION

#define TEMP 0
#define FALCON_SAVE_MORE_DAT_ONCE 1

/*********************
*      INCLUDES
*********************/
#include "sleep.h"
#include "sleep_utils.h"
#include "sleep_log.h"
#include "lv_ll.h"
#include <stdatomic.h>
#include <stdlib.h>
#include "sensorhub.h"
#include "sensor_heartrate_api.h"
#include "sensorhub_rpc.h"
#include "sensorhub_rpc_client.h"
#include "sensorhub_common_interface.h"

static sleep_manager_t g_sleep_manager = { 0 };
#define SLEEP_SHUTDOWN_WAIT_MS 10

/* 睡眠模块生命周期状态：统一管理恢复期、运行期（空闲/忙）与关机期的活链所有权。 */
typedef enum {
    SLEEP_STATE_RESTORING = 0,   /* 开机恢复期：rpc_response 独占活链，sensorhub 暂存输入 */
    SLEEP_STATE_IDLE,         /* 运行期空闲：归 sensorhub 线程 */
    SLEEP_STATE_BUSY,    /* 运行期忙：sensorhub 线程正在读写活链 */
    SLEEP_STATE_SHUTTING_DOWN,   /* 关机期：rpc_response 独占活链，sensorhub 丢弃输入 */
} sleep_lifecycle_state_t;

static atomic_int sleep_state;
static lv_ll_t sleep_held_inputs;

static bool sleep_state_try_acquire_busy(void)
{
    int expected = SLEEP_STATE_IDLE;
    return atomic_compare_exchange_strong_explicit(&sleep_state, &expected,
                                                   SLEEP_STATE_BUSY,
                                                   memory_order_acquire,
                                                   memory_order_acquire);
}

static void sleep_state_release_busy(void)
{
    atomic_store_explicit(&sleep_state, SLEEP_STATE_IDLE, memory_order_release);
}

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

    seconds_to_time(clock_, &clk);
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
/* 开机恢复期间暂存输入：data、timestamp 原样保存，恢复结束后按到达顺序重新输入。 */
static void sleep_stash_input(uint32_t data, uint32_t timestamp)
{
    sleep_state_record_t *held = _lv_ll_ins_tail(&sleep_held_inputs);
    if (!held) {
        SLEEP_LOGE("sleep restore stash input failed: data %u timestamp %u", (unsigned)data, (unsigned)timestamp);
        return;
    }
    held->state = (uint8_t)data;
    held->time = timestamp;
}

/*
 * 睡眠状态入口，基本3分钟进来一次
 */
static void process_active_posture_data(uint32_t data, uint32_t timestamp)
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

static bool sleep_remove_expired_data(uint32_t synctime)
{
    if (sasos_ztimer_now(SASOS_ZTIMER_SEC) <= SEC_IN_ONE_HOUR) {
        return false;
    }
    sleep_manager_remove_expired_data(&g_sleep_manager, pmic_rtc_get_utc_sec(), synctime);
    return true;
}

/* 开机满 1 小时后，每隔 24 小时执行一次 7 天兜底过期清理（不依赖 MCU 回报 synctime）。 */
static void sleep_try_daily_fallback_expiry_cleanup(void)
{
    static uint32_t last_expiry_check_uptime;
    uint32_t uptime = sasos_ztimer_now(SASOS_ZTIMER_SEC);

    if (last_expiry_check_uptime != 0 && uptime - last_expiry_check_uptime < SEC_IN_ONE_DAY) {
        return;
    }
    if (sleep_remove_expired_data(0)) {
        last_expiry_check_uptime = uptime;
    }
}

void save_active_posture_data_task(uint32_t data, uint32_t timestamp)
{
    if (!sleep_state_try_acquire_busy()) {
        sleep_stash_input(data, timestamp);
        return;
    }

    sleep_try_daily_fallback_expiry_cleanup();
    process_active_posture_data(data, timestamp);
    sleep_state_release_busy();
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

/* 原始样本时间（UTC+8）；回放仅平移日期，时分秒不变。 */
static const sleep_state_point_t sleep_test_data3[] =
{
    /* 第 1 天：夜间睡眠，27 条输入，起止跨度 618 分钟。 */
    { 1755869160,   9 }, /* 2025-08-22 21:26:00 */
    { 1755870420,   7 }, /* 2025-08-22 21:47:00 */
    { 1755871920,   8 }, /* 2025-08-22 22:12:00 */
    { 1755872820,  10 }, /* 2025-08-22 22:27:00 */
    { 1755874500,   9 }, /* 2025-08-22 22:55:00 */
    { 1755876060,   7 }, /* 2025-08-22 23:21:00 */
    { 1755877320,   9 }, /* 2025-08-22 23:42:00 */
    { 1755879060,  10 }, /* 2025-08-23 00:11:00 */
    { 1755881400,   8 }, /* 2025-08-23 00:50:00 */
    { 1755882420,   9 }, /* 2025-08-23 01:07:00 */
    { 1755884400,   8 }, /* 2025-08-23 01:40:00 */
    { 1755886020,   9 }, /* 2025-08-23 02:07:00 */
    { 1755887100,   8 }, /* 2025-08-23 02:25:00 */
    { 1755889080,   7 }, /* 2025-08-23 02:58:00 */
    { 1755889920,  10 }, /* 2025-08-23 03:12:00 */
    { 1755892200,   8 }, /* 2025-08-23 03:50:00 */
    { 1755894480,   9 }, /* 2025-08-23 04:28:00 */
    { 1755895500,   8 }, /* 2025-08-23 04:45:00 */
    { 1755896760,  10 }, /* 2025-08-23 05:06:00 */
    { 1755897480,   7 }, /* 2025-08-23 05:18:00 */
    { 1755898620,   8 }, /* 2025-08-23 05:37:00 */
    { 1755899520,   9 }, /* 2025-08-23 05:52:00 */
    { 1755900720,   8 }, /* 2025-08-23 06:12:00 */
    { 1755901560,   9 }, /* 2025-08-23 06:26:00 */
    { 1755902580,   8 }, /* 2025-08-23 06:43:00 */
    { 1755904260,   9 }, /* 2025-08-23 07:11:00 */
    { 1755906240,   0 }, /* 2025-08-23 07:44:00 */

    /* 第 1 天：小睡，起止跨度 30 分钟。 */
    { 1755923400,   9 }, /* 2025-08-23 12:30:00 */
    { 1755923700,  10 }, /* 2025-08-23 12:35:00 */
    { 1755924300,   9 }, /* 2025-08-23 12:45:00 */
    { 1755924900,   8 }, /* 2025-08-23 12:55:00 */
    { 1755925200,   0 }, /* 2025-08-23 13:00:00 */

    /* 第 2 天：夜间睡眠，26 条输入，起止跨度 519 分钟。 */
    { 1755959100,   9 }, /* 2025-08-23 22:25:00 */
    { 1755960240,   8 }, /* 2025-08-23 22:44:00 */
    { 1755962040,   7 }, /* 2025-08-23 23:14:00 */
    { 1755963360,   9 }, /* 2025-08-23 23:36:00 */
    { 1755964200,   7 }, /* 2025-08-23 23:50:00 */
    { 1755965220,   9 }, /* 2025-08-24 00:07:00 */
    { 1755966420,  10 }, /* 2025-08-24 00:27:00 */
    { 1755967560,   9 }, /* 2025-08-24 00:46:00 */
    { 1755968400,  10 }, /* 2025-08-24 01:00:00 */
    { 1755969360,   7 }, /* 2025-08-24 01:16:00 */
    { 1755970440,   8 }, /* 2025-08-24 01:34:00 */
    { 1755971580,  10 }, /* 2025-08-24 01:53:00 */
    { 1755972660,   9 }, /* 2025-08-24 02:11:00 */
    { 1755974160,   7 }, /* 2025-08-24 02:36:00 */
    { 1755975480,   9 }, /* 2025-08-24 02:58:00 */
    { 1755977280,  10 }, /* 2025-08-24 03:28:00 */
    { 1755978720,   8 }, /* 2025-08-24 03:52:00 */
    { 1755979320,  10 }, /* 2025-08-24 04:02:00 */
    { 1755980820,   9 }, /* 2025-08-24 04:27:00 */
    { 1755982560,   8 }, /* 2025-08-24 04:56:00 */
    { 1755984180,   9 }, /* 2025-08-24 05:23:00 */
    { 1755985800,  10 }, /* 2025-08-24 05:50:00 */
    { 1755986400,   9 }, /* 2025-08-24 06:00:00 */
    { 1755987780,   8 }, /* 2025-08-24 06:23:00 */
    { 1755988740,  10 }, /* 2025-08-24 06:39:00 */
    { 1755990240,   0 }, /* 2025-08-24 07:04:00 */

    /* 第 2 天：小睡，起止跨度 31 分钟。 */
    { 1756011900,   9 }, /* 2025-08-24 13:05:00 */
    { 1756012200,  10 }, /* 2025-08-24 13:10:00 */
    { 1756012800,   9 }, /* 2025-08-24 13:20:00 */
    { 1756013220,   8 }, /* 2025-08-24 13:27:00 */
    { 1756013520,   9 }, /* 2025-08-24 13:32:00 */
    { 1756013760,   0 }, /* 2025-08-24 13:36:00 */

    /* 第 3 天：夜间睡眠，13 条输入，起止跨度 477 分钟。 */
    { 1756052460,   9 }, /* 2025-08-25 00:21:00 */
    { 1756054320,  10 }, /* 2025-08-25 00:52:00 */
    { 1756056960,   9 }, /* 2025-08-25 01:36:00 */
    { 1756059180,  10 }, /* 2025-08-25 02:13:00 */
    { 1756061220,   8 }, /* 2025-08-25 02:47:00 */
    { 1756063020,   9 }, /* 2025-08-25 03:17:00 */
    { 1756066380,   8 }, /* 2025-08-25 04:13:00 */
    { 1756069680,   9 }, /* 2025-08-25 05:08:00 */
    { 1756073220,  10 }, /* 2025-08-25 06:07:00 */
    { 1756074540,   8 }, /* 2025-08-25 06:29:00 */
    { 1756077480,   9 }, /* 2025-08-25 07:18:00 */
    { 1756079820,   8 }, /* 2025-08-25 07:57:00 */
    { 1756081080, 209 }, /* 2025-08-25 08:18:00 */

    /* 第 3 天：小睡，起止跨度 40 分钟。 */
    { 1756096800,  10 }, /* 2025-08-25 12:40:00 */
    { 1756097400,   9 }, /* 2025-08-25 12:50:00 */
    { 1756098300,   8 }, /* 2025-08-25 13:05:00 */
    { 1756098600,   9 }, /* 2025-08-25 13:10:00 */
    { 1756099200,   0 }, /* 2025-08-25 13:20:00 */

    /* 第 4 天：夜间睡眠，14 条输入，起止跨度 605 分钟。 */
    { 1756131360,  10 }, /* 2025-08-25 22:16:00 */
    { 1756135140,   9 }, /* 2025-08-25 23:19:00 */
    { 1756137660,   8 }, /* 2025-08-26 00:01:00 */
    { 1756141380,  10 }, /* 2025-08-26 01:03:00 */
    { 1756143240,   9 }, /* 2025-08-26 01:34:00 */
    { 1756145340,   8 }, /* 2025-08-26 02:09:00 */
    { 1756147620,   9 }, /* 2025-08-26 02:47:00 */
    { 1756149120,  10 }, /* 2025-08-26 03:12:00 */
    { 1756151700,   9 }, /* 2025-08-26 03:55:00 */
    { 1756155300,   8 }, /* 2025-08-26 04:55:00 */
    { 1756158000,   9 }, /* 2025-08-26 05:40:00 */
    { 1756160700,   8 }, /* 2025-08-26 06:25:00 */
    { 1756164180,   9 }, /* 2025-08-26 07:23:00 */
    { 1756167660,   0 }, /* 2025-08-26 08:21:00 */

    /* 第 4 天：小睡，起止跨度 45 分钟。 */
    { 1756188000,   9 }, /* 2025-08-26 14:00:00 */
    { 1756188600,  10 }, /* 2025-08-26 14:10:00 */
    { 1756189200,   9 }, /* 2025-08-26 14:20:00 */
    { 1756189800,   7 }, /* 2025-08-26 14:30:00 */
    { 1756190040,   9 }, /* 2025-08-26 14:34:00 */
    { 1756190700,   0 }, /* 2025-08-26 14:45:00 */

    /* 第 5 天：夜间睡眠，25 条输入，起止跨度 599 分钟。 */
    { 1756215720,  10 }, /* 2025-08-26 21:42:00 */
    { 1756216680,   8 }, /* 2025-08-26 21:58:00 */
    { 1756217460,  10 }, /* 2025-08-26 22:11:00 */
    { 1756218900,   7 }, /* 2025-08-26 22:35:00 */
    { 1756219620,  10 }, /* 2025-08-26 22:47:00 */
    { 1756221900,   8 }, /* 2025-08-26 23:25:00 */
    { 1756222620,  10 }, /* 2025-08-26 23:37:00 */
    { 1756224060,   8 }, /* 2025-08-27 00:01:00 */
    { 1756226100,   9 }, /* 2025-08-27 00:35:00 */
    { 1756227840,   8 }, /* 2025-08-27 01:04:00 */
    { 1756230060,   9 }, /* 2025-08-27 01:41:00 */
    { 1756230960,  10 }, /* 2025-08-27 01:56:00 */
    { 1756231740,   9 }, /* 2025-08-27 02:09:00 */
    { 1756233600,  10 }, /* 2025-08-27 02:40:00 */
    { 1756235400,   9 }, /* 2025-08-27 03:10:00 */
    { 1756236720,   8 }, /* 2025-08-27 03:32:00 */
    { 1756237680,   9 }, /* 2025-08-27 03:48:00 */
    { 1756239420,  10 }, /* 2025-08-27 04:17:00 */
    { 1756241160,   9 }, /* 2025-08-27 04:46:00 */
    { 1756243260,  10 }, /* 2025-08-27 05:21:00 */
    { 1756245420,   9 }, /* 2025-08-27 05:57:00 */
    { 1756246380,  10 }, /* 2025-08-27 06:13:00 */
    { 1756247940,   8 }, /* 2025-08-27 06:39:00 */
    { 1756249800,   9 }, /* 2025-08-27 07:10:00 */
    { 1756251660, 109 }, /* 2025-08-27 07:41:00 */

    /* 第 5 天：小睡，起止跨度 50 分钟。 */
    { 1756271400,   9 }, /* 2025-08-27 13:10:00 */
    { 1756272000,  10 }, /* 2025-08-27 13:20:00 */
    { 1756273200,   9 }, /* 2025-08-27 13:40:00 */
    { 1756273800,   8 }, /* 2025-08-27 13:50:00 */
    { 1756274400,   0 }, /* 2025-08-27 14:00:00 */

    /* 第 6 天：夜间睡眠，16 条输入，起止跨度 551 分钟。 */
    { 1756302240,   9 }, /* 2025-08-27 21:44:00 */
    { 1756305120,  10 }, /* 2025-08-27 22:32:00 */
    { 1756307520,   9 }, /* 2025-08-27 23:12:00 */
    { 1756309560,   8 }, /* 2025-08-27 23:46:00 */
    { 1756311540,  10 }, /* 2025-08-28 00:19:00 */
    { 1756314360,   9 }, /* 2025-08-28 01:06:00 */
    { 1756317840,  10 }, /* 2025-08-28 02:04:00 */
    { 1756319580,   8 }, /* 2025-08-28 02:33:00 */
    { 1756321380,   9 }, /* 2025-08-28 03:03:00 */
    { 1756323840,  10 }, /* 2025-08-28 03:44:00 */
    { 1756324980,   9 }, /* 2025-08-28 04:03:00 */
    { 1756326000,   8 }, /* 2025-08-28 04:20:00 */
    { 1756327140,  10 }, /* 2025-08-28 04:39:00 */
    { 1756329900,   8 }, /* 2025-08-28 05:25:00 */
    { 1756332180,  10 }, /* 2025-08-28 06:03:00 */
    { 1756335300,  97 }, /* 2025-08-28 06:55:00 */

    /* 第 6 天：小睡，起止跨度 60 分钟。 */
    { 1756353600,   9 }, /* 2025-08-28 12:00:00 */
    { 1756354200,  10 }, /* 2025-08-28 12:10:00 */
    { 1756355100,   9 }, /* 2025-08-28 12:25:00 */
    { 1756355700,   7 }, /* 2025-08-28 12:35:00 */
    { 1756356000,   9 }, /* 2025-08-28 12:40:00 */
    { 1756356300,   8 }, /* 2025-08-28 12:45:00 */
    { 1756356600,   9 }, /* 2025-08-28 12:50:00 */
    { 1756357200,   0 }, /* 2025-08-28 13:00:00 */

    /* 第 7 天：夜间睡眠，17 条输入，起止跨度 369 分钟。 */
    { 1756397100,  10 }, /* 2025-08-29 00:05:00 */
    { 1756399200,   9 }, /* 2025-08-29 00:40:00 */
    { 1756400700,  10 }, /* 2025-08-29 01:05:00 */
    { 1756401840,   9 }, /* 2025-08-29 01:24:00 */
    { 1756403700,   7 }, /* 2025-08-29 01:55:00 */
    { 1756404780,   9 }, /* 2025-08-29 02:13:00 */
    { 1756406520,   8 }, /* 2025-08-29 02:42:00 */
    { 1756407600,   9 }, /* 2025-08-29 03:00:00 */
    { 1756409280,   8 }, /* 2025-08-29 03:28:00 */
    { 1756411320,   9 }, /* 2025-08-29 04:02:00 */
    { 1756412700,   8 }, /* 2025-08-29 04:25:00 */
    { 1756414200,  10 }, /* 2025-08-29 04:50:00 */
    { 1756415340,   9 }, /* 2025-08-29 05:09:00 */
    { 1756416120,  10 }, /* 2025-08-29 05:22:00 */
    { 1756417440,   9 }, /* 2025-08-29 05:44:00 */
    { 1756418040,   7 }, /* 2025-08-29 05:54:00 */
    { 1756419240,   0 }, /* 2025-08-29 06:14:00 */

    /* 第 7 天：小睡，起止跨度 75 分钟。 */
    { 1756448400,   9 }, /* 2025-08-29 14:20:00 */
    { 1756449000,  10 }, /* 2025-08-29 14:30:00 */
    { 1756450200,   9 }, /* 2025-08-29 14:50:00 */
    { 1756450800,   8 }, /* 2025-08-29 15:00:00 */
    { 1756451400,   7 }, /* 2025-08-29 15:10:00 */
    { 1756452000,   9 }, /* 2025-08-29 15:20:00 */
    { 1756452900,   0 }, /* 2025-08-29 15:35:00 */

    /* 第 8 天：夜间睡眠，22 条输入，起止跨度 641 分钟。 */
    { 1756474020,   9 }, /* 2025-08-29 21:27:00 */
    { 1756476420,   8 }, /* 2025-08-29 22:07:00 */
    { 1756478100,  10 }, /* 2025-08-29 22:35:00 */
    { 1756480620,   7 }, /* 2025-08-29 23:17:00 */
    { 1756482060,  10 }, /* 2025-08-29 23:41:00 */
    { 1756484340,   8 }, /* 2025-08-30 00:19:00 */
    { 1756486500,  10 }, /* 2025-08-30 00:55:00 */
    { 1756487640,   9 }, /* 2025-08-30 01:14:00 */
    { 1756488840,  10 }, /* 2025-08-30 01:34:00 */
    { 1756491060,   8 }, /* 2025-08-30 02:11:00 */
    { 1756493400,   9 }, /* 2025-08-30 02:50:00 */
    { 1756495920,   8 }, /* 2025-08-30 03:32:00 */
    { 1756498320,  10 }, /* 2025-08-30 04:12:00 */
    { 1756500480,   8 }, /* 2025-08-30 04:48:00 */
    { 1756501620,   9 }, /* 2025-08-30 05:07:00 */
    { 1756504080,  10 }, /* 2025-08-30 05:48:00 */
    { 1756505640,   8 }, /* 2025-08-30 06:14:00 */
    { 1756506540,   9 }, /* 2025-08-30 06:29:00 */
    { 1756507680,  10 }, /* 2025-08-30 06:48:00 */
    { 1756510020,   9 }, /* 2025-08-30 07:27:00 */
    { 1756510800,   8 }, /* 2025-08-30 07:40:00 */
    { 1756512480,   0 }, /* 2025-08-30 08:08:00 */

    /* 第 8 天：小睡，起止跨度 35 分钟。 */
    { 1756529400,   9 }, /* 2025-08-30 12:50:00 */
    { 1756529700,  10 }, /* 2025-08-30 12:55:00 */
    { 1756530600,   9 }, /* 2025-08-30 13:10:00 */
    { 1756531200,   8 }, /* 2025-08-30 13:20:00 */
    { 1756531500,   0 }, /* 2025-08-30 13:25:00 */

    /* 第 9 天：夜间睡眠，15 条输入，起止跨度 534 分钟。 */
    { 1756561380,   9 }, /* 2025-08-30 21:43:00 */
    { 1756564140,  10 }, /* 2025-08-30 22:29:00 */
    { 1756566720,   9 }, /* 2025-08-30 23:12:00 */
    { 1756568940,   8 }, /* 2025-08-30 23:49:00 */
    { 1756570620,   9 }, /* 2025-08-31 00:17:00 */
    { 1756572960,  10 }, /* 2025-08-31 00:56:00 */
    { 1756574220,   9 }, /* 2025-08-31 01:17:00 */
    { 1756576200,   8 }, /* 2025-08-31 01:50:00 */
    { 1756579140,   9 }, /* 2025-08-31 02:39:00 */
    { 1756580340,   8 }, /* 2025-08-31 02:59:00 */
    { 1756581480,   9 }, /* 2025-08-31 03:18:00 */
    { 1756584120,   8 }, /* 2025-08-31 04:02:00 */
    { 1756587600,  10 }, /* 2025-08-31 05:00:00 */
    { 1756590000,   9 }, /* 2025-08-31 05:40:00 */
    { 1756593420,   0 }, /* 2025-08-31 06:37:00 */

    /* 第 9 天：小睡，起止跨度 45 分钟。 */
    { 1756618800,  10 }, /* 2025-08-31 13:40:00 */
    { 1756619700,   9 }, /* 2025-08-31 13:55:00 */
    { 1756620300,   8 }, /* 2025-08-31 14:05:00 */
    { 1756620900,   9 }, /* 2025-08-31 14:15:00 */
    { 1756621500,   0 }, /* 2025-08-31 14:25:00 */

    /* 第 10 天：夜间睡眠，29 条输入，起止跨度 629 分钟。 */
    { 1756648740,  10 }, /* 2025-08-31 21:59:00 */
    { 1756650600,   9 }, /* 2025-08-31 22:30:00 */
    { 1756652220,   8 }, /* 2025-08-31 22:57:00 */
    { 1756653900,   9 }, /* 2025-08-31 23:25:00 */
    { 1756655400,  10 }, /* 2025-08-31 23:50:00 */
    { 1756656900,   8 }, /* 2025-09-01 00:15:00 */
    { 1756658160,   9 }, /* 2025-09-01 00:36:00 */
    { 1756659060,  10 }, /* 2025-09-01 00:51:00 */
    { 1756659780,   8 }, /* 2025-09-01 01:03:00 */
    { 1756660800,   9 }, /* 2025-09-01 01:20:00 */
    { 1756662420,   7 }, /* 2025-09-01 01:47:00 */
    { 1756663140,   8 }, /* 2025-09-01 01:59:00 */
    { 1756664580,   9 }, /* 2025-09-01 02:23:00 */
    { 1756666200,   8 }, /* 2025-09-01 02:50:00 */
    { 1756667280,   9 }, /* 2025-09-01 03:08:00 */
    { 1756668600,   8 }, /* 2025-09-01 03:30:00 */
    { 1756669980,   9 }, /* 2025-09-01 03:53:00 */
    { 1756670700,   8 }, /* 2025-09-01 04:05:00 */
    { 1756672380,   9 }, /* 2025-09-01 04:33:00 */
    { 1756674300,  10 }, /* 2025-09-01 05:05:00 */
    { 1756676340,   7 }, /* 2025-09-01 05:39:00 */
    { 1756677060,   8 }, /* 2025-09-01 05:51:00 */
    { 1756679040,   9 }, /* 2025-09-01 06:24:00 */
    { 1756680600,   8 }, /* 2025-09-01 06:50:00 */
    { 1756682160,   9 }, /* 2025-09-01 07:16:00 */
    { 1756682760,   8 }, /* 2025-09-01 07:26:00 */
    { 1756683660,   9 }, /* 2025-09-01 07:41:00 */
    { 1756684380,  10 }, /* 2025-09-01 07:53:00 */
    { 1756686480,   0 }, /* 2025-09-01 08:28:00 */

    /* 第 10 天：小睡，起止跨度 50 分钟。 */
    { 1756702800,   9 }, /* 2025-09-01 13:00:00 */
    { 1756703700,  10 }, /* 2025-09-01 13:15:00 */
    { 1756704900,   9 }, /* 2025-09-01 13:35:00 */
    { 1756705800,   0 }, /* 2025-09-01 13:50:00 */
};

static void sensorhub_sleep_data_gen_test(const sleep_state_point_t *test_data, uint32_t count)
{
    if ((NULL == test_data) || (count == 0)) {
        SLEEP_LOGE("sleep fake rejected: data=%p count=%u", (const void *)test_data, (unsigned)count);
        return;
    }
    if (!sleep_state_try_acquire_busy()) {
        SLEEP_LOGW("sleep fake data skipped: state=%d",
                   atomic_load_explicit(&sleep_state, memory_order_acquire));
        return;
    }

    uint32_t utc_seconds = pmic_rtc_get_utc_sec();
    uint32_t today_utc_zero = get_today_utc_zero_sec_timestamps();
    uint32_t add_time = 0;
    while (test_data[count - 1].timestamp + add_time < today_utc_zero) {
        add_time += SEC_IN_ONE_DAY;
    }
    SLEEP_LOGI("sleep fake begin: days=10 inputs=%u from=%u to=%u rtc=%u",
               (unsigned)count, (unsigned)(test_data[0].timestamp + add_time),
               (unsigned)(test_data[count - 1].timestamp + add_time), (unsigned)utc_seconds);

    sleep_manager_destroy(&g_sleep_manager);
    falcon_sensorhub_sensor_data_test_flag_set(true);
    for (uint32_t i = 0; i < count; i++) {
        process_active_posture_data(test_data[i].state, test_data[i].timestamp + add_time);
    }

    falcon_sensorhub_sensor_data_test_flag_set(false);
    SLEEP_LOGI("sleep fake done: records=%u segments=%u pending=%u",
               (unsigned)g_sleep_manager.records.total_item_count,
               (unsigned)g_sleep_manager.segments.total_item_count,
               (unsigned)sleep_manager_has_new_data(&g_sleep_manager));
    sleep_state_release_busy();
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
            SLEEP_LOGI("sleep_param min %d max %d max_deep %d day_merge %d night_merge %d",
                sleep_param->sleep_min_duration_s,
                sleep_param->sleep_max_duration_s,
                sleep_param->sleep_max_deep_durations_s,
                sleep_param->sleep_day_merge_threshold_s,
                sleep_param->sleep_night_merge_threshold_s);
            break;
        }
        case SLEEP_CMD_FAKE_DATA:
            SLEEP_LOGD("SLEEP_CMD_FAKE_DATA");
            sensorhub_sleep_data_gen_test(sleep_test_data3, sizeof(sleep_test_data3) / sizeof(sleep_test_data3[0]));
            break;
        case SLEEP_CMD_SHOW_SHUB_DATA:
            SLEEP_LOGD("SLEEP_CMD_SHOW_SHUB_DATA");
            if (!sleep_state_try_acquire_busy()) {
                SLEEP_LOGW("sleep show shub data skipped: state=%d",
                           atomic_load_explicit(&sleep_state, memory_order_acquire));
                break;
            }
            for (uint32_t i = 0; i < g_sleep_manager.records.total_item_count; i++) {
                const sleep_state_record_t *record = chained_chunk_buffer_get_item(&g_sleep_manager.records, i);
                if (record) {
                    SLEEP_LOGD("->> state %d, time %d\n", record->state, record->time);
                }
            }
            sleep_ui_print_all_segments(&g_sleep_manager);
            sleep_state_release_busy();
            break;
        default:
            SLEEP_LOGE("Unknown sleep command: %d\n", cmd);
            break;
    }
}

/* 在 rpc_response 线程直接写活链：仅在 SLEEP_STATE_RESTORING 期间允许，与 sensorhub 线程无竞争。 */
int sensorhub_receive_sleep_frame(const chained_chunk_buffer_sync_frame_t *frame)
{
    if (atomic_load_explicit(&sleep_state, memory_order_acquire) != SLEEP_STATE_RESTORING) {
        SLEEP_LOGE("sleep restore frame rejected: restore already finished");
        return -1;
    }
    return sleep_receive_frame(frame);
}

/* MCU 帧已由 sleep_receive_frame 直接写入活链；END 时校验、切换为运行态移交所有权，并发 flush 放行暂存输入。 */
int sensorhub_finish_sleep_restore(void)
{
    int ret;
    if (atomic_load_explicit(&sleep_state, memory_order_acquire) != SLEEP_STATE_RESTORING) {
        SLEEP_LOGE("sleep restore end but restore already finished");
        return -1;
    }
    ret = sleep_manager_finish_restore(&g_sleep_manager);
    atomic_store_explicit(&sleep_state, SLEEP_STATE_IDLE, memory_order_release);

    send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_SLEEP_DISPLAY_PAGE_TO_AP, 0);
    if (ret != SLEEP_ERROR_OK) {
        SLEEP_LOGE("sleep restore check failed: %d, MCU history dropped", ret);
        return -1;
    }
    return 0;
}

/* 在 sensorhub 线程执行（由 rpc_response 经 EVENT_SENSORHUB_SLEEP_SET_SYNCTIME 转发）。 */
void sensorhub_set_sleep_synctime(uint32_t synctime)
{
    if (!sleep_state_try_acquire_busy()) {
        return;
    }
    sleep_remove_expired_data(synctime);
    sleep_state_release_busy();
}

/* 在 rpc_response 线程同步执行：通过 CAS 抢占关机态关闭 sensorhub 输入入口，原地输入 97 并同步给 MCU。 */
void terminate_sleep_on_low_battery_or_shutdown(void)
{
    int waited_ms = 0;
    while (true) {
        // 如果 sleep_state 当前正好是 RUNNING，就把它改成 SHUTTING_DOWN 并返回 true（99.99% 的情况）；否则不改，把 sleep_state 的实际值写回 expected 并返回 false。
        int expected = SLEEP_STATE_IDLE;
        if (atomic_compare_exchange_strong_explicit(&sleep_state, &expected,
                                                    SLEEP_STATE_SHUTTING_DOWN,
                                                    memory_order_acq_rel,
                                                    memory_order_acquire)) {
            break;
        }

        // 当前是 SLEEP_STATE_RESTORING（开机还没恢复完就关机）或 SLEEP_STATE_SHUTTING_DOWN（已经关过一次），这两种情况不需要再同步，直接打日志返回。
        if (expected != SLEEP_STATE_BUSY) {
            SLEEP_LOGI("sleep shutdown skipped: state=%d", expected);
            return;
        }
        if (waited_ms >= SLEEP_SHUTDOWN_WAIT_MS) {
            SLEEP_LOGE("sleep shutdown: wait sensorhub busy timeout");
            return;
        }
        sasos_ztimer_sleep(SASOS_ZTIMER_MSEC, 1);
        waited_ms++;
    }

    uint32_t timestamp = pmic_rtc_get_utc_sec();
    SLEEP_LOGD("data = %d, timestamp = %d", DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END, timestamp);
    process_active_posture_data(DATA_MANAGER_ACTIVITY_TYPE_PERSISTENT_MODE_SLEEP_END, timestamp);
}

void ui_out_of_sleep_event(void)
{
    uint32_t timestamp = pmic_rtc_get_utc_sec();

    SLEEP_LOGD("data = %d, timestamp = %d", DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END, timestamp);
    save_active_posture_data_task(DATA_MANAGER_ACTIVITY_TYPE_UI_SLEEP_END, timestamp);
}

/* 恢复结束后按到达顺序重新输入暂存的数据；在 sensorhub 线程调用，此时 sleep_restoring 已为 false，不会再次暂存。 */
static void sleep_drain_held_inputs(void)
{
    sleep_state_record_t *held;
    while ((held = _lv_ll_get_head(&sleep_held_inputs)) != NULL) {
        uint32_t data = held->state;
        uint32_t timestamp = held->time;
        _lv_ll_remove(&sleep_held_inputs, held);
        free(held);
        process_active_posture_data(data, timestamp);
    }
}

/*
 * 立即把没发全的睡眠数据补发给 MCU（有新数据才发），不做删除。触发源：
 * 1. 亮屏：MCU 同步 lcd 状态时（sensorhub_rpc_server.c 的 sensorhub_sync_lcd_status），一亮屏就要看到所有数据。
 * 2. MCU 请求睡眠页：SENSORHUB_RPC_GET_SLEEP_DISPLAY_PAGE。
 *    1~2 都经 EVENT_SENSORHUB_SYNC_SLEEP_DISPLAY_PAGE_TO_AP 事件，由 sensorhub.c 调用本函数。
 * 关机/低电不走这里，由 terminate_sleep_on_low_battery_or_shutdown 经同步事件在 sensorhub 线程记录并补发，不做删除。
 * 睡眠段结束时不走这里，由 sleep_manager 经 ops.sync 调用 sleep_sync_send。
 */
void flush_unsynced_sleep_data(void)
{
    if (!sleep_state_try_acquire_busy()) {
        return;
    }
    sleep_drain_held_inputs();
    sleep_manager_update_sleep_type(&g_sleep_manager);
    if (sleep_manager_has_new_data(&g_sleep_manager)) {
        sleep_sync_send();
    }
    sleep_state_release_busy();
}

void sleep_init(void)
{
    sleep_manager_ops_t ops = {
        .sleep_enter = sensorhub_rpc_enter_sleep_cb,
        .sleep_end = sensorhub_rpc_end_sleep_cb,
        .sync = sleep_sync_send,
        .is_today = is_timestamp_today,
        .in_ideal_time = is_sleep_ideal_time,
        .overlaps_ideal_time = segment_overlaps_sleep_ideal_time,
    };

    sleep_manager_init(&g_sleep_manager);
    /* 开机恢复：MCU 的 START 到 END 之间不接受运行期输入，输入先暂存。 */
    atomic_init(&sleep_state, SLEEP_STATE_RESTORING);
    _lv_ll_init(&sleep_held_inputs, sizeof(sleep_state_record_t));
    sleep_register_slot(SYNC_CHAIN_RECORDS, &g_sleep_manager.records);
    sleep_register_slot(SYNC_CHAIN_SEGMENTS, &g_sleep_manager.segments);
    sleep_manager_register_ops(&ops);
}

bool is_sleep(void)
{
    return is_sleep_recording(&g_sleep_manager);
}

void sensorhub_sync_sleep_param(sleep_param_t *sleep_param)
{
    SLEEP_LOGD(": sync sleep param");
    sleep_param_set(sleep_param);
}

#endif
