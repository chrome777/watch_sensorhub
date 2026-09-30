#include "common_step_counter_api.h"
#include "sensor_algo_api.h"
#include "sensor_activity_recognizer_api.h"
#include "sleep.h"

#ifdef ALGO_SUPPORT_STEP_FUNC
#define CALLBACK_PERIOD_MS_WHEN_LIGHT_OFF  (10 * 60 * 1000);//10min,单位ms
struct sensor_dat_point_t temp_step_data;
#define STEP_BUF_SIZE_MAX    256
#define MAX_STEP_COUNT_IN_SLEEPING 6
static char step_buf[STEP_BUF_SIZE_MAX];
static tsrb_t step_rb;
static struct sensor_dat_point_t step_data;
static SensorDevice *local_dev;
/* total steps counted from 0:00 to sync time, it is today's initial steps */
static uint32_t today_steps_when_sync;
static SensorType cur_sensor_type;
static uint8_t first_enter_flag;
step_counter_algo_context_t step_context;
static int32_t last_sync_step_count;
static int32_t step_count_in_sleeping;
/* 记录上一次timer是按10min还是5s算的周期，下一次计步来了，有可能环境条件改变了，period也换了，period不一样了，就要重新开timer了 */
static uint32_t last_timer_period;
/*
 * 软计步算法输出步数的大致逻辑如下:
 * 假设手表最开始由静止状态到走路状态第一次更新步数是steps步数达到35步，
 * 然后每增加1步更新一次，如果更新到50步的时候做了一个抬腕亮屏动作时间超过1.4s计步器会被切换成idle状态此时candiate会被清零。
 * 那么等到下次步数再更新的时候就是再走35步再更新一次steps，candiate变量清零，然后再开始每增加1步更新。
 * 依次循环。
 */

/*
 * watch_set_lcd_status -> health_wake_up_update_today_data ->
 * if interval is over 1 day, reset_health_today_data() -> today_steps_count = read_today_hours_steps_in_dat()(0:00 ~ current time)
 * health.c, health_set_step_statistics(today_steps_count) to sync steps to today. 超过一天复位计步。从0开始。
 * nanohub_sync_setp_statistics() -> common_sync_step_statistics()
 * input paramter: step is today's initial steps
 */
void common_sync_step_to_algo(uint32_t step)
{
    today_steps_when_sync = step;
    /*
     * common_sync_step_to_algo 过zero和软计步和硬计步切换时候，都已经把step_data清空了，
     * 还有一种情况非亮屏的时候，如果哦10分钟里有计步，还没来得上报，切换到硬计步，就丢了
     */
    memset(&step_data, 0x0, sizeof(struct sensor_dat_point_t));

    /* step detector上报ix=0会出错，需要赋值，step counter上报会重新赋值，不影响 */
    step_data.ix = today_steps_when_sync; //一天的统计值

    /* 硬计步重置 */
    if ((local_dev) && (local_dev->tag == TAG_STEP) && (cur_sensor_type != AsrStepCount_soft && cur_sensor_type != AsrStepStatistics_soft)) {
        sensor_control(local_dev, SENSOR_CTRL_ALGO_CLEAN_UP, NULL);
        sensor_control(local_dev, SENSOR_CTRL_ALGO_INIT, (void *)(int)common_algo_step_counter_out);
    }
    /* 软计步重置 */
    else {
        //sensor_algo_step_clean_up();
        if (step_context.operation_cache != NULL) {
            free(step_context.operation_cache);
            memset(&step_context, 0, sizeof(step_context));

            sensor_algo_step_context_set_default_value(&step_context);
            step_context.operation_cache = malloc(sensor_algo_step_get_operation_cache_size(&step_context));
            step_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
            step_context.context.log_print = printf;
            sensor_algo_step_init(&step_context);
        }
    }
}

/* ui 在抬腕亮屏或者reset当日计步，调用次函数，要转成消息，一个线程异步执行，可省去互斥锁保护 */
void common_sync_step_statistics(uint32_t step)
{
    send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_STEP, step);
}

void common_step_counter_device_register(SensorDevice *dev)
{
    local_dev = dev;
}

/*
 * item->period
 *
 * gtw代码是用计步的算法的中断，中断驱动period，按3s的时间间隔上报一次数值。本来可以直接写入dat文件的。为了省功耗。写入不要太频繁，就cache着50次，或者最长5min写一次数值
 *
 * 新改为:
 * 计步数：ui订阅的时候设置了上报间隔item->period=3000ms。但出于省功耗的需要，分下面两个场景对待。
 *
 * case1: 亮屏的时候。ui动画每3秒刷新计步，卡路里，距离等lable控制的显示。
 *        底层也按item->period=3s 往ui更新计步数值。参消息HEALTH_TASK_CMD_SAVE_IMMEDIATELY的处理函数。会把计步，距离和卡路里都写入dat. 需要跳过存cache 50条才写文件的的限制。不然还是看不到最新的值。
 *        所以亮屏要立即同步最新计步，并且还按照item->period=3s的周期持续更新。
 *
 * case2：不亮屏的时候，
 *        如果不亮屏计步数按3s报给ui，人也看不到，可以减少item->period的间隔时间，节省cpu的开销。
 *        因为假如这些代码做到sensorhub芯片，就不用每3s打醒ap了，计步数少报。总数还是存在内存里。
 *        从apk看运动有计步的曲线，精度到30min，最起码上报的精度要小于30min，
 *        所以默认设定10min上报周期。会大于dat的大于5min的限制。会立马写文件。
 *
 *
 * 其他的订阅都是onChange的，事件发生马上上报。不然会丢了状态。比如抬腕亮屏，睡眠状态，跳绳的ACC值等
 * sport 订阅的type类型为AsrStepCount、AsrStepCount_soft
 * health 订阅的type类型为AsrStatistics、AsrStatistics_soft
 */
bool is_sport_running(SensorType type)
{
    if ((type == AsrStepCount) || (type == AsrStepCount_soft)) {
        return true;
    }

    return false;
}

// period is ms
uint32_t common_algo_get_period_for_callback(void)
{
    Sensor_Item *item = NULL;

    item = get_sensor_item(cur_sensor_type);

    if (item) {
        if (sensorhub_get_lcd_status() || is_sport_running(cur_sensor_type)) {  /* 亮屏或者灭屏处于sport模式，3s更新计步 */
            return item->period;                                                /* ms */
        }
    }

    return CALLBACK_PERIOD_MS_WHEN_LIGHT_OFF; //10 分钟
}

/*
 * 计步产生走入这里
 * timer到，以at once方式走进来。
 *
 *
 * 根据是亮屏还是运动，灭屏得到不同的period，然后重新开timer
 * period unit sec， 3000ms， 10*3600*1000ms
 * RTC的时间精度是1s，所以调用common_step_sync_timer_create函数的频率不能小于1s
 *
 * 开timer是根据有计步上来才判断是不是使用timer延时上报给ui，
 * 如果计步没有报过来，也就没有需要上报的timer。

 * step_data_send_to_app, common_step_counter_api.c,
 * case1: 如果这次计步已经满足了立即上报了，report_steps = true,
 *        那当前的total 计步已经报给了mcu了
 *        所以，这一笔上报，如果此时，有没执行到的timer，要停掉timer。等下一笔计步产生再做决定。
 * case2： 如果灭屏运动中。period是5ms，来了计步是不需要立即上报的。等到5ms周期才报total计步。
 *
 * common_step_sync_timer_create
 * xx:xx: 5s
 * 计步产生正好周期时间
 * 因为  rem = 0
 * 必须[同步]执行打醒mcu报计步，at once报出去计步，不能使用[异步]消息了。
 * 因为同步报过了total计步，查询当前是不是有未执行到的timer，有，就删除老timer
 * 查询是不是有timer，没有，就按当前的period，建立新once timer，定时在period后到。
 *
 * case3:
 * xx:xx: 2s
 * 计步产生对不上周期时间(计步一般500ms也可以产生一次)
 * 因为  rem = 3
 * 跳过上报。
 * 查询当前是不是有未执行到的timer，有，就删除老timer，
 * 重新按当前的period，定下一个timer的定时时间。因为period是可以5s和10min按场景切换的。所以timer的时间每次都要重新定一下。
 *
 * 假如不是计步没有来，是timer到点了，异步发消息，然后执行到了common_algo_step_send_to_app_at_once
 * 立即上报了一次total计步。
 * 因为同步报过了total计步，查询当前是不是有timer，有，就删除timer，即使它已经到时过了。也不会发生了。也走统一的删除timer的行为。
 */
static void step_data_send_to_app(SensorType type, bool send_at_once)
{
    Sensor_Item *item = NULL;
    uint32_t period = common_algo_get_period_for_callback();
    uint32_t timer_aligned_time = 0;

#ifdef SENSOR_HUB_APP
    struct tm cur_time;
    sensor_get_rtc_time(&cur_time);
#else
#ifdef USE_CRANEW_SPORT
    t_rtc cur_time;
    rtc_get_time(&cur_time);
#else
    hal_rtc_t cur_time;
    Hal_Rtc_Gettime(&cur_time);
#endif
#endif

    item = get_sensor_item(type);
    if (!item) {
        return;
    }

    uint64_t delta_time = sensor_item_get_delta_time(sensor_get_ms(), item->last_run);

    /* 4种场景触发send_at_once: 1， 抬腕亮屏; 2， 息屏，有计步，10min更新计步; 3. 息屏，关机，或者切换normal和省电模式前获得一次计步值.  4.不满足立即上报的条件，只有等timer到了的才马上上报 */
    if (send_at_once) {
        goto REPORT_STEPS;
    }
    /* 亮屏时候，手表app应用正在刷新计步的时候, 此时若计步数据有变化，上报数据. */
    else if (sensorhub_get_health_steps_show_status() && sensorhub_get_lcd_status()) {
        goto REPORT_STEPS;
    }
    /* 在23时58分在零点之间也是立即上报 亮屏或者灭屏处于sport模式，3s更新计步 *//* 息屏， 有计步，10min更新计步 */
    else if ((cur_time.tm_hour == 23) && (cur_time.tm_min >= 58)) {
        goto REPORT_STEPS;
    }
    /* 上一次报和这次报的时间间隔大于period */
    else if (delta_time >= period) {
        goto REPORT_STEPS;
    }
    //不符合立即上报条件的，都需要对齐到period后，延时once timer上报。
    else {
        timer_aligned_time = rtc_align_to_period(cur_time, period); //ms
        if (0 == timer_aligned_time) {
            if (delta_time >= 1000) {
                //这次要上报的计步时间和对齐的周期时间相差值，小于RTC的最小精度1s, 且距离上次报计步的时间间隔大于1s，就可以立即上报。
                //立即上报计步
                goto REPORT_STEPS;
            } else {
                //如果近周期1s以内出现第二次计步，但距离上次报计步，小于1s，可以忽略不报。最多相差1步而已，可以等timer周期到再报。
                //timer定在下一个周期
                timer_aligned_time = period;
                goto STAR_TIMER_DELAY_REPORT;
            }
        } else {
            goto STAR_TIMER_DELAY_REPORT;
        }
    }


STAR_TIMER_DELAY_REPORT:
    if(last_timer_period != period) {
        //5s或者10min，两次计步使用的周期改变了，timer要重设置，只有删除了，才会重建。
        send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_TIMER_STOP, 0);
    }

    //如果两次计步使用的周期period没有改变，这里只是发请求去试图建timer，create timer内部会判断，如果已经有了timer，不会重建。
    send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_TIMER_CREATE, timer_aligned_time);
    last_timer_period = period;
    return;

REPORT_STEPS:
    /*
     * case1: REPORT_STEPS,既然这次total值都上报过了，如果还有未到时的timer，那也算在一起报过了，timer停了，等于提前于timer上报了一次了。
     */
    send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_TIMER_STOP, 0);

    /* 如果亮屏要求at once上报。但是total的步数已经报过了，目前的值还是上次报过的值，直接返回 */
    if(last_sync_step_count == step_data.ix) {
        return;
    }

    /* 兼容watch和watch_lite两种模式，所以计步检查上次上报的值和这次的值变化了，才上报，watch_lite没有订阅计步，就不会改变计步值， 无上报 */
    add_algo_data_to_ring_buf(item, (char *)&step_data, 1);
    /* mcu订阅的计步，是一个总计步数，不是delta值。case1： 不需要发送，就不发了。case2：需要发送就一个U32字节，通过发rpc call发出去 */
    sensor_item_exec_callback(item);
    item->last_run = sensor_get_ms();
    last_sync_step_count = step_data.ix; //一天的统计值
}

/* ap 发出亮屏请求或者灭屏时间达到10分钟，底层立即回复计步数 */
void common_algo_step_send_to_app_at_once(void)
{
    step_data_send_to_app(cur_sensor_type, true);
}

/*
 * algo callback
 * update_steps_counter() -> read temp which is got from step_data.ix
 * dif_steps = temp - g_steps_info.bpm_old;
 * bpm_old == today_steps_when_sync
 */
void common_algo_step_counter_out(void *data)
{
    Sensor_Item *item = NULL;
    step_counter_res_t *algo_data = NULL;

    item = get_sensor_item(cur_sensor_type);

    algo_data = data;
    step_data.utc_time = (uint64_t)pmic_rtc_get_utc_sec();
    step_data.axis = SingleAxisIntSensorEvent;
    /* algo_data->step存放的是计步累加值，在取消订阅的时候algo_data->step会清零。
     * today_steps_when_sync变量存放的是mcu侧在过零点、开关机、切换计步类型时的传来的today_step
    */
    step_data.ix = algo_data->step + today_steps_when_sync;
    step_data.iy = 0;                                       /* steps detected, is used for gps static drift */

    /*
     * step algo计步有变化才会上报，所以当前的step_data.ix不可能与上一次的值相等。
     *
     * is_sleeping是AsrActiRecog底层算法记录的睡眠状态标志，仅在AsrActiRecog算法开启后进入睡眠状态才可能被置true，
     * AsrActiRecog算法未开启或者未进入睡眠状态或者其他场景下，is_sleeping都必然为false。
     *
     * 用户持续走路
     * ->一般来说计步算法从静止状态到首次上报，大概需要满足10-35步，即使慢走步频1步/秒，一般来说不会超过40秒
     *   为了减少误判这里增加算法cb次数的阈值判断，连续5次计步算法持续上报，说明用户已经处于稳定的walking状态
     * ->如果AsrActiRecog底层算法处于睡眠状态即is_sleeping为true
     * ->立刻发消息DATA_MANAGER_ACTIVITY_TYPE_STEP_COUNTER_SLEEP_END即96去结束睡眠，该结果最终需要写入dat文件便于调试
     * ->重置AsrActiRecog算法, 此时AsrActiRecog算法的is_sleeping被重置为false，允许进入activity的运动识别
     */
    if (get_sensor_algo_activity_recognizer_is_sleeping()) {
        step_count_in_sleeping++;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "this_is_step %d, step_count_in_sleeping %d\n ", (int)(algo_data->step), step_count_in_sleeping);
        if (step_count_in_sleeping >= MAX_STEP_COUNT_IN_SLEEPING) {
#ifdef CONFIG_ALG_SLEEP_INTEGRATION
            struct sensor_dat_point_t activity_data = { 0 };
            activity_data.axis = SingleAxisSensorEvent;
            activity_data.fdata = DATA_MANAGER_ACTIVITY_TYPE_STEP_COUNTER_SLEEP_END;
            wt_update_motion_state(&activity_data);
#endif
            sensor_algo_activity_recognizer_cleanup_api(AsrActiRecog);
            sensor_algo_activity_recognizer_init_api(AsrActiRecog);
            step_count_in_sleeping = 0;
        }
    } else {
        step_count_in_sleeping = 0;
    }

    /* 第一次产生的步数立即上报，防止一直没有亮屏导致卡路里计算丢的步数太多 */
    if ((first_enter_flag == 0) && (item)) {
        add_algo_data_to_ring_buf(item, (char *)&step_data, 1);
        sensor_item_exec_callback(item);
        item->last_run = sensor_get_ms();
        first_enter_flag = 1;
    }
    else {
        step_data_send_to_app(cur_sensor_type, false);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "this_is_step %d, today_steps_when_sync %u, distance %f\n ", (int)(algo_data->step), today_steps_when_sync, algo_data->distance);
}

/*
 * steps detected, is used for gps static drift
 * data : 1 steps detected ; 2 no steps detected
 * step_data.ix is latest step counter, ignored it
 */
void common_algo_step_detector_out(int32_t data)
{
    Sensor_Item *item = NULL;
    static int32_t last_flag = 0;

    item = get_sensor_item(cur_sensor_type);

    step_data.utc_time = (uint64_t)pmic_rtc_get_utc_sec();
    step_data.axis = SingleAxisIntSensorEvent;
    step_data.iy = (int32_t)data;

    if (sensor_get_step_detector_enable() == 0) {
        step_data.iy = 0;
        last_flag = 0;
        return;
    }

    if (step_data.iy == last_flag) {
        return;
    }

    last_flag = step_data.iy;

    if (item) {
        add_algo_data_to_ring_buf(item, (char *)&step_data, 1);
        sensor_item_exec_callback(item);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "step detector %d\n ", (int)data);
}

void common_algo_step_init(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry step_counter_init\n");

    if ((local_dev) && (local_dev->tag == TAG_STEP) && ((type == AsrStepCount) || (type == AsrStepStatistics))) {
        /*
         * sensor驱动的sensorDevice的support_hardware_step，配置了硬件是支持硬计步还是软计步。根据这个配置。只有写支持硬计步的，才会订阅TAG_STEP, 走sensor自带的硬计步算法。
         * 但是硬计步在走路时候还可以，跑步爬楼梯没有软计步准确。
         */
        sensor_control(local_dev, SENSOR_CTRL_ALGO_INIT, (void *)(int)common_algo_step_counter_out);
    }
    else {
        /*
         * 软计步，订阅的tag是TAG_ACC， type等于AsrStepCount_soft 或者AsrStepStatistics_soft
         */
        if (!step_context.operation_cache) {
            sensor_algo_step_context_set_default_value(&step_context);
            step_context.operation_cache = malloc(sensor_algo_step_get_operation_cache_size(&step_context));
            step_context.context.log_print = printf;
            step_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
            sensor_algo_step_init(&step_context);
        }
    }
    cur_sensor_type = type;
}

void common_algo_step_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&step_rb, &(step_buf[0]), STEP_BUF_SIZE_MAX);
    item->rb = &step_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void common_algo_step_clean_up(SensorType type)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry step_counter_cleanup\n ");

    /* cleanup相当于关机，这里需要无条件上报步数，防止有步数缓存没有上报上去 */
    common_algo_step_send_to_app_at_once();

    if ((local_dev) && (local_dev->tag == TAG_STEP) && ((type == AsrStepCount) || (type == AsrStepStatistics))) {
        sensor_control(local_dev, SENSOR_CTRL_ALGO_CLEAN_UP, NULL);
    }
    else {
        if (step_context.operation_cache != NULL) {
            free(step_context.operation_cache);
        }
        memset(&step_context, 0, sizeof(step_context));
    }
}

void common_algo_step_process(SensorType type, void *data, uint32_t size)
{
    (void)size;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "entry start_step_process\n ");
    step_counter_res_t res_data;
    //static uint64_t last_timestamp = 0;
    static uint32_t last_hardware_step_count = 0;

    if ((local_dev) && (local_dev->tag == TAG_STEP) && ((type == AsrStepCount) || (type == AsrStepStatistics))) {
        res_data.step = temp_step_data.idata;
        /* acc和step中断是同一个，所以sensor中断产生，也许是acc产生的，step数没有增加，所以如果硬计步没有新的步数，不要更新 */
        if (last_hardware_step_count != res_data.step) {
            common_algo_step_counter_out(&res_data);
        }
        last_hardware_step_count = res_data.step;
    }
    else {
        sensor_data_t *sensor_data = (sensor_data_t *)data;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, " step timestamp = %lld, x = %f, y = %f, z = %f", sensor_data->timestamp, sensor_data->x, sensor_data->y, sensor_data->z);
        //uint64_t delta_time = sensordataf.timestamp - last_timestamp;
#if 0                                   /* 先注释掉 */
        /* 设置最小频率25HZ，40ms来一次数据，不应大于60ms */
        if (delta_time > 60000000) {    /* ns */
            sensor_algo_step_process_result_callback(1);
        }
#endif
        sensor_algo_step_process(&step_context, data, (step_counter_cb)common_algo_step_counter_out, common_algo_step_detector_out, NULL);
        //last_timestamp = sensordataf.timestamp;
    }
}
#endif
