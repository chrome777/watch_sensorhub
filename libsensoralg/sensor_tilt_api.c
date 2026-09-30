#include "sensor_tilt_api.h"
#ifndef SENSOR_HUB_APP
#include "sensor_algo_data.h"
#include "hand_up_algo_api.h"
#include "light_off_algo_api.h"
#endif
#include "sensorhub_interface.h"

#ifdef ALGO_SUPPORT_TILT_FUNC

/*
 * 只要LIGHT_OFF_DELAY_NS保证大于一批fifo_len数据遍历算法的总时间即可，避免连续上报两次light off
 * 82441:最早是200，两次light off 一般都会超过600ms，因为light off进入微光模式比较慢，在这段时间有可能light off的cb报第二次，所以这里屏蔽一下
 */
#define LIGHT_OFF_DELAY_NS (600 * 1000000)
#define TILT_BUF_SIZE_MAX    64
static char tilt_buf[TILT_BUF_SIZE_MAX];
static tsrb_t tilt_rb;
static struct sensor_dat_point_t tilt_data;
static SensorDevice *local_dev;
hand_up_algo_context_t hand_up_context;
light_off_algo_context_t light_off_context;

static bool g_is_hand_up;

static void sensor_algo_tilt_callback(int32_t data)
{
    Sensor_Item *item = NULL;
    SensorItemInfo *node = NULL;

    tilt_data.axis = SingleAxisIntSensorEvent;
    tilt_data.idata = data;

    /* 垂手灭屏和抬腕亮屏不重复打醒mcu是有问题的,      如果垂手灭屏后按了onkey亮屏。再垂手灭屏就会失效。所以这里一定有事件就要报出去 */

    local_dev = get_sensor_device(TAG_ACCEL);
    SENSOR_LL_READ(local_dev->algo_list, node) {
        if (AsrTilt == node->type) {
            item = get_sensor_item(AsrTilt);
            if (item) {
                add_algo_data_to_ring_buf(item, (char *)&tilt_data, 1);
                sensor_item_exec_callback(item);
            }
        }
    }
}

static void sensor_algo_light_off_callback(bool is_light_off)
{
    int32_t data = is_light_off ? ALGO_EVENT_LIGHT_OFF : 0;

    if (0 == data) {
        //process认定没有light off，不需要打醒mcu
        return;
    }

    /* 是ligtht off，才记录发生的时间，用于handup算法反复翻腕决定最后动作是亮还是灭 */
    uint64_t cur_light_off_timestamp = sensor_get_ms() * 1000000; //ns
    if (cur_light_off_timestamp - hand_up_context.last_light_off_timestamp > LIGHT_OFF_DELAY_NS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "light off = %d [%llu, %llu]\n ", data, hand_up_context.last_light_off_timestamp, cur_light_off_timestamp);
        sensor_algo_tilt_callback(data);
        hand_up_context.last_light_off_timestamp = cur_light_off_timestamp;
    }
}

static void sensor_algo_hand_up_callback(bool is_hand_up)
{
    int32_t data = is_hand_up ? ALGO_EVENT_HAND_UP : 0;

    g_is_hand_up = is_hand_up;

    if (0 == data) {
        //process认定没有hand up，不需要打醒mcu
        return;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "hand up = %d\n ", (int)data);
    sensor_algo_tilt_callback(data);
}

/*
 * handup:
 * always need, refer to tilt_lcd_wakeup();
 * if lcd is on, reset wakeup time to 10s again, if lcd is off, resume gui_main and light on.
 *
 * light off:
 * not always need.
 * only when lcd is on, can input acc data to sensor_algo_light_off_process().
 * set sensor_algo_set_isB2c() to control it or use watch_get_lcd_status() for condition.
 */
void sensor_algo_tilt_init_api(SensorType type)
{
    (void)type;

    sensor_algo_hand_up_context_set_default_value(&hand_up_context);
    hand_up_context.operation_cache = malloc(sensor_algo_hand_up_get_operation_cache_size(&hand_up_context));
    hand_up_context.context.log_print = printf;
    hand_up_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    if (hand_up_context.operation_cache == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "hand_up_context.operation_cache malloc failed! size : %d\n ",
                         (int)(sensor_algo_hand_up_get_operation_cache_size(&hand_up_context)));
        return;
    }
    /* 目前静态配置。后期要不同场景动态配置， 配置0，表示不用预先剔除小动作，直接进入抬腕检测计算； 非0 就是预先剔除小动作，不进入抬腕检测
     * 进入运动模式。不想抬腕过于灵敏可以修改动态修改值，增加值就提出小动作， MOTION_ACC_THRESHOLD=15翻腕
     */
    hand_up_context.motion_acc_threshold = 0;
    hand_up_context.handup_cool_time = 400;

    sensor_algo_hand_up_init(&hand_up_context);
    sensor_algo_light_off_context_set_default_value(&light_off_context);
    light_off_context.delay_len = 1;  //fifo模式下，算法内部的delay无法代替实际时间，delay设置为1
    light_off_context.operation_cache = malloc(sensor_algo_light_off_get_operation_cache_size(&light_off_context));
    light_off_context.context.log_print = printf;
    light_off_context.context.effective_level = ALGO_LOG_LEVEL_OFF;
    if (light_off_context.operation_cache == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "light_off_context.operation_cache malloc failed! size : %d\n ",
                         (int)(sensor_algo_light_off_get_operation_cache_size(&light_off_context)));
        return;
    }
    sensor_algo_light_off_init(&light_off_context);
}

void sensor_algo_tilt_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&tilt_rb, &(tilt_buf[0]), TILT_BUF_SIZE_MAX);
    item->rb = &tilt_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

void sensor_algo_tilt_clean_up_api(SensorType type)
{
    (void)type;
    if (hand_up_context.operation_cache != NULL) {
        free(hand_up_context.operation_cache);
    }
    memset(&hand_up_context, 0, sizeof(hand_up_context));

    if (light_off_context.operation_cache != NULL) {
        free(light_off_context.operation_cache);
    }
    memset(&light_off_context, 0, sizeof(light_off_context));
}

void sensor_algo_tilt_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    (void)size;

    g_is_hand_up = 0;

    /**
     * watch_suspend 是同步等lcd suspend/resume以后。然后异步wq, rpc call通知shub执行lcd的开和关。因为是wq，所以sensorhub_get_lcd_status是串行上报的。
     * 亮着屏的时候也需要检测抬腕亮屏， watch_suspend收到抬腕请求要重新reset 计算需要息屏的倒计时器
     */
    sensor_algo_hand_up_process(&hand_up_context, data, sensor_algo_hand_up_callback);
    if (!g_is_hand_up &&
          ((!sensorhub_get_ambient_mode_enable() && sensorhub_get_lcd_status()) ||
           (sensorhub_get_ambient_mode_enable() && !sensorhub_get_ambient_flag()))) {
        /* lcd on, process light off algo*/
        sensor_algo_light_off_process(&light_off_context, data, sensor_algo_light_off_callback);
    }
}
#endif
