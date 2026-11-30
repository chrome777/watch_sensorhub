#include "board_config.h"
#include "sensorhub_interface.h"
#include "sensorhub_common_interface.h"
#include "sasos.h"
#include "sensorhub_rpc_server.h"
#include "sensor.h"
#include "sensorhub.h"
#include "sensorhub_rpc.h"
#include "sleep/sleep.h"
#include "chained_chunk_buffer_sync.h"
#include "sasos/thread_project_config.h"
#include "sensor_heartrate_api.h"
#include "common_step_counter_api.h"
#include "sensor_algo_api.h"
#include "sensor_fall_detection_api.h"
#include "barometric_sensor_list.h"
#include "hr_sensor_list.h"
#ifdef USE_CONFIG_24H_MONITOR
#include "sensorhub_24h_task.h"
#include "sensorhub_task.h"
// #ifdef USE_SPO2_ALGO
// #include "oxygen.h"
// #endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
#include "blood_pressure.h"
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
#include "blood_glucose.h"
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
#include "sensorhub_pressure.h"
#include "sensorhub_pressure_common.h"
#endif
#endif

static rpc_shub_sensor_supports_t rpc_sensor_supports;
static sasos_msg_t rpc_response_msg[64];
static int16_t rpc_response_task_pid;
static char rpc_response_task_stack[RPC_RESPONSE_TASK_STACK_SIZE];

/* use macro from board_config.h, asr and epicaigo may diff algos, eg: twotap algo */
static void sensorhub_sensor_supports_init(rpc_shub_sensor_supports_t *sensor_supports)
{
    // sensor_supports->enable[Invalid_] = 0;
#ifdef ALGO_SUPPORT_ACCEL_FUNC
    sensor_supports->enable[Accel] = 1; // 1
#endif /* CONFIG_ALG_ACCEL */
#ifdef ALGO_SUPPORT_STEP_FUNC
    sensor_supports->enable[AsrStepStatistics_soft] = 1;    // 2
    sensor_supports->enable[AsrStepCount_soft] = 1;         // 3
    // sensor_supports->enable[StepCount] = 1; // 4
    // sensor_supports->enable[AsrStepDetect] = 1;  // 7
    sensor_supports->enable[AsrStepCount] = 1;      // 8
    // sensor_supports->enable[AsrStepCountWakeup] = 1; // 9
    sensor_supports->enable[AsrStepStatistics] = 1; // 14
#endif /* CONFIG_ALG_STEP */
#ifdef ALGO_SUPPORT_TILT_FUNC
    sensor_supports->enable[AsrTilt] = 1; // 5
#endif /* CONFIG_ALG_TILT */
#ifdef ALGO_SUPPORT_ACTIVITY_RECOGNIZER_FUNC
    sensor_supports->enable[AsrActiRecog] = 1;      // 10
#endif /* CONFIG_ALG_ACTIVITY_RECOGNIZER */
    sensor_supports->enable[LowLatencyOffBody] = 1; // 15
    // sensor_supports->enable[HeartRateECG] = 1; // 16
#ifdef USE_HR_ALGO
    sensor_supports->enable[StaticPPG] = 1;         // 17
    sensor_supports->enable[HeartRatePPG] = 1;      // 18
    sensor_supports->enable[EngineerModePPG] = 1;   // 28
    sensor_supports->enable[AsrHrCalibrate] = 1;    // 29
    sensor_supports->enable[AsrHrLeakTest] = 1;     // 30
    sensor_supports->enable[AsrHrIrTest] = 1;       // 31
    sensor_supports->enable[AsrHrBioTest] = 1;       // 32
    sensor_supports->enable[AsrBgHR] = 1;           // 33
#endif /* CONFIG_HR_ALGO */
#ifdef USE_SPO2_ALGO
    sensor_supports->enable[PpgSpo2] = 1;       // 19
    sensor_supports->enable[AsrBgPpgSpo2] = 1;  // 31
#endif /* CONFIG_SPO2_ALGO */
#ifdef USE_SDNN_ALGO
    sensor_supports->enable[PpgSdnn] = 1;       // 20
    sensor_supports->enable[AsrBgPpgSdnn] = 1;  // 32
#endif /* CONFIG_SDNN_ALGO */
#ifdef USE_HRV_ALGO
    sensor_supports->enable[AsrPpgHrv] = 1;     // 25
    sensor_supports->enable[AsrBgPpgHrv] = 1;   // 37
#endif
#ifdef USE_RRI_ALGO
    sensor_supports->enable[AsrPpgRri] = 1; // 21
    sensor_supports->enable[AsrBgPpgRri] = 1; // 33
#endif /* CONFIG_RRI_ALGO */
#ifdef USE_VP_ALGO
    sensor_supports->enable[AsrPpgBp] = 1; // 22
#endif
#ifdef USE_BG_ALGO
    sensor_supports->enable[AsrPpgBg] = 1; // 23
#endif
    // sensor_supports->enable[AsrPpgCombine] = 1; // 27
    // sensor_supports->enable[AsrBgPpgBp] = 1; // 34
    // sensor_supports->enable[AsrBgPpgBg] = 1; // 35
#ifdef USE_RR_ALGO
    sensor_supports->enable[AsrPpgRr] = 1;      // 26
    sensor_supports->enable[AsrBgPpgRr] = 1;    // 38
#endif /* CONFIG_RR_ALGO */
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
    sensor_supports->enable[AsrPpgPressure] = 1;    // 24
    sensor_supports->enable[AsrBgPpgPressure] = 1;  // 36
#endif /* CONFIG_HRV_SERVICE_ALGO && USE_RRI_ALGO*/
#ifdef ALGO_SUPPORT_COMPASS_FUNC
    sensor_supports->enable[AsrCompass] = 1; // 39
#endif /* CONFIG_ALG_COMPASS*/
#ifdef ALGO_SUPPORT_FALL_DETECTION_FUNC
    sensor_supports->enable[AsrFallDetect] = 1; // 40
#endif /* CONFIG_ALG_FALL_DETECTION */
#ifdef ALGO_SUPPORT_ALS_FUNC
    sensor_supports->enable[Light] = 1; // 41
#endif /* CONFIG_ALG_ALS */
#ifdef ALGO_SUPPORT_BARO_FUNC
    sensor_supports->enable[Barometric] = 1;   // 42
    sensor_supports->enable[BgBarometric] = 1; // 59
#endif /* CONFIG_ALG_BARO */
#ifdef ALGO_SUPPORT_PS_FUNC
    sensor_supports->enable[Ps] = 1; // 43
#endif /* CONFIG_ALG_PS */
#ifdef ALGO_SUPPORT_TEMPERATURE_FUNC
    sensor_supports->enable[Temperature] = 1; // 44
#endif /* CONFIG_ALG_TEMP */
#ifdef ALGO_SUPPORT_UV_FUNC
    sensor_supports->enable[Uv] = 1; // 45
#endif /* CONFIG_ALG_UV */
#ifdef ALGO_SUPPORT_MAG_FUNC
    sensor_supports->enable[Mag] = 1; // 46
#endif /* CONFIG_ALG_MAG */
#ifdef ALGO_SUPPORT_GYRO_FUNC
    sensor_supports->enable[Gyro] = 1; // 47
#endif /* CONFIG_ALG_GYRO */
#ifdef ALGO_SUPPORT_3IN1_FUNC
    sensor_supports->enable[_3in1] = 1; // 48
#endif /* CONFIG_ALG_3IN1 */
    // sensor_supports->enable[AsrPpgMet] = 1; // 49
    // sensor_supports->enable[AsrBgPpgMet] = 1; // 50
#ifdef ALGO_SUPPORT_TWOTAP_DETECTION_FUNC
    sensor_supports->enable[AsrDoubleTap] = 1; // 51
#endif /* CONFIG_ALG_TWOTAP_DETECTION */
#ifdef ALGO_SUPPORT_GESTURE_RECOGNIZER_FUNC
    sensor_supports->enable[AsrGesRecog] = 1; // 52
#endif /* CONFIG_ALG_GESTURE_RECONGIZER */

#ifdef ALGO_SUPPORT_ORIENTATION_FUNC
    sensor_supports->enable[AsrOrientation] = 1;        // 53
    sensor_supports->enable[AsrOrientation_Soft] = 1;   // 54
#endif /* CONFIG_ALG_ORIENTATION */

#ifdef ALGO_SUPPORT_WAKEUP_FUNC
    sensor_supports->enable[AsrWakeup] = 1; // 55
#endif /* CONFIG_ALG_WAKEUP */
#ifdef USE_CONFIG_24H_MONITOR
    sensor_supports->enable[Asr24hMonitor] = 1; // 56
#endif
#ifdef ALGO_SUPPORT_SOUND_RECOGNITION_FUNC
    sensor_supports->enable[AsrSoundRecog] = 1; // 57
#endif /* CONFIG_ALG_SOUND_RECOGNITION */
#ifdef ALGO_SUPPORT_HANDWASHING_DETECTION_FUNC
    sensor_supports->enable[AsrHandwashing] = 1; // 58
#endif /* CONFIG_ALG_HANDWASHING_DETECTION */
#ifdef ALGO_SUPPORT_SWIMMING_ANALYSIS_FUNC
    sensor_supports->enable[AsrSwimmingAnalysis] = 1; // 60
#endif /* CONFIG_ALG_SWIMMING_ANALYSIS */
#ifdef ALGO_SUPPORT_ACCEL_RAW_DATA_FUNC
    sensor_supports->enable[AsrAccelRawData] = 1; // 61
#endif /* CONFIG_ALG_GYRO */
#ifdef ALGO_SUPPORT_GYRO_RAW_DATA_FUNC
    sensor_supports->enable[AsrGyroRawData] = 1; // 62
#endif /* CONFIG_ALG_GYRO */
#ifdef ALGO_SUPPORT_ELLIPTICAL_ROWING_FUNC
    sensor_supports->enable[AsrEllipRow] = 1; // 63
#endif
#ifdef ALGO_SUPPORT_VAD_SENSOR_FUNC
    sensor_supports->enable[AsrVadRaw] = 1; // 64
#endif
}

static int sensorhub_request_sensor_type(rpc_shub_request_info_t *request_info, void **req_handle)
{
    int ret = 0;

    if (!request_info) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed\n", __func__);
        return RPC_ERROR_INVALID_ARGUMENT;
    }

    Sensor_Callback callback_func = (Sensor_Callback)(request_info->ap_callback_func_address);

    ret = _sensor_hal_sensors_request(req_handle, request_info->type, request_info->odr, request_info->period, callback_func, request_info->user_data, request_info->always_on_flag, request_info->sensor_request_item, request_info->save_raw_data);

    return ret;
}

static int sensorhub_release_sensor_type(rpc_shub_release_info_t *release_info)
{
    int ret = 0;

    if (!release_info) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed\n", __func__);
        return RPC_ERROR_INVALID_ARGUMENT;
    }

    void *handle = (void *)(release_info->req_handle_address);

    ret = _sensor_hal_sensors_release(handle, release_info->type);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensorhub_release_sensor_type type = %d failed\n", release_info->type);
        return RPC_ERROR_SERVICE_FAILURE;
    }

    return RPC_SUCCESS;
}

/* factory test and ui calibrate all invoke this function */
int sensorhub_enter_sensor_calibration(SensorTag tag, void *arg)
{
    int ret = 0;
    SensorDevice *dev = get_sensor_device(tag);

    if (dev && arg) {
        ret = sensor_control(dev, SENSOR_CTRL_EXEC_CALIBRATION, arg);
    }

    return ret;
}

int sensorhub_enter_sensor_selftest(SensorTag tag, void *arg)
{
    int ret = -1; /* 当dev或者arg为空的时候为selftest失败 */
    SensorDevice *dev = get_sensor_device(tag);

    if (dev && arg) {
        ret = sensor_control(dev, SENSOR_CTRL_SELF_TEST, arg);
    }

    return ret;
}

int sensorhub_set_sensor_calibration_data(SensorTag tag, void *calibration_data)
{
    int ret = 0;
    SensorDevice *dev = get_sensor_device(tag);

    if (dev && calibration_data) {
        ret = sensor_control(dev, SENSOR_CTRL_SET_CALIBRATION_DATA, calibration_data);
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, tag:%d, no request!\n", __func__, tag);
    }

    return ret;
}

int sensorhub_factory_test_hr_sensor(SensorTag tag, void *mode)
{
    int ret = 0;
    SensorDevice *dev = get_sensor_device(tag);

    if (dev && mode) {
        ret = sensor_control(dev, SENSOR_CTRL_LAB_TEST_MODE, mode);
    }

    return ret;
}

static void sensorhub_sync_lcd_status(rpc_shub_screen_on_off_info_t *screen_on_off_info)
{
    bool lcd_status = screen_on_off_info->lcd_status;
    uint8_t sleep_permit = screen_on_off_info->sleep_start_permit;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "rpc sync lcd status = %d\n", lcd_status);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "rpc sync sleep permit = %d", sleep_permit);

    sensorhub_set_lcd_status(lcd_status);
    sensorhub_set_ambient_flag(screen_on_off_info->ambient_flag);
    if (lcd_status) {
        send_event_to_sensorhub(EVENT_SENSORHUB_STEP_UPDATE, lcd_status);
        send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_ALL_DATA_TO_AP, lcd_status);
        send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_SLEEP_DISPLAY_PAGE_TO_AP, lcd_status);
    }

    if (sleep_permit == 1) {
        sleep_start_permit(true);
    }
    else if (sleep_permit == 0) {
        sleep_start_permit(false);
    }
}

static int sensorhub_exec_shutdown(rpc_shub_sensor_supports_t *sensor_supports)
{
    SensorType type = Invalid_;

    /* sync data immediately */
    common_algo_step_send_to_app_at_once();

    /* release all sensor type */
    for (type = 0; type < MaxSensorType; type++) {
        if (sensor_supports->enable[type]) {
            if (type == Asr24hMonitor) {
#ifdef USE_CONFIG_24H_MONITOR
                set_24h_monitor_attribute(get_work_flag_queue(), SET_24H_MONITOR_START_OR_CLOSE, 0);
#endif
                continue;
            }
            _sensor_hal_sensors_release_all(type);
        }
    }

    /* sync sleep data immediately */
    terminate_sleep_on_low_battery_or_shutdown();

#ifdef USE_CONFIG_24H_MONITOR
    /* sync 24h sensor data immediately */
    wt_send_all_oneday_sensor_data();
    /* sync sensor algo result immediately */
    wt_report_buffer_data();
#endif

    sensorhub_rpc_request_shutdown_custom();
    return RPC_SUCCESS;
}

static void shub_sound_data_receive(const rpc_request_t *request, rpc_reply_t *reply, rpc_shub_reply_data_t *p)
{
    if ((!request) || (!reply) || (!p)) {
        return;
    }

    rpc_shub_audio_info_t *audio_info = (rpc_shub_audio_info_t *)(request->in_data);
    rpc_shub_audio_info_t *shub_audio_info = malloc(sizeof(rpc_shub_audio_info_t));
    if (!shub_audio_info) {
        p->func_ret = -1;
        reply->reply_data.size = sizeof(int);
        return;
    }
    memset(shub_audio_info, 0x0, sizeof(rpc_shub_audio_info_t));

    uint8_t *data = malloc(audio_info->data_size);
    if (!data) {
        free(shub_audio_info);
        p->func_ret = -1;
        reply->reply_data.size = sizeof(int);
        return;
    }
    invalidate_dcache_range(audio_info->data, audio_info->data_size);
    memcpy(data, audio_info->data, audio_info->data_size);
    shub_audio_info->data = data;
    shub_audio_info->data_size = audio_info->data_size;
    shub_audio_info->flags = audio_info->flags;
    /* 返回false为发送失败，返回true为发送成功 */
    if (!send_event_to_sensorhub(EVENT_SENSORHUB_RECEIVE_SOUND_DATA, (uint32_t)shub_audio_info)) {
        p->func_ret = -1;
        reply->reply_data.size = sizeof(int);
        free(data);
        free(shub_audio_info);
        return;
    }

    p->func_ret = 0;
    reply->reply_data.size = sizeof(int);
}

static void send_event_to_rpc_task(const rpc_event_t event, void *buf)
{
    int status;
    sensorhub_msg_t ev = { 0 };

    ev.type = (uint16_t)event;
    ev.content.ptr = buf;

    if (rpc_response_task_pid > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, rpc_response_task_pid);
        if (status < 1) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "send event %d to rpc task failed, status = %d!", event, status);
        }
    }
}

/**
 * @brief 通用RPC数据接收解析函数
 *
 * 根据RPC固定头中数据指针和数据长度成员的偏移位置，
 * 解析不同结构体携带的业务数据，支持INLINE和POINTER两种模式。
 *
 * INLINE模式：数据指针为NULL，实际数据紧跟在固定头后面，
 *             校验RPC消息长度后直接返回内联数据地址。
 * POINTER模式：数据指针非NULL，实际数据位于共享内存，
 *              校验消息长度及共享内存地址后执行Cache Invalidate，
 *              返回共享数据地址。
 *
 * @param func_type        RPC功能ID，用于错误日志定位
 * @param in_data          接收到的RPC消息数据地址
 * @param in_bytes         RPC消息实际接收长度
 * @param header_size      RPC固定头长度，即内联数据起始偏移
 * @param data_ptr_offset  数据指针成员在固定头中的偏移
 * @param data_size_offset 数据长度成员在固定头中的偏移
 * @param result           输出解析结果，包含数据地址、长度和传输模式
 *
 * @return 0表示解析成功，非0表示参数或数据校验失败
 *
 * @note 返回的数据地址由原RPC消息或共享内存持有，
 *       本函数不分配内存，也不复制实际业务数据。
 *       调用者必须保证在数据有效期内完成读取。
 */
int rpc_recv_struct_with_data(uint32_t func_type,
                                    const void *in_data,
                                    size_t in_bytes,
                                    size_t header_size,
                                    size_t data_ptr_offset,
                                    size_t data_size_offset,
                                    rpc_recv_data_t *result)
{
    void *data_ptr = NULL;
    uint32_t data_size = 0;

    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }

    /* 检查RPC消息和固定头长度 */
    if (in_data == NULL || result == NULL ||
        in_bytes < header_size) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "RPC recv invalid header: func=%u, recv=%u, head=%u",
                                        (unsigned int)func_type,
                                        (unsigned int)in_bytes,
                                        (unsigned int)header_size);
        return -1;
    }

    /* 检查指针成员与长度成员的位置 */
    if (data_ptr_offset > header_size ||
        sizeof(data_ptr) > header_size - data_ptr_offset ||
        data_size_offset > header_size ||
        sizeof(data_size) > header_size - data_size_offset) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "RPC recv invalid offset: func=%u, ptr=%u, size=%u",
                                        (unsigned int)func_type,
                                        (unsigned int)data_ptr_offset,
                                        (unsigned int)data_size_offset);
        return -1;
    }

    /* 从固定头中读取数据指针和实际长度 */
    memcpy(&data_ptr, (const uint8_t *)in_data + data_ptr_offset, sizeof(data_ptr));
    memcpy(&data_size, (const uint8_t *)in_data + data_size_offset, sizeof(data_size));

    if (data_size == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "RPC recv empty data: func=%u",(unsigned int)func_type);
        return -1;
    }

    if (data_ptr == NULL) {
        /* INLINE模式：实际数据位于固定头后面 */
        if ((size_t)data_size != in_bytes - header_size) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "RPC INLINE length mismatch: func=%u, recv=%u, data=%u",
                                            (unsigned int)func_type,
                                            (unsigned int)in_bytes,
                                            (unsigned int)data_size);
            return -1;
        }

        result->data = (void *)((const uint8_t *)in_data + header_size);
        result->is_inline = 1;

    } else {
        /* POINTER模式：消息中仅包含固定头 */
        if (in_bytes != header_size ||
            (uintptr_t)data_ptr > UINTPTR_MAX - data_size) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "RPC POINTER invalid: func=%u, recv=%u, data=%u",
                                            (unsigned int)func_type,
                                            (unsigned int)in_bytes,
                                            (unsigned int)data_size);
            return -1;
        }
        invalidate_dcache_range(data_ptr, data_size);

        result->data = data_ptr;
        result->is_inline = 0;
    }

    result->data_size = data_size;
    return 0;
}

static int rpc_recv_sensor_data(const rpc_request_t *request, rpc_shub_sensor_data_t *sensor_data, rpc_recv_data_t *recv_data)
{
    int ret;

    const size_t header_size = offsetof(rpc_shub_sensor_data_t, in_data);

    /* 检查RPC固定头是否合法 */
    if (request == NULL || request->in_bytes < header_size) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "RPC sensor invalid header: recv=%u, head=%u",
                                        request ? (unsigned int)request->in_bytes : 0,
                                        (unsigned int)header_size);
        return -1;
    }

    /* 复制Sensor固定控制信息 */
    memcpy(sensor_data, request->in_data, header_size);

    /* 通过通用宏解析RPC数据 */
    ret = RPC_RECV_STRUCT_DATA(request, rpc_shub_sensor_data_t, header_size, data, data_size, recv_data);

    return ret;
}

/*
 *  riscv里，sensorhub_rpc_server.c的rpc server执行的rpc_response_handle,是run在riscv的，也不会出现wait for flag的，它run代码。riscv就不会睡眠。不需要加sasos_pm_block(PM_MODE_WIFI)
 *  shub代码里只有i2c和spi transfer的整个过程，不让riscv睡眠，加了sasos_pm_block(PM_MODE_WIFI)
 *  反之ap_rpc_server.c mcu侧rpc server执行rpc_response_handle中，要访问shub里的数据，所以这个函数里是要求不让riscv shub睡的, ap_vote_shub_wake。
 *
 *  支持rpc收消息中，嵌套rpc发消息：
 *
 *  eg: SENSORHUB_RPC_EXEC_SHUTDOWN:
 *
 *  AP关机： normal或者省电模式watch_lite,
 *   AP发线程           AP收线程rpc response      vcom收线程          |      vcom收线程              shub收线程rpc response          shub发线程
 *  发rpc_call_1 > -------------------------------------------------收到，发event------> rpc_response_handle处理
 *                                                                                        0|--->退掉所有订阅
 *                                                                                        1|--->同步计步数据给ap------> rpc_call_2 发数据,把rpc response task挂起来了
 *              rpc_response_handle处理 --<   收到，发event -----------------------------------------------------------<|
 *                         |--> 回reply2------------------------------------------------------------------------------>  rpc_call_2 结束退出，
 *                                                                                        2|--->回reply1
 *  rpc_call_1 结束退出， <---------------------------------------------------------------<|
 *
 * shub主动同步数据给AP的原则：
 * 以SENSORHUB_RPC_EXEC_SHUTDOWN关机前需要同步数据为例
 * 1，退掉所有订阅
 * 2. 同步计步数值到AP
 * 3. 停掉睡眠，同步睡眠数据到AP
 * 4. 同步心率，血氧，健康相关的等全天数据给AP
 *
 * AP的模式可以是normal的或者是watchlite的模式，watchlite的模式下，shub发起同步数据写了normal才有的变量不会有问题。但是这样也不太好。
 * 原则：
 * shub不应该用是不是watchlite来区分行为。应该用各个模块的数据是不是改变了，才去通知AP。
 * 即使以后加了更多不同的AP工作模式也通用。
 *
 * 比如watchlite下没有订阅计步和心率，只有抬腕。
 * 那么计步变量不会改变，心率，不会改变。
 * 所以2,3,4等类似的shub 同步数据给AP的接口代码。都需要加是不是改变了的变量xxx_changed。
 * 当写入不同于上一次的数据到数据单元的时候，xxx_changed=true, 同步数据的代码看到xxx_changed=true了，才可以发起rpc call通知AP新的数据
 * 目前需要加一下，要所有shub同步给ap的函数都统一按数据类型统一改好。
 */
static void rpc_response_handle(const rpc_request_t *request)
{
    rpc_status_t status = RPC_SUCCESS;
    int ret;
    uint32_t count, i, sensor_tag, period;
    sensor_24h_t type;
    uint8_t attribute;
    SensorTag tag[ONE_TYPE_NEED_DEVICE_NUM_MAX];
    SensorDevice *dev = NULL;
    SensorStatusInfo status_info[ONE_TYPE_NEED_DEVICE_NUM_MAX];

    void *req_handle = NULL;
    rpc_shub_request_info_t *request_info = NULL;
    rpc_shub_release_info_t *release_info = NULL;
    rpc_shub_ctrl_info_t *ctrl_info = NULL;
    rpc_shub_common_info_t *common_info = NULL;
    rpc_shub_body_info_t *rpc_body_info = NULL;
    rpc_shub_save_dataset_info_t *save_dataset_info = NULL;
    rpc_shub_24h_info_t *sensor_24h_info;
    rpc_shub_screen_on_off_info_t *screen_on_off_info;
    rpc_shub_air_pressure_data_t *pr_data = NULL;
    char *tmp;

    rpc_shub_sensor_data_t sensor_data = {0};
    rpc_recv_data_t recv_data = {0};

    uint8_t reply_common_buf[SHUB_RPC_REPLY_MAX_SIZE] = { 0 };
    rpc_reply_t *reply = (rpc_reply_t *)reply_common_buf;
    rpc_shub_reply_data_t *p = (rpc_shub_reply_data_t *)(reply->reply_data.data);

    SENSOR_ASSERT(request);

    memset(tag, 0x0, sizeof(tag));
    memset(status_info, 0x0, sizeof(status_info));
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s receive function id:%d", __func__, request->func_id);

    switch (request->func_id) {
        case SENSORHUB_RPC_GET_SENSOR_SUPPORTS:
            memcpy(p->sensor_supports.enable, rpc_sensor_supports.enable, MaxSensorType);
            p->sensor_supports.func_ret = 0;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
        case SENSORHUB_RPC_REQUSET_SENSOR_TYPE:
            request_info = (rpc_shub_request_info_t *)(request->in_data);
            SENSOR_ASSERT(request_info != NULL);
#ifdef USE_CONFIG_24H_MONITOR
            if (hr_sensor_24h_handle(true, request_info->type, request_info->period, p, reply)) {
                break;
            }
#endif
            ret = sensorhub_request_sensor_type(request_info, &req_handle);
#ifdef USE_CONFIG_24H_MONITOR
            if (ret && request_info->type != Asr24hMonitor) {
                hr_sensor_24h_handle(false, request_info->type, request_info->period, p, reply);
            }
#endif
            count = get_need_sensor_tag_count(request_info->type);

            sensor_type_convert_to_sensor_tag(request_info->type, tag);

            for (i = 0; i < count; i++) {
                dev = get_sensor_device(tag[i]);
                if (dev) {
                    sensor_control(dev, SENSOR_CTRL_GET_POWER_INFO, &status_info[i]);
                }
            }
#ifdef CONFIG_HR
            if (!ret && get_hr_sensor_model(HR_SENSOR_PAH8151HU)) {
                if (request_info->type == AsrHrLeakTest) {
                    send_event_to_sensorhub(EVENT_SENSORHUB_EXECUTE_FACTORY_TEST, request_info->type);
                }
            }

            if (tag[0] == TAG_OFFBODY && request_info->period == 0 && request_info->user_data) {
                dev = get_sensor_device(TAG_OFFBODY);
                if (dev) {
                    sensor_control(dev, SENSOR_CTRL_WEAR_CHECK, &status_info[0].wear_status);
                }
            }
#endif
            /* The reply data includes: return value, data of out_buf, out_size */
            p->sensor_info.req_handle = (uint32_t)req_handle;
            p->sensor_info.count = count;
            memcpy(p->sensor_info.status_info, status_info, count * sizeof(SensorStatusInfo));
            p->sensor_info.func_ret = ret;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
        case SENSORHUB_RPC_RELEASE_SENSOR_TYPE:
            release_info = (rpc_shub_release_info_t *)(request->in_data);
            SENSOR_ASSERT(release_info != NULL);
            ret = sensorhub_release_sensor_type(release_info);
#ifdef USE_CONFIG_24H_MONITOR
            if (hr_sensor_24h_handle(false, release_info->type, 0, p, reply)) {
                break;
            }
#endif
            count = get_need_sensor_tag_count(release_info->type);
            sensor_type_convert_to_sensor_tag(release_info->type, tag);

            for (i = 0; i < count; i++) {
                dev = get_sensor_device(tag[i]);
                if (dev) {
                    sensor_control(dev, SENSOR_CTRL_GET_POWER_INFO, &status_info[i]);
                }
            }
            /* The reply data includes: return value, data of out_buf, out_size */
            p->sensor_info.count = count;
            memcpy(p->sensor_info.status_info, status_info, count * sizeof(SensorStatusInfo));
            p->sensor_info.func_ret = ret;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
#ifdef CONFIG_HR
        case SENSORHUB_RPC_REQUEST_WEAR_STATUS:
            p->common_info.status = (uint32_t)wear_check_by_hr_check();
            p->common_info.func_ret = 0;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
        case SENSORHUB_RPC_GET_WEAR_CHECK_ENABLE:
            p->common_info.status = get_wear_check_enable_flag();
            p->common_info.func_ret = 0;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
        case SENSORHUB_RPC_SET_WEAR_CHECK_ENABLE:
            common_info = (rpc_shub_common_info_t *)(void *)(request->in_data);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "set wear check flag = %d\n", common_info->status);
            set_wear_check_enable_flag((uint8_t)common_info->status);
            break;
        case SENSORHUB_RPC_REQUEST_SUPPORT_MODE:
            ctrl_info = (rpc_shub_ctrl_info_t *)(request->in_data);
            p->common_info.status = (uint32_t)get_sensor_support_mode(ctrl_info->tag);
            p->common_info.func_ret = 0;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
#endif
        case SENSORHUB_RPC_SEND_CALIBRATION_DATA:
            if (request->in_data) {
                memcpy(tag, request->in_data, sizeof(SensorTag));
                ret = sensorhub_set_sensor_calibration_data(tag[0], request->in_data + sizeof(SensorTag));
            }
            else {
                ret = RPC_ERROR_INVALID_ARGUMENT;
            }

            p->func_ret = ret;
            reply->reply_data.size = sizeof(int);
            break;
        case SENSORHUB_RPC_EXEC_SENSOR_CALIBRATION:
            ctrl_info = (rpc_shub_ctrl_info_t *)(request->in_data);

            /*
             * 心率sensor不同厂商校准方式是不一样的，传入的mode参数，对应校准的方式。
             * gsensor mode参数是无效的。
             * mode参数之后的size，是实际的校准数据。
             */
            char *calibration_buf = (char *)malloc(sizeof(ctrl_info->calibration_mode) + ctrl_info->calibration_size);
            if (calibration_buf == NULL) {
                SENSOR_ASSERT(0);
            }
            if ((ctrl_info->tag == TAG_HR_CALIBRATE) || (ctrl_info->tag == TAG_BAROMETER)) {
                memcpy(calibration_buf, &(ctrl_info->calibration_mode), sizeof(ctrl_info->calibration_mode));
            }
            ret = sensorhub_enter_sensor_calibration(ctrl_info->tag, calibration_buf);
            if (ctrl_info->tag == TAG_HR_CALIBRATE) {
                memcpy(&p->calibration_info.cdata, &calibration_buf[sizeof(ctrl_info->calibration_mode)], ctrl_info->calibration_size);
            }
            else {
                memcpy(&p->calibration_info.cdata, calibration_buf, ctrl_info->calibration_size);
            }
            free(calibration_buf);
            p->calibration_info.tag = ctrl_info->tag;
            p->calibration_info.func_ret = ret;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
        case SENSORHUB_RPC_EXEC_SENSOR_SELFTEST:
            Sensor_Self_Test_Result result_data;
            memset(&result_data, 0x0, sizeof(result_data));
            ctrl_info = (rpc_shub_ctrl_info_t *)(request->in_data);
            if (ctrl_info) {
                ret = sensorhub_enter_sensor_selftest(ctrl_info->tag, (void *)&result_data);
            }
            else {
                ret = -1;
            }
            p->common_info.func_ret = ret;
            p->common_info.chip_id = result_data.chip_id;
            reply->reply_data.size = sizeof(rpc_shub_common_info_t);
            break;
        case SENSORHUB_RPC_SEND_LOW_POWER_TEST_INFO:
            ctrl_info = (rpc_shub_ctrl_info_t *)(request->in_data);
            set_low_power_test_info((SensorStatusInfo *)request->in_data, request->in_bytes);
            p->func_ret = 0;
            reply->reply_data.size = sizeof(int);
            break;
        case SENSORHUB_RPC_HR_SENSOR_FACTORY_TEST:
            ctrl_info = (rpc_shub_ctrl_info_t *)(request->in_data);
            ret = sensorhub_factory_test_hr_sensor(ctrl_info->tag, ctrl_info->tc_mode);

            p->func_ret = ret;
            reply->reply_data.size = sizeof(int);
            break;
        case SENSORHUB_RPC_NEED_BAROMETER:
            p->common_info.status = sensor_algo_fall_detection_need_barometer();
            p->common_info.func_ret = 0;
            reply->reply_data.size = sizeof(rpc_shub_reply_data_t);
            break;
        case SENSORHUB_RPC_SYNC_LCD_STATUS:
            screen_on_off_info = (rpc_shub_screen_on_off_info_t *)(void *)(request->in_data);
            sensorhub_sync_lcd_status(screen_on_off_info);
            break;
        case SENSORHUB_RPC_SYNC_STEPS:
            common_info = (rpc_shub_common_info_t *)(void *)(request->in_data);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync steps = %d\n", common_info->steps);
            common_sync_step_statistics(common_info->steps);
            break;
        case SENSORHUB_RPC_SYNC_SPORT_STATUS:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync sport status = %d", common_info->status);
            sensor_update_sport_status_to_sensorhub(common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_STEP_SHOW_STATUS:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync step show status = %d", common_info->status);
            sensorhub_set_health_steps_show_status(common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_STEP_DETECTOR_ENABLE:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            sensor_set_step_detector_enable(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync step detector enable = %d", common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_AUTO_DETECT_ENABLE:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            sensor_set_auto_detect_enable(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync auto detect enable = %d", common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_AUTO_PAUSE_ENABLE:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            sensor_set_auto_pause_enable_for_bike(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync auto pause enable for bike = %d", common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_USB_STATE:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            sensor_set_charge_status(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync usb state = %d", common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_SLEEP_SETTING:
            sleep_setting_info_t *sleep_setting = (sleep_setting_info_t *)(request->in_data);
            set_sleep_set_info(sleep_setting);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync sleep setting");
            break;
        case SENSORHUB_RPC_SYNC_SLEEP_FRAME_DURING_STARTUP:
        {
            chained_chunk_buffer_sync_frame_t frame;
            p->func_ret = -1;
            reply->reply_data.size = sizeof(int);
            if (request->in_bytes != sizeof(frame)) {
                break;
            }
            memcpy(&frame, request->in_data, sizeof(frame));
            if (frame.payload_ptr) {
                invalidate_dcache_range((void *)frame.payload_ptr, sizeof(chained_chunk_buffer_payload_t));
            }
            p->func_ret = sensorhub_receive_sleep_frame(&frame);
            break;
        }
        case SENSORHUB_RPC_SYNC_SLEEP_END_DURING_STARTUP:
            p->func_ret = sensorhub_finish_sleep_restore();
            reply->reply_data.size = sizeof(int);
            break;
        case SENSORHUB_RPC_SEND_SLEEP_SYNC_TIME:
            if (request->in_bytes == sizeof(uint32_t)) {
                uint32_t synctime;
                memcpy(&synctime, request->in_data, sizeof(synctime));
                send_event_to_sensorhub(EVENT_SENSORHUB_SLEEP_SET_SYNCTIME, synctime);
            }
            break;
        case SENSORHUB_RPC_SYNC_SLEEP_PARAM_DURING_STARTUP:
            sleep_param_t *sleep_param = (sleep_param_t *)(request->in_data);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "SYNC_SLEEP_PARAM_DURING_STARTUP");
            sensorhub_sync_sleep_param(sleep_param);
            break;
        case SENSORHUB_RPC_CONVEY_SHELL_CMD:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[sleep] sensorhub rpc recive shell_cmd = %d", common_info->status);
            send_event_to_sensorhub(EVENT_SENSORHUB_SLEEP_SHELL_CMD, common_info->status);
            break;
        case SENSORHUB_RPC_GET_SLEEP_DISPLAY_PAGE:
            /* Publish from the producer task, after this request has been replied to. */
            send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_SLEEP_DISPLAY_PAGE_TO_AP, 0);
            p->func_ret = 0;
            reply->reply_data.size = sizeof(int);
            break;
        case SENSORHUB_RPC_SLEEP_UI_END_EVENT:
        {
            send_event_to_sensorhub(EVENT_SENSORHUB_SLEEP_UI_END, 0);
            break;
        }
        case SENSORHUB_RPC_EXEC_SHUTDOWN:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "rpc exec shutdown");
            ret = sensorhub_exec_shutdown(&rpc_sensor_supports);
            p->func_ret = ret;
            reply->reply_data.size = sizeof(int);
            break;
        case SENSORHUB_RPC_SYNC_BODY_INFO:
            rpc_body_info = (rpc_shub_body_info_t *)(request->in_data);
            sensor_update_body_info_to_sensorhub(&(rpc_body_info->body_info));
            break;
        case SENSORHUB_RPC_SYNC_UI_DISPLAY_DIRECTION:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            ui_rotate_degree_t value = (ui_rotate_degree_t)(common_info->ui_display_direction);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync ui display direction = %d", value);
            send_event_to_sensorhub(EVENT_SENSORHUB_SET_DIRECTION, value);
            break;

        case SENSORHUB_RPC_SYNC_SAVE_CMD:
            save_dataset_info = (rpc_shub_save_dataset_info_t *)(request->in_data);
#ifdef SAVE_DATASET
            if (save_dataset_info->save_cmd_flag == OPEN_TYPE && get_sensortype_allow_to_save_or_not(save_dataset_info->sensortype) == CLOSE_TYPE) {
                start_saving_dataset(save_dataset_info->sensortype, save_dataset_info->stime_before_cb, save_dataset_info->stime_after_cb);
            }
            else if (save_dataset_info->save_cmd_flag == CLOSE_TYPE && get_sensortype_allow_to_save_or_not(save_dataset_info->sensortype) != CLOSE_TYPE) {
                set_sensortype_allow_to_save_or_not(save_dataset_info->sensortype, CLOSE_TYPE);
            }
            else if (save_dataset_info->save_cmd_flag == MANUAL_TRIGGER_TYPE && get_sensortype_allow_to_save_or_not(save_dataset_info->sensortype) != CLOSE_TYPE) {
                set_sensortype_allow_to_save_or_not(save_dataset_info->sensortype, MANUAL_TRIGGER_TYPE);
                trigger_save_fall_detection_sensor_data(pmic_rtc_get_utc_sec());
            }
#endif
            break;
#ifdef USE_CONFIG_24H_MONITOR
        case SENSORHUB_RPC_SET_HEART_ABNORMAL_PARAM:
            set_abnormal_param(request->in_data, request->in_bytes);
            break;
        case SENSORHUB_RPC_SET_24H_ATTRIBUTE:
            sensor_24h_info = (rpc_shub_24h_info_t *)(request->in_data);
            type = sensor_24h_info->type;
            attribute = sensor_24h_info->attribute;
            period = sensor_24h_info->value;
            set_24h_monitor_attribute(type, attribute, period);
            break;
        case SENSORHUB_RPC_REPORT_ONEDAY_SENSOR_DATA:
            ret = rpc_recv_sensor_data(request, &sensor_data, &recv_data);
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "ERR [%s] recv data err, id = %d", __func__, request->func_id);
            }
            else {
                tmp = wt_get_sensor_one_day_data(sensor_data.type);
                if (!tmp) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] recv data tag = %d no support!", __func__, sensor_data.type);
                }
                else {
                    memcpy(tmp, recv_data.data, recv_data.data_size);
                }
            }
            p->func_ret = ret;
            reply->reply_data.size = sizeof(int);
            break;
        case SENSORHUB_RPC_RESET_ONEDAY_SENSOR_DATA:
            wt_reset_sensor_oneday_data();
            break;
        case SENSORHUB_RPC_REQUEST_ALL_SENSOR_ONEDAY_DATA:
            wt_send_all_oneday_sensor_data();
            break;
        case SENSORHUB_RPC_REQUEST_ALL_SENSOR_RESULT_DATA:
            wt_report_buffer_data();
            break;
        case SENSORHUB_RPC_REQUEST_ALL_SENSOR_DATA:
            send_event_to_sensorhub(EVENT_SENSORHUB_SYNC_ALL_DATA_TO_AP, 0);
            break;
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
        case SENSORHUB_RPC_SET_PRESSURE_THRESHOLD:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            set_pressure_threshold(common_info->tag, common_info->status);
            break;
#endif
        case SENSORHUB_RPC_SET_PPG_MEASURE_HIGHEST:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            set_ppg_measure_highest(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "shub rpc server ppg measure highest = %d", common_info->status);
            break;
#endif
        case SENSORHUB_RPC_SEND_SOUND_DATA:
            shub_sound_data_receive(request, reply, p);
            break;
        case SENSORHUB_RPC_SEND_STANDARD_AIR_PRESSURE:
#ifdef CONFIG_BARO
            pr_data = (rpc_shub_air_pressure_data_t *)(request->in_data);
            sensorhub_update_air_pressure_value(pr_data);
#endif
            break;
#ifdef SLEEP_INPUT_DATA_SAVE_ENABLE
        case SENSORHUB_RPC_SLEEP_INPUT_DATA_SETTING:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            set_sensorhub_sleep_input_data_flag(common_info->status);
            break;
#endif
#ifdef SENSOR_RAW_DATA_SAVE_ENABLE
        case SENSORHUB_RPC_SYNC_RAW_DATA_SETTING:
            set_sensorhub_raw_data_setting((raw_data_setting_t *)(request->in_data));
            break;
#endif
        case SENSORHUB_RPC_ENGINEERING_GYRO_SETTING:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "sensorhub rpc recive engineeering gyro setting%u", common_info->status);
            set_sensorhub_engineering_gyro_setting(common_info->status);
            break;
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
        case SENSORHUB_RPC_BLOOD_GLUCOSE_MODELING:
            bg_modeling_info_t *info = (bg_modeling_info_t *)(request->in_data);
            set_bg_modeling_info(info);
            break;
#endif
        case SENSORHUB_RPC_SYNC_SWIMMING_POOL_LENGTH:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            sensor_set_swimming_poolLen(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "shub rpc server swimming poolLen = %d", common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_ACTIVITY_RECOGNIZER_ENABLE:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            sensor_set_activity_recognizer_enable(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync activity recognzier enable = %d", common_info->status);
            break;
        case SENSORHUB_RPC_SYNC_AMBIENT_MODE_ENABLE:
            common_info = (rpc_shub_common_info_t *)(request->in_data);
            sensorhub_set_ambient_mode_enable(common_info->status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync ambient mode enable = %d", common_info->status);
            break;
        default:
            if (sensorhub_rpc_response_handle_custom(request->func_id, request->in_data, request->in_bytes, &reply->reply_data) < 0) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s enter default error!!!!, id = %d", __func__, (request->func_id));
                status = RPC_ERROR_INVALID_ARGUMENT;
                p->func_ret = status;
                reply->reply_data.size = sizeof(int);
            }
            break;
    }

    reply->request = request->myself;
    sasos_rpc_reply(reply, status);
}

static void *rpc_response_thread(void *arg)
{
    (void)arg;
    sensorhub_msg_t msg;
    rpc_event_t event;
    rpc_request_t *request;

    sasos_msg_init_queue(rpc_response_msg, 64);

    while (1) {
        if (sasos_msg_receive((sasos_msg_t *)&msg)) {
            event = (rpc_event_t)(msg.type);
            request = (rpc_request_t *)(msg.content.ptr);

            switch (event) {
                case RPC_RESPONSE_EVENT:
                    //request is malloc space
                    rpc_response_handle(request);
                    free(request);
                    break;
                default:
                    break;
            }
        }
    }

    return NULL;
}

/*
 * 一个rpc server处理一个rpc的channel的接收。rpc_shub_data_handler 是vcom task调用的。vom优先级别很高=0，thread_project_config.h中定义了。
 * vcom只能做数据的搬移和解析。不能做写文件, 和让cpu的事情, 比如发event会让走cpu。如果vom thread让出cpu后，低优先级线程抢不过vcom，就总也执行不到。
 * rpc_shub_data_handler中的request是临时的vcom里的共享内存。rpc_shub_data_handler return以后。这个request 空间就给下一个vcom数据覆盖了。所以
 * vcom发消息给其他的线程（优先级可以任意的），都要把request的内容 malloc存下来，等其他线程用完了，free掉。
 * 所有rpc server都需要开外部线程接管vcom的数据的后半部处理。 mcu: ap_rpc_server.c
 */
static rpc_status_t rpc_shub_data_handler(const rpc_request_t *request)
{
    char *buf;

    SENSOR_ASSERT(request);

    if (request->is_woken) {
        buf = (char *)malloc(sizeof(rpc_request_t) + request->in_bytes);
        if (buf == NULL) {
            return RPC_ERROR_INVALID_ARGUMENT;
        }

        memcpy(buf, request, sizeof(rpc_request_t) + request->in_bytes);

        send_event_to_rpc_task(RPC_RESPONSE_EVENT, buf);
    }
    else {}

    return RPC_SUCCESS;
}

void sensorhub_rpc_server_init(void)
{
    sensorhub_sensor_supports_init(&rpc_sensor_supports);
    rpc_response_task_pid = sasos_thread_create(rpc_response_task_stack, RPC_RESPONSE_TASK_STACK_SIZE, RPC_RESPONSE_TASK_PRIORITY, THREAD_CREATE_STACKTEST, rpc_response_thread, NULL, "rpc_response");
    if (rpc_response_task_pid < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "rpc respnose create task failed!");
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "rpc respnose create task success!, pid = %d\n", rpc_response_task_pid);
    }

    /* 注册server处理AP client请求 */
    sasos_rpc_register_request_handler(RPC_TYPE_SENSORHUB, rpc_shub_data_handler);
}

__attribute__((weak)) int sensorhub_rpc_response_handle_custom(uint32_t func_id, const void *req_data, size_t size, reply_data_t *reply_data) {
    (void)func_id;
    (void)req_data;
    (void)size;
    (void)reply_data;

    return -1;
}

__attribute__((weak)) void sensorhub_rpc_request_shutdown_custom(void) {

}
