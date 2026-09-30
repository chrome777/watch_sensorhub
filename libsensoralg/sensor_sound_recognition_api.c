#include "sensor_sound_recognition_api.h"
#include "libsensoralg_rom.h"
#include "rpc/include/sensorhub_rpc.h"

#ifdef ALGO_SUPPORT_SOUND_RECOGNITION_FUNC
#define SOUND_RECOGNITION_BUF_SIZE_MAX    128

static char sound_recognition_buf[SOUND_RECOGNITION_BUF_SIZE_MAX];
static tsrb_t sound_recognition_rb;
static struct sensor_dat_point_t sound_recog_result;
static int current_motion_times = 0;
static int motion_times_summary = 0;
static handwashing_audio_algo_context_t handwashing_audio_algo_context;

static snore_audio_algo_context_t snore_audio_algo_context;

sound_recog_algo_t handwashing_detect_algo = {
    .sound_type = SOUND_TYPE_HANDWASHING,
    .mode = SOUND_MODE_SINGLE,
    .frame_num = 2,
    .frame_len = 400,
    .overlap_len = 150,
    .data_elem_size = 2,
    .data_total_size = 0,
    .samp_rate = SOUND_SAMP_RATE_16000HZ,
};

sound_recog_algo_t snore_detect_algo = {
    .sound_type = SOUND_TYPE_SNORING,
    .mode = SOUND_MODE_CONTINUOUS,
    .frame_num = 5,
    .frame_len = 400,
    .overlap_len = 200,
    .data_elem_size = 2,
    .data_total_size = 0,
    .samp_rate = SOUND_SAMP_RATE_16000HZ,
};

sound_recog_algo_t command_detect_algo = {
    .sound_type = SOUND_TYPE_COMMAND,
    .mode = SOUND_MODE_SINGLE,
    .frame_num = 5,
    .frame_len = 400,
    .overlap_len = 150,
    .data_elem_size = 2,
    .data_total_size = 0,
    .samp_rate = SOUND_SAMP_RATE_16000HZ,
};

static uint32_t get_algo_data_size(sound_recog_algo_t algo)
{
    if (algo.data_total_size == 0 && algo.frame_len != 0 && algo.frame_num != 0 && algo.data_elem_size != 0) {
        algo.data_total_size = ((algo.frame_len - algo.overlap_len)* algo.frame_num + algo.overlap_len) * algo.data_elem_size;
    } else{
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] Invalid algo", __func__);
        return 0;
    }

    return algo.data_total_size;
}

static void sensor_algo_sound_recognition_callback(int32_t data)
{
    Sensor_Item *item = get_sensor_item(AsrSoundRecog);

    sound_recog_result.axis = SingleAxisIntSensorEvent;
    sound_recog_result.idata = data;

    if(item) {
        add_algo_data_to_ring_buf(item, (char *)&sound_recog_result, 1);
        sensor_item_exec_callback(item);
    }
}

static void handwashing_callback(handwashing_type_t res)
{
    motion_times_summary++;
    if (res == HANDWASHING_TYPE_TRUE) {
        current_motion_times++;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] res = %d\n", __func__, res);
    if (motion_times_summary < handwashing_detect_algo.frame_num) {
        return;
    }

    if (current_motion_times == 0) {
        sensor_algo_sound_recognition_callback((int32_t)SOUND_RECOG_RESULT_UNKONW);
    } else {
        sensor_algo_sound_recognition_callback((int32_t)SOUND_RECOG_RESULT_HANDWASHING);
    }
}

static void handwashing_detection_algo(int16_t *sound_data, uint32_t data_size)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] enter\n", __func__);

    /**
     * data_size:mcu传入的数据长度。
     * data_len:算法需要的数据长度。
     */
    if (handwashing_detect_algo.frame_len != handwashing_audio_algo_context.frame_len) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "frame length does not match\n");
        return;
    }

    uint32_t data_len = get_algo_data_size(handwashing_detect_algo)/handwashing_detect_algo.data_elem_size;
    if (data_size < data_len + 1000) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "not enough data for handwashing detect, need_size:%u, input_size:%u\n", data_len + 1000, data_size);
        return;
    }

    int frame_len;
    float *input_data = NULL;
    int index = 0;
    int overlap_len = handwashing_detect_algo.overlap_len;

    motion_times_summary = 0;
    current_motion_times = 0;

    frame_len = handwashing_audio_algo_context.frame_len;
    input_data = malloc(frame_len * sizeof(float));
    if (input_data == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "not enough space for input data\n");
    }

    while (index + frame_len <= data_len) {
        for (int i = 0; i < frame_len; i++) {
            input_data[i] = (float)sound_data[i + index];
        }
        sensor_algo_handwashing_audio_process(&handwashing_audio_algo_context, input_data, frame_len, handwashing_callback);
        index = index + frame_len - overlap_len;
    }

    free(input_data);
}

static void snore_callback(snore_type_t res) {
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] res = %d\n", __func__, res);
    sensor_algo_sound_recognition_callback((int32_t)res);
}

static void snore_detection_algo(int16_t *sound_data, uint32_t data_size)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] enter\n", __func__);

    if (snore_detect_algo.frame_len != snore_audio_algo_context.frame_len ||
        snore_detect_algo.frame_len - snore_detect_algo.overlap_len != snore_audio_algo_context.frame_shift) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "not enough space for algo\n");
        return;
    }

    uint32_t data_len = get_algo_data_size(snore_detect_algo)/snore_detect_algo.data_elem_size;
        if (data_size < data_len + 1000) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "not enough data for snore detect, need_size:%u, input_size:%u\n", data_len + 1000, data_size);
            return;
        }

        float *input_data = NULL;

        input_data = malloc(data_len * sizeof(float));
        if (input_data == NULL) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "not enough space for input data\n");
        }
        for (int i = 0;i < data_len;i++) {
            input_data[i] = (float)sound_data[i];
        }
        sensor_algo_snore_audio_process(&snore_audio_algo_context, input_data, data_len, snore_callback);
        free(input_data);

}

static void command_detection_algo(int16_t *sound_data, uint32_t data_len)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] enter\n", __func__);
}

void sensor_sound_recognition_init_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] enter\n", __func__);

    int stack_size;
    /* handwashing audio */
    sensor_algo_handwashing_audio_context_set_default_value(&handwashing_audio_algo_context);
    stack_size = sensor_algo_handwashing_audio_get_operation_cache_size(&handwashing_audio_algo_context);
    handwashing_audio_algo_context.operation_cache = malloc(stack_size);
    if (handwashing_audio_algo_context.operation_cache == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "not enough space for algo\n");
    }
    handwashing_audio_algo_context.parent = NULL;
    handwashing_audio_algo_context.energe_threshold = 0.0120f;

    sensor_algo_handwashing_audio_init(&handwashing_audio_algo_context);

#ifdef ALGO_SUPPORT_SNORE_DETECTION_FUNC
    /* snore */
    sensor_algo_snore_audio_context_set_default_value(&snore_audio_algo_context);
    stack_size = sensor_algo_snore_audio_get_operation_cache_size(&snore_audio_algo_context);
    snore_audio_algo_context.operation_cache = malloc(stack_size);
    if (snore_audio_algo_context.operation_cache == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "not enough space for algo\n");
    }
    snore_audio_algo_context.parent = NULL;
    sensor_algo_snore_audio_init(&snore_audio_algo_context);
#endif
    /* command */
}

void sensor_sound_recognition_process_api(SensorType type, void *data, uint32_t size)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] enter\n", __func__);
    rpc_shub_audio_info_t *audio_info = (rpc_shub_audio_info_t *)data;
    uint8_t algo_flags = audio_info->flags;

    if (algo_flags & (1 << SOUND_TYPE_HANDWASHING)) {
        /* handwashing audio */
        handwashing_detection_algo((int16_t *)((uint8_t *)audio_info->data + 1000), size);
    }
#ifdef ALGO_SUPPORT_SNORE_DETECTION_FUNC
    else if (algo_flags & (1 << SOUND_TYPE_SNORING)) {
        /* snore */
        snore_detection_algo((int16_t *)((uint8_t *)audio_info->data + 1000), size);
    }
#endif
    else if (algo_flags & (1 << SOUND_TYPE_COMMAND)) {
        /* command */
        // command_detection_algo((int16_t *)((uint8_t *)audio_info->data + 1000), size);
    }
}

void sensor_sound_recognition_clean_up_api(SensorType type)
{
    (void)type;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] enter\n", __func__);

    /* handwashing audio */
    free(handwashing_audio_algo_context.operation_cache);
    handwashing_audio_algo_context.operation_cache = NULL;

#ifdef ALGO_SUPPORT_SNORE_DETECTION_FUNC
    /* snore */
    free(snore_audio_algo_context.operation_cache);
    snore_audio_algo_context.operation_cache = NULL;
#endif
    /* command */
}

void sensor_sound_recognition_tsrb_init(Sensor_Item *item)
{
    tsrb_init(&sound_recognition_rb, &(sound_recognition_buf[0]), SOUND_RECOGNITION_BUF_SIZE_MAX);
    item->rb = &sound_recognition_rb;
    item->rb_min_size = sizeof(struct sensor_dat_point_t);
}

#endif

