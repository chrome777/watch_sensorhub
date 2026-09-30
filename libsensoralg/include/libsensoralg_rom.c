#include <sys/cdefs.h>
#include <stdint.h>
#include <string.h>

#define STEP_COUNTER_ALGO_ENABLE 1

//#include "libsensoralg_rom.h"
#include "sensor_algo_data.h"
#include "asr_algo_os_support.h"
#include "hand_up_algo_api.h"
#include "light_off_algo_api.h"
#include "activity_recognizer_algo_api.h"
#include "fall_detection_algo_api.h"
#if STEP_COUNTER_ALGO_ENABLE
#include "step_counter_algo_api.h"
#endif
#include "twotap_detection_algo_api.h"
#include "gesture_recognizer_algo_api.h"
#include "handwashing_audio_algo_api.h"
#include "handwashing_detection_algo_api.h"
#include "snore_audio_algo_api.h"
#include "blood_glucose_algo_api.h"
#include "swimming_analysis_algo_api.h"
#include "blood_pressure_algo_api.h"
#include "exercise_algo_api.h"

extern char _start_base;
extern char _etext;
void _start(void);

/* SASOS has data and bss; sensoralg_rom has not data and bss, only text */
const char *libsensoralg_rom_version_get_string(void)
{
    return libsensoralg_get_version();
}

bool libsensoralg_rom_address_in_code(uintptr_t address)
{
    uintptr_t offset = (uintptr_t)_start - (uintptr_t)&_start_base;

    return address >= (uintptr_t)&_start_base + offset && address < (uintptr_t)&_etext + offset;
}

/* hand_up_algo_api.c */
uint32_t libsensoralg_hand_up_get_operation_cache_size(hand_up_algo_context_t *context)
{
    return sensor_algo_hand_up_get_operation_cache_size(context);
}

void libsensoralg_hand_up_context_set_default_value(hand_up_algo_context_t *context)
{
    sensor_algo_hand_up_context_set_default_value(context);
}

void libsensoralg_hand_up_init(hand_up_algo_context_t *context)
{
    sensor_algo_hand_up_init(context);
}

void libsensoralg_hand_up_process(hand_up_algo_context_t *context, void *data, hand_up_cb cb)
{
    sensor_algo_hand_up_process(context, data, cb);
}

/* light_off_algo_api.c  */
uint32_t libsensoralg_light_off_get_operation_cache_size(light_off_algo_context_t *context)
{
    return sensor_algo_light_off_get_operation_cache_size(context);
}

void libsensoralg_light_off_context_set_default_value(light_off_algo_context_t *context)
{
    sensor_algo_light_off_context_set_default_value(context);
}

void libsensoralg_light_off_init(light_off_algo_context_t *context)
{
    sensor_algo_light_off_init(context);
}

void libsensoralg_light_off_process(light_off_algo_context_t *context, void *data, light_off_cb cb)
{
    sensor_algo_light_off_process(context, data, cb);
}

/* activity_recognizer_algo_api.c */
uint32_t libsensoralg_activity_recognizer_get_operation_cache_size(activity_recognizer_algo_context_t *context)
{
    return sensor_algo_activity_recognizer_get_operation_cache_size(context);
}

void libsensoralg_activity_recognizer_context_set_default_value(activity_recognizer_algo_context_t *context)
{
    sensor_algo_activity_recognizer_context_set_default_value(context);
}

void libsensoralg_activity_recognizer_init(activity_recognizer_algo_context_t *context, activity_recognizer_cb act_rec_cb)
{
    return sensor_algo_activity_recognizer_init(context, act_rec_cb);
}

void libsensoralg_activity_recognizer_process(activity_recognizer_algo_context_t *context, void *data)
{
    return sensor_algo_activity_recognizer_process(context, data);
}

void libsensoralg_activity_recognizer_push_rri(activity_recognizer_algo_context_t *context, float data)
{
    return sensor_algo_activity_recognizer_push_rri(context, data);
}

void libsensoralg_activity_recognizer_current_status(activity_recognizer_algo_context_t *context)
{
    return sensor_algo_activity_recognizer_current_status(context);
}

const char *libsensoralg_activity_get_activity_type(int type)
{
    return get_activity_type(type);
}

/* fall_detection_algo_api.c */
uint32_t libsensoralg_fall_detection_get_operation_cache_size(fall_detect_context_t *context)
{
    return sensor_algo_fall_detection_get_operation_cache_size(context);
}

void libsensoralg_fall_detection_context_set_default_value(fall_detect_context_t *context)
{
    sensor_algo_fall_detection_context_set_default_value(context);
}

void libsensoralg_fall_detection_init(fall_detect_context_t *context)
{
    sensor_algo_fall_detection_init(context);
}

void libsensoralg_fall_detection_process(fall_detect_context_t *context, void *data, fall_detection_cb cb)
{
    sensor_algo_fall_detection_process(context, data, cb);
}

#if STEP_COUNTER_ALGO_ENABLE
/*  step_counter_algo_api.c */
uint32_t libsensoralg_step_get_operation_cache_size(step_counter_algo_context_t *context)
{
    return sensor_algo_step_get_operation_cache_size(context);
}

void libsensoralg_step_context_set_default_value(step_counter_algo_context_t *context)
{
    return sensor_algo_step_context_set_default_value(context);
}

void libsensoralg_step_init(step_counter_algo_context_t *context)
{
    return sensor_algo_step_init(context);
}

void libsensoralg_step_process(step_counter_algo_context_t *context, void *data, step_counter_cb counter_cb, step_detector_cb detector_cb, step_process_result_cb process_result_cb)
{
    return sensor_algo_step_process(context, data, counter_cb, detector_cb, process_result_cb);
}
#endif /* STEP_COUNTER_ALGO_ENABLE */

/* twotap_detection_algo_api.c */
uint32_t libsensoralg_twotap_detection_get_operation_cache_size(twotap_detection_algo_context_t *context)
{
    return sensor_algo_twotap_detection_get_operation_cache_size(context);
}

void libsensoralg_twotap_detection_context_set_default_value(twotap_detection_algo_context_t *context)
{
    sensor_algo_twotap_detection_context_set_default_value(context);
}

void libsensoralg_twotap_detection_init(twotap_detection_algo_context_t *context)
{
    sensor_algo_twotap_detection_init(context);
}

void libsensoralg_twotap_detection_process(twotap_detection_algo_context_t *context, void *data, Gesture_cb cb)
{
    sensor_algo_twotap_detection_process(context, data, cb);
}

/* handwashing_audio_algo_api.c */
uint32_t libsensoralg_handwashing_audio_get_operation_cache_size(handwashing_audio_algo_context_t *context)
{
    return sensor_algo_handwashing_audio_get_operation_cache_size(context);
}

void libsensoralg_handwashing_audio_set_default_value(handwashing_audio_algo_context_t *context)
{
    sensor_algo_handwashing_audio_set_default_value(context);
}

void libsensoralg_handwashing_audio_init(handwashing_audio_algo_context_t *context)
{
    sensor_algo_handwashing_audio_init(context);
}

void libsensoralg_handwashing_audio_process(handwashing_audio_algo_context_t *context, float *input, int input_len, handwashing_audio_cb cb)
{
    sensor_algo_handwashing_audio_process(context, input, input_len, cb);
}

/* gesture_recognizer_algo_api.c */
uint32_t libsensoralg_gesture_recognizer_get_operation_cache_size(gesture_recognizer_algo_context_t *context)
{
    return sensor_algo_gesture_recognizer_get_operation_cache_size(context);
}

void libsensoralg_gesture_recognizer_context_set_default_value(gesture_recognizer_algo_context_t *context)
{
    sensor_algo_gesture_recognizer_context_set_default_value(context);
}

void libsensoralg_gesture_recognizer_init(gesture_recognizer_algo_context_t *context)
{
    sensor_algo_gesture_recognizer_init(context);
}

void libsensoralg_gesture_recognizer_process(gesture_recognizer_algo_context_t *context, void *data, gesture_recognizer_cb cb)
{
    sensor_algo_gesture_recognizer_process(context, data, cb);
}

/* handwashing_detection_algo_api.c */
uint32_t libsensoralg_handwashing_detection_get_operation_cache_size(handwashing_detect_context_t *context) {
    return sensor_algo_handwashing_detection_get_operation_cache_size(context);
}

void libsensoralg_handwashing_detection_context_set_default_value(handwashing_detect_context_t *context) {
    sensor_algo_handwashing_detection_context_set_default_value(context);
}

void libsensoralg_handwashing_detection_init(handwashing_detect_context_t *context) {
    sensor_algo_handwashing_detection_init(context);
}

void libsensoralg_handwashing_detection_process(handwashing_detect_context_t *context, void *data, handwashing_detection_cb cb) {
    sensor_algo_handwashing_detection_process(context, data, cb);
}

/* snore_audio_algo_api.c */
uint32_t libsensoralg_snore_audio_get_operation_cache_size(snore_audio_algo_context_t *context) {
    return sensor_algo_snore_audio_get_operation_cache_size(context);
}

void libsensoralg_snore_audio_context_set_default_value(snore_audio_algo_context_t *context) {
    sensor_algo_snore_audio_context_set_default_value(context);
}

void libsensoralg_snore_audio_init(snore_audio_algo_context_t *context) {
    sensor_algo_snore_audio_init(context);
}

void libsensoralg_snore_audio_process(snore_audio_algo_context_t *context, void *data, int data_len, snore_audio_cb cb) {
    sensor_algo_snore_audio_process(context, data, data_len, cb);
}

/* blood_glucose_algo_api.c */
uint32_t libsensoralg_blood_glucose_get_operation_cache_size(blood_glucose_algo_context_t *context) {
    return sensor_algo_blood_glucose_get_operation_cache_size(context);
}

void libsensoralg_blood_glucose_context_set_default_value(blood_glucose_algo_context_t *context) {
    sensor_algo_blood_glucose_context_set_default_value(context);
}

void libsensoralg_blood_glucose_init(blood_glucose_algo_context_t *context) {
    sensor_algo_blood_glucose_init(context);
}

void libsensoralg_blood_glucose_process(blood_glucose_algo_context_t *context, void *data, int data_len, blood_glucose_cb cb) {
    sensor_algo_blood_glucose_process(context, data, data_len, cb);
}

/* swimming_analysis_algo_api.c*/
uint32_t libsensoralg_swimming_analysis_get_operation_cache_size(swimming_analysis_algo_context_t *context)
{
    return sensor_algo_swimming_analysis_get_operation_cache_size(context);
}

void libsensoralg_swimming_analysis_context_set_default_value(swimming_analysis_algo_context_t *context)
{
    sensor_algo_swimming_analysis_context_set_default_value(context);
}

void libsensoralg_swimming_analysis_init(swimming_analysis_algo_context_t *context, swimming_analysis_cb swim_ala_cb)
{
    sensor_algo_swimming_analysis_init(context, swim_ala_cb);
}

void libsensoralg_swimming_analysis_process(swimming_analysis_algo_context_t *context, void *data)
{
    sensor_algo_swimming_analysis_process(context, (sensor_data_t *) data);
}

void libsensoralg_swimming_analysis_set_poollen(swimming_analysis_algo_context_t *context, int poolLen)
{
    sensor_algo_swimming_analysis_set_poollen(context, poolLen);
}

void libsensoralg_swimming_analysis_check_residue(swimming_analysis_algo_context_t *context)
{
    sensor_algo_swimming_analysis_check_residue(context);
}

/* blood_pressure_algo_api.c */
uint32_t libsensoralg_blood_pressure_get_operation_cache_size(blood_pressure_algo_context_t *context) {
    return sensor_algo_blood_pressure_get_operation_cache_size(context);
}

void libsensoralg_blood_pressure_context_set_default_value(blood_pressure_algo_context_t *context) {
    sensor_algo_blood_pressure_context_set_default_value(context);
}

void libsensoralg_blood_pressure_init(blood_pressure_algo_context_t *context) {
    sensor_algo_blood_pressure_init(context);
}

void libsensoralg_blood_pressure_process(blood_pressure_algo_context_t *context, void *data, int data_len, blood_pressure_cb cb) {
    sensor_algo_blood_pressure_process(context, data, data_len, cb);
}

/* exercise_algo_api.c */
uint32_t libsensoralg_exercise_get_operation_cache_size(exercise_algo_context_t *context) {
    return sensor_algo_exercise_get_operation_cache_size(context);
}

void libsensoralg_exercise_context_set_default_value(exercise_algo_context_t *context) {
    sensor_algo_exercise_context_set_default_value(context);
}

void libsensoralg_exercise_init(exercise_algo_context_t *context) {
    sensor_algo_exercise_init(context);
}

void libsensoralg_exercise_process(exercise_algo_context_t *context, sensor_data_t *input, exercise_algo_callback cb) {
    sensor_algo_exercise_process(context, input, cb);
}


__section(".export")
static const uintptr_t export_symbols[] = {
    (uintptr_t)libsensoralg_rom_version_get_string,
    (uintptr_t)libsensoralg_rom_address_in_code,
    /* hand_up_algo_api.c */
    (uintptr_t)libsensoralg_hand_up_get_operation_cache_size,
    (uintptr_t)libsensoralg_hand_up_context_set_default_value,
    (uintptr_t)libsensoralg_hand_up_init,
    (uintptr_t)libsensoralg_hand_up_process,
    /* light_off_algo_api.c  */
    (uintptr_t)libsensoralg_light_off_get_operation_cache_size,
    (uintptr_t)libsensoralg_light_off_context_set_default_value,
    (uintptr_t)libsensoralg_light_off_init,
    (uintptr_t)libsensoralg_light_off_process,
    /* activity_recognizer_algo_api.c */
    (uintptr_t)libsensoralg_activity_recognizer_get_operation_cache_size,
    (uintptr_t)libsensoralg_activity_recognizer_context_set_default_value,
    (uintptr_t)libsensoralg_activity_recognizer_init,
    (uintptr_t)libsensoralg_activity_recognizer_process,
    (uintptr_t)libsensoralg_activity_recognizer_push_rri,
    (uintptr_t)libsensoralg_activity_recognizer_current_status,
    (uintptr_t)libsensoralg_activity_get_activity_type,
    /* fall_detection_algo_api.c */
    (uintptr_t)libsensoralg_fall_detection_get_operation_cache_size,
    (uintptr_t)libsensoralg_fall_detection_context_set_default_value,
    (uintptr_t)libsensoralg_fall_detection_init,
    (uintptr_t)libsensoralg_fall_detection_process,
#if STEP_COUNTER_ALGO_ENABLE
    /*  step_counter_algo_api.c */
    (uintptr_t)libsensoralg_step_get_operation_cache_size,
    (uintptr_t)libsensoralg_step_context_set_default_value,
    (uintptr_t)libsensoralg_step_init,
    (uintptr_t)libsensoralg_step_process,
#endif
    /* twotap_detection_algo_api.c */
    (uintptr_t)libsensoralg_twotap_detection_get_operation_cache_size,
    (uintptr_t)libsensoralg_twotap_detection_context_set_default_value,
    (uintptr_t)libsensoralg_twotap_detection_init,
    (uintptr_t)libsensoralg_twotap_detection_process,
    /* gesture_recognizer_algo_api.c */
    (uintptr_t)libsensoralg_gesture_recognizer_get_operation_cache_size,
    (uintptr_t)libsensoralg_gesture_recognizer_context_set_default_value,
    (uintptr_t)libsensoralg_gesture_recognizer_init,
    (uintptr_t)libsensoralg_gesture_recognizer_process,
    /* handwashing_audio_algo_api.c */
    (uintptr_t)libsensoralg_handwashing_audio_get_operation_cache_size,
    (uintptr_t)libsensoralg_handwashing_audio_set_default_value,
    (uintptr_t)libsensoralg_handwashing_audio_init,
    (uintptr_t)libsensoralg_handwashing_audio_process,
    /* handwashing_detection_algo_api.c */
    (uintptr_t)libsensoralg_handwashing_detection_get_operation_cache_size,
    (uintptr_t)libsensoralg_handwashing_detection_context_set_default_value,
    (uintptr_t)libsensoralg_handwashing_detection_init,
    (uintptr_t)libsensoralg_handwashing_detection_process,
    /* snore_audio_algo_api.c */
    (uintptr_t)libsensoralg_snore_audio_get_operation_cache_size,
    (uintptr_t)libsensoralg_snore_audio_context_set_default_value,
    (uintptr_t)libsensoralg_snore_audio_init,
    (uintptr_t)libsensoralg_snore_audio_process,
    /* blood_glucose_algo_api.c */
    (uintptr_t)libsensoralg_blood_glucose_get_operation_cache_size,
    (uintptr_t)libsensoralg_blood_glucose_context_set_default_value,
    (uintptr_t)libsensoralg_blood_glucose_init,
    (uintptr_t)libsensoralg_blood_glucose_process,
    /* swimming_analysis_algo_api.c*/
    (uintptr_t)libsensoralg_swimming_analysis_get_operation_cache_size,
    (uintptr_t)libsensoralg_swimming_analysis_context_set_default_value,
    (uintptr_t)libsensoralg_swimming_analysis_init,
    (uintptr_t)libsensoralg_swimming_analysis_process,
    (uintptr_t)libsensoralg_swimming_analysis_set_poollen,
    (uintptr_t)libsensoralg_swimming_analysis_check_residue,
    /* blood_pressure_algo_api.c */
    (uintptr_t)libsensoralg_blood_pressure_get_operation_cache_size,
    (uintptr_t)libsensoralg_blood_pressure_context_set_default_value,
    (uintptr_t)libsensoralg_blood_pressure_init,
    (uintptr_t)libsensoralg_blood_pressure_process,
    /* exercise_algo_api.c */
    (uintptr_t)libsensoralg_exercise_get_operation_cache_size,
    (uintptr_t)libsensoralg_exercise_context_set_default_value,
    (uintptr_t)libsensoralg_exercise_init,
    (uintptr_t)libsensoralg_exercise_process,
};

__naked __section(".text.init.enter") __used
void _start(void)
{
    __asm__ ("j _rom_init");
}

static int __used _rom_init(uintptr_t *symbols, size_t num)
{
    size_t export_num = sizeof(export_symbols) / sizeof(uintptr_t);
    uintptr_t offset = (uintptr_t)_start - (uintptr_t)&_start_base;

    if (export_num != num) {
        return -1;
    }

    const uintptr_t *src = export_symbols;
    uintptr_t *dst = symbols;

    while (num--) {
        *dst++ = *src++ + offset;
    }

    return 0;
}
