#ifndef __SENSORHUB_PRIVATE__
#define __SENSORHUB_PRIVATE__

#ifndef SENSOR_HUB_APP
/* 3607 sensor hub run on CR5 */
#include "../libsensoralg/include/activity_recognizer_algo_api.h"
#include "../libsensoralg/include/fall_detection_algo_api.h"
#include "../libsensoralg/include/hand_up_algo_api.h"
#include "../libsensoralg/include/light_off_algo_api.h"
#include "../libsensoralg/include/step_counter_algo_api.h"
#include "../libsensoralg/include/twotap_detection_algo_api.h"
#include "../libsensoralg/include/gesture_recognizer_algo_api.h"
/* sensor_board_api.c */
#include "../../common/i2c.h"
/* PRODUCT_CONFIG_DIR */
#include "lv_drv_conf.h"
#ifndef BUILD_IN_PC_SIMULATOR
#include "../../board.h"
#endif

/* LVGL_DIR */
#include "lvgl/src/lv_misc/lv_ll.h"
#include "lvgl/src/lv_misc/lv_mem.h"
#include "lvgl/src/lv_hal/lv_hal_tick.h"
#include "lvgl/src/lv_misc/lv_tsrb.h"
#include "lvgl/src/lv_misc/lv_debug.h"
#include "lvgl/hal/hal.h"

#else

/* sensor hub run on a single app */
#include <stdint.h>
#include <stdbool.h>
#include "sasos.h"
#include "include/libsensoralg_rom.h"
#include "board_config.h"

/* sensor_board_api.c */
//#include "private.h"
#include "lv_ll.h"
#include "lv_tsrb.h"

typedef signed char int8_t;
typedef signed short int int16_t;

typedef unsigned char uint8_t;
typedef unsigned short int uint16_t;


#ifdef __cplusplus
extern "C" {
#endif

/* 为了方便UI从craneg 移植代码进来方便,一些通用的函数就不直接换成libalgo_rom.c里的接口，而是这样define中转一下 */
/* sasos.h */
#define printf    sasos_printf
#define malloc    sasos_mem_malloc
#define free      sasos_mem_free
#define realloc   sasos_mem_realloc
#define calloc    sasos_mem_calloc
#define memalign  sasos_mem_memalign

/* activity_recognizer_algo_api.h */
#define sensor_algo_activity_recognizer_get_operation_cache_size  libsensoralg_activity_recognizer_get_operation_cache_size
#define sensor_algo_activity_recognizer_context_set_default_value libsensoralg_activity_recognizer_context_set_default_value
#define sensor_algo_activity_recognizer_init                      libsensoralg_activity_recognizer_init
#define sensor_algo_activity_recognizer_reset                     libsensoralg_activity_recognizer_reset
#define sensor_algo_activity_recognizer_process                   libsensoralg_activity_recognizer_process
#define sensor_algo_activity_recognizer_push_rri                   libsensoralg_activity_recognizer_push_rri
#define sensor_algo_activity_recognizer_current_status            libsensoralg_activity_recognizer_current_status

#define sensor_algo_fall_detection_context_set_default_value      libsensoralg_fall_detection_context_set_default_value
#define sensor_algo_fall_detection_get_operation_cache_size       libsensoralg_fall_detection_get_operation_cache_size
#define sensor_algo_fall_detection_init                           libsensoralg_fall_detection_init
#define sensor_algo_fall_detection_process                        libsensoralg_fall_detection_process

#define sensor_algo_hand_up_context_set_default_value             libsensoralg_hand_up_context_set_default_value
#define sensor_algo_hand_up_get_operation_cache_size              libsensoralg_hand_up_get_operation_cache_size
#define sensor_algo_hand_up_init                                  libsensoralg_hand_up_init
#define sensor_algo_hand_up_process                               libsensoralg_hand_up_process

#define sensor_algo_light_off_context_set_default_value           libsensoralg_light_off_context_set_default_value
#define sensor_algo_light_off_get_operation_cache_size            libsensoralg_light_off_get_operation_cache_size
#define sensor_algo_light_off_init                                libsensoralg_light_off_init
#define sensor_algo_light_off_process                             libsensoralg_light_off_process

#define sensor_algo_step_context_set_default_value                libsensoralg_step_context_set_default_value
#define sensor_algo_step_get_operation_cache_size                 libsensoralg_step_get_operation_cache_size
#define sensor_algo_step_init                                     libsensoralg_step_init
#define sensor_algo_step_process                                  libsensoralg_step_process

#define sensor_algo_twotap_detection_get_operation_cache_size     libsensoralg_twotap_detection_get_operation_cache_size
#define sensor_algo_twotap_detection_context_set_default_value    libsensoralg_twotap_detection_context_set_default_value
#define sensor_algo_twotap_detection_init                         libsensoralg_twotap_detection_init
#define sensor_algo_twotap_detection_process                      libsensoralg_twotap_detection_process

#define sensor_algo_gesture_recognizer_get_operation_cache_size  libsensoralg_gesture_recognizer_get_operation_cache_size
#define sensor_algo_gesture_recognizer_context_set_default_value libsensoralg_gesture_recognizer_context_set_default_value
#define sensor_algo_gesture_recognizer_init                       libsensoralg_gesture_recognizer_init
#define sensor_algo_gesture_recognizer_process                    libsensoralg_gesture_recognizer_process

#define sensor_algo_handwashing_detection_get_operation_cache_size     libsensoralg_handwashing_detection_get_operation_cache_size
#define sensor_algo_handwashing_detection_context_set_default_value    libsensoralg_handwashing_detection_context_set_default_value
#define sensor_algo_handwashing_detection_init                         libsensoralg_handwashing_detection_init
#define sensor_algo_handwashing_detection_process                      libsensoralg_handwashing_detection_process

#define sensor_algo_handwashing_audio_get_operation_cache_size     libsensoralg_handwashing_audio_get_operation_cache_size
#define sensor_algo_handwashing_audio_context_set_default_value    libsensoralg_handwashing_audio_set_default_value
#define sensor_algo_handwashing_audio_init                         libsensoralg_handwashing_audio_init
#define sensor_algo_handwashing_audio_process                      libsensoralg_handwashing_audio_process

#define sensor_algo_snore_audio_get_operation_cache_size     libsensoralg_snore_audio_get_operation_cache_size
#define sensor_algo_snore_audio_context_set_default_value    libsensoralg_snore_audio_context_set_default_value
#define sensor_algo_snore_audio_init                         libsensoralg_snore_audio_init
#define sensor_algo_snore_audio_process                      libsensoralg_snore_audio_process

#define sensor_algo_blood_glucose_get_operation_cache_size         libsensoralg_blood_glucose_get_operation_cache_size
#define sensor_algo_blood_glucose_context_set_default_value        libsensoralg_blood_glucose_context_set_default_value
#define sensor_algo_blood_glucose_init                             libsensoralg_blood_glucose_init
#define sensor_algo_blood_glucose_process                          libsensoralg_blood_glucose_process

#define sensor_algo_blood_pressure_get_operation_cache_size        libsensoralg_blood_pressure_get_operation_cache_size
#define sensor_algo_blood_pressure_context_set_default_value       libsensoralg_blood_pressure_context_set_default_value
#define sensor_algo_blood_pressure_init                            libsensoralg_blood_pressure_init
#define sensor_algo_blood_pressure_process                         libsensoralg_blood_pressure_process

#ifndef ALGO_SUPPORT_SWIMMING_ANALYSIS_IN_SHUB
#define sensor_algo_swimming_analysis_get_operation_cache_size     libsensoralg_swimming_analysis_get_operation_cache_size
#define sensor_algo_swimming_analysis_context_set_default_value    libsensoralg_swimming_analysis_context_set_default_value
#define sensor_algo_swimming_analysis_init                         libsensoralg_swimming_analysis_init
#define sensor_algo_swimming_analysis_process                      libsensoralg_swimming_analysis_process
#define sensor_algo_swimming_analysis_set_poollen                  libsensoralg_swimming_analysis_set_poollen
#define sensor_algo_swimming_analysis_check_residue                libsensoralg_swimming_analysis_check_residue
#endif

#define sensor_algo_elliptical_rowing_get_operation_cache_size        libsensoralg_exercise_get_operation_cache_size
#define sensor_algo_elliptical_rowing_context_set_default_value       libsensoralg_exercise_context_set_default_value
#define sensor_algo_elliptical_rowing_init                            libsensoralg_exercise_init
#define sensor_algo_elliptical_rowing_process                         libsensoralg_exercise_process

#endif
#ifdef __cplusplus
}
#endif
#endif
