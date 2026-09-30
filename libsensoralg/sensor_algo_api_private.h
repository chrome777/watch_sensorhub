#ifndef __SENSOR_ALGO_API_PRIVATE_H__
#define __SENSOR_ALGO_API_PRIVATE_H__

#include "board_config.h"
#include "common_step_counter_api.h"
#include "sensor_heartrate_api.h"
#include "sensor_accel_gyro_mag_api.h"
#include "sensor_tilt_api.h"
#include "sensor_activity_recognizer_api.h"
#include "sensor_compass_api.h"
#include "sensor_orientation_api.h"
#include "sensor_wakeup_api.h"

#include "sensor_als_api.h"
#include "sensor_baro_api.h"
#include "sensor_uv_api.h"
#include "sensor_temperature_api.h"
#include "sensor_ps_api.h"
#include "sensor_3in1_api.h"

#include "sensor_fall_detection_api.h"
#include "sensor_twotap_detection_api.h"
#include "sensor_gesture_recognizer_api.h"
#include "sensor_sound_recognition_api.h"
#include "sensor_handwashing_detection_api.h"
#include "sensor_blood_glucose_api.h"
#include "sensor_swimming_analysis_api.h"
#include "sensor_blood_pressure_api.h"
#include "sensor_elliptical_rowing_api.h"
#include "sensor_vad_raw_api.h"

#ifndef ALGO_SUPPORT_ACCEL_FUNC
#define sensor_accel_tsrb_init                      NULL
#endif

#ifndef ALGO_SUPPORT_GYRO_FUNC
#define sensor_gyro_tsrb_init                       NULL
#endif

#ifndef ALGO_SUPPORT_MAG_FUNC
#define sensor_mag_tsrb_init                        NULL
#endif

#ifndef ALGO_SUPPORT_3IN1_FUNC
#define sensor_algo_3in1_tsrb_init                  NULL
#endif

#ifndef ALGO_SUPPORT_STEP_FUNC
#define common_algo_step_init                       NULL
#define common_algo_step_process                    NULL
#define common_algo_step_clean_up                   NULL
#define common_algo_step_tsrb_init                  NULL
#endif

#ifndef ALGO_SUPPORT_HEARTRATE_FUNC
#define sensor_algo_heartrate_init                  NULL
#define sensor_algo_heartrate_process               NULL
#define sensor_algo_heartrate_clean_up              NULL
#define sensor_algo_heartrate_tsrb_init             NULL
#endif

#ifndef ALGO_SUPPORT_TILT_FUNC
#define sensor_algo_tilt_init_api                   NULL
#define sensor_algo_tilt_process_api                NULL
#define sensor_algo_tilt_clean_up_api               NULL
#define sensor_algo_tilt_tsrb_init                  NULL
#endif

#ifndef ALGO_SUPPORT_ACTIVITY_RECOGNIZER_FUNC
#define sensor_algo_activity_recognizer_init_api    NULL
#define sensor_algo_activity_recognizer_process_api NULL
#define sensor_algo_activity_recognizer_cleanup_api NULL
#define sensor_algo_activity_recognizer_tsrb_init   NULL
#endif

#ifndef ALGO_SUPPORT_COMPASS_FUNC
#define sensor_algo_compass_init_api                NULL
#define sensor_algo_compass_process_api             NULL
#define sensor_algo_compass_clean_up_api            NULL
#define sensor_algo_compass_tsrb_init               NULL
#endif

#ifndef ALGO_SUPPORT_FALL_DETECTION_FUNC
#define sensor_algo_fall_detection_init_api         NULL
#define sensor_algo_fall_detection_process_api      NULL
#define sensor_algo_fall_detection_cleanup_api      NULL
#define sensor_algo_fall_detection_tsrb_init        NULL
#endif

#ifndef ALGO_SUPPORT_ALS_FUNC
#define sensor_algo_als_light_tsrb_init             NULL
#endif

#ifndef ALGO_SUPPORT_BARO_FUNC
#define sensor_baro_tsrb_init                       NULL
#endif

#ifndef ALGO_SUPPORT_PS_FUNC
#define sensor_ps_tsrb_init                         NULL
#endif

#ifndef ALGO_SUPPORT_TEMPERATURE_FUNC
#define sensor_temperature_tsrb_init                NULL
#endif

#ifndef ALGO_SUPPORT_UV_FUNC
#define sensor_uv_tsrb_init                         NULL
#endif

#ifndef ALGO_SUPPORT_TWOTAP_DETECTION_FUNC
#define sensor_algo_twotap_detection_init_api       NULL
#define sensor_algo_twotap_detection_process_api    NULL
#define sensor_algo_twotap_detection_clean_up_api   NULL
#define sensor_algo_twotap_detection_tsrb_init      NULL
#endif

#ifndef ALGO_SUPPORT_GESTURE_RECOGNIZER_FUNC
#define sensor_algo_gesture_recognizer_init_api     NULL
#define sensor_algo_gesture_recognizer_process_api  NULL
#define sensor_algo_gesture_recognizer_clean_up_api NULL
#define sensor_algo_gesture_recognizer_tsrb_init    NULL
#endif

#ifndef ALGO_SUPPORT_ORIENTATION_FUNC
#define sensor_algo_orientation_init                NULL
#define sensor_algo_orientation_process             NULL
#define sensor_algo_orientation_clean_up            NULL
#define sensor_algo_orientation_tsrb_init           NULL
#endif

#ifndef ALGO_SUPPORT_SOUND_RECOGNITION_FUNC
#define sensor_sound_recognition_init_api     NULL
#define sensor_sound_recognition_process_api  NULL
#define sensor_sound_recognition_clean_up_api NULL
#define sensor_sound_recognition_tsrb_init    NULL
#endif

#ifndef ALGO_SUPPORT_HANDWASHING_DETECTION_FUNC
#define sensor_algo_handwashing_detection_init_api     NULL
#define sensor_algo_handwashing_detection_tsrb_init    NULL
#define sensor_algo_handwashing_detection_clean_up_api NULL
#define sensor_algo_handwashing_detection_process_api  NULL
#endif

#ifndef ALGO_SUPPORT_SWIMMING_ANALYSIS_FUNC
#define sensor_algo_swimming_analysis_init_api NULL
#define sensor_algo_swimming_analysis_tsrb_init NULL
#define sensor_algo_swimming_analysis_clean_up_api NULL
#define sensor_algo_swimming_analysis_process_api NULL
#endif

#ifndef ALGO_SUPPORT_WAKEUP_FUNC
#define sensor_algo_wakeup_init                    NULL
#define sensor_algo_wakeup_process                 NULL
#define sensor_algo_wakeup_clean_up                NULL
#define sensor_algo_wakeup_tsrb_init               NULL
#endif

#ifndef USE_BG_ALGO
#define sensor_algo_blood_glucose_init_api                    NULL
#define sensor_algo_blood_glucose_process_api                 NULL
#define sensor_algo_blood_glucose_clean_up_api                NULL
#define sensor_algo_blood_glucose_tsrb_init                   NULL
#endif

#ifndef USE_VP_ALGO
#define sensor_algo_blood_pressure_init_api                    NULL
#define sensor_algo_blood_pressure_process_api                 NULL
#define sensor_algo_blood_pressure_clean_up_api                NULL
#define sensor_algo_blood_pressure_tsrb_init                   NULL
#endif

#ifndef ALGO_SUPPORT_ELLIPTICAL_ROWING_FUNC
#define sensor_algo_elliptical_rowing_init_api                 NULL
#define sensor_algo_elliptical_rowing_process_api              NULL
#define sensor_algo_elliptical_rowing_clean_up_api             NULL
#define sensor_algo_elliptical_rowing_tsrb_init                NULL
#endif

#ifndef USE_VAD_SENSOR
#define sensor_algo_vad_raw_tsrb_init                 NULL
#endif

#endif
