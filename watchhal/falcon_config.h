#ifndef __FALCON_CONFIG_H__
#define __FALCON_CONFIG_H__

#define FALCON_CTA_SUPPORT 0
#define FALCON_PNG_MALLOC_BUG   1
#define FALCON_SENSOR_DATA_SYNC_TO_SERVER   0
#define FALCON_SYNC_TO_SERVER_ONLY_1_HOUR   1
#define FALCON_MDEIA_VOLUME_CONTROL   1
#define FALCON_FIX_MDEIA_VOLUME_BUG   1
#define FALCON_REMOVE_PHONEBOOK_WHITELIST   1
#define FALCON_REMOVE_POWER_ONOFF_AUDIO     1
#define FALCON_LLOB_CHARGE_STOP_SENSOR      1
//#define FALCON_SMART_MODE_SUPPORT           1
#define FALCON_CALL_DTMF_SUPPORT            1
#define FALCON_CMCC_DM_SUPPORT              1
#define FALCON_DM_AUTO_SELECT_BY_SIM        1
#define FALCON_FOTA_AUTO_UPGRADE_SUPPORT    0
#define FALCON_STEPS_USE_STATISTICS         1
#define FALCON_SPORT_STEPS_USE_STEPCOUNT    1   //sport use AsrStepCount, health use static
#define FALCON_SAVE_MORE_DAT_ONCE           0

#define FALCON_SPORT_LAP_SUPPORT   1
#define USE_LV_WATCH_HEART_HRV 0
//void falcon_wakeup_system_without_lcd(void);
//bool watch_get_lcd_status(void);

#define USE_LV_WATCH_DEMO 1

#define USE_WT_SENSORHUB_TASK 1

#define USE_FALCON_TICMOTION 1

/*xjinkun modified start @{*/
#define USE_WT_24H_SENSORHUB_TASK 1
/*end @}*/

#define USE_FALCON_SPORT_MORE_SUPPORT 1

#define USE_REMOVE_SPORT_CHART_DISPLAY 1

#define USE_LV_WATCH_HEART_RATE_DATA_MANAGER      1
#define USE_LV_WATCH_OXYGEN_DATA_MANAGER          1
#define USE_LV_WATCH_BLOOD_PRESSURE_DATA_MANAGER  1
#define USE_LV_WATCH_BLOOD_GLUCOSE_DATA_MANAGER   1
#define USE_LV_WATCH_METABOLIC_DATA_MANAGER       1
#define USE_LV_WATCH_SLEEP_DATA_MANAGER           1
#define USE_LV_WATCH_HEART_RATE                   1
#define USE_LV_WATCH_SLEEP                        0
#define USE_LV_WATCH_BLOOD_OXYGEN                 0
#define USE_LV_WATCH_OXYGEN                       1
#define USE_LV_WATCH_BREATH                       1
#define USE_LV_WATCH_PRESSURE                     1
#define USE_LV_WATCH_BLOOD_PRESSURE               1
#define USE_LV_WATCH_BLOOD_GLUCOSE                1
#define USE_LV_WATCH_METABOLIC                    1
#define USE_LV_WATCH_SPORT                        1
#define USE_LV_WATCH_SPORT_RECORD                 1
#define USE_LV_WATCH_HEART_RATE_SPORT             1
#define USE_LV_WATCH_SLEEP_SPORT                  1
#define USE_LV_WATCH_BLOOD_OXYGEN_SPORT           1
#define USE_LV_WATCH_BLOOD_PRESSURE_SPORT         1
#define USE_LV_WATCH_BLOOD_GLUCOSE_SPORT          1
#define USE_LV_WATCH_METABOLIC_SPORT              1
#define USE_LV_WATCH_PRESSURE_SPORT               1
#define USE_LV_WATCH_BREATH_SPORT                 1
#ifdef CUSTOM_PRODUCT_ASR3607_3GELEC
#define USE_LV_WATCH_PAY                          1
#elif defined(CUSTOM_PRODUCT_ASR3660)
#define USE_LV_WATCH_PAY                          1
#define USE_LV_WATCH_CARD_TILEVIEW_SPORT          1
#else
#define USE_LV_WATCH_PAY                          0
#define USE_LV_WATCH_CARD_TILEVIEW_SPORT          0
#endif
#define USE_LV_WATCH_SETTING_SPORT                1
#define USE_LV_WATCH_LLOB                         1

#define FALCON_TRCAK_SECOND_VERSION_SUPPORT       0
#define USE_SAVE_DEBUG_LOG_IN_FILE                0
#define USE_MULTI_SPORTS_ALGORITHM                1
#define USE_LV_WATCH_AUDIO_PLAYER_TILEVIEW_SPORT  1
#define FALCON_SWIMING_LOCK_SUPPORT               1

#define USE_LV_DIAL_UPDATE                        1
#define USE_LV_WATCH_NOTIFICATION_SPORT           1
#if USE_LV_WATCH_NOTIFICATION_SPORT != 0
#define USE_LV_WATCH_NOTICE_MQTT_SERVICE          1
#else
#define USE_LV_WATCH_NOTICE_MQTT_SERVICE          0
#endif
#define FALCON_GET_WEATHER_THROUGH_SOCKET         1
#define USE_LV_WATCH_BLACKLIGHT_OFF_GO_HOME       1
#define USE_LV_WATCH_SAVE_FILE_MONITOR            0

#define USE_DATA_MANAGER_DEBUG_AT_COMMAND         1

#define LV_USE_SCREEN_STATISTICS                  0

#define USE_LV_WATCH_RR                           1
#define USE_LV_WATCH_HRV                          1

#ifdef TARGET_OS_LITEOSM
#define USE_SENSOR_DEBUG_DATA                     1
#define USE_COMBINE_UPLOAD_PROTOCOL               0
#define SENSOR_HUB_APP
#endif

#endif
