#include "sensor_algo_api.h"
#include "sensor_algo_api_private.h"   //避免宏定义的时候还找不到算法api的头文件函数，所以要放到最后去定义

sensor_data_t sensordataf;

static void (*algo_init[MaxSensorType])(SensorType type) = {
    NULL,                                       //Invalid type
    NULL,                                       //Accel sensor raw data obtain x y z axis
    common_algo_step_init,                      //AsrStepStatistics_soft
    common_algo_step_init,                      //AsrStepCount_soft
    NULL,                                       //StepCount
    sensor_algo_tilt_init_api,                  //AsrTilt
    NULL,                                       //AsrSigMotion
    NULL,                                       //AsrStepDetect
    common_algo_step_init,                      //AsrStepCount
    NULL,                                       //AsrStepCountWakeup
    sensor_algo_activity_recognizer_init_api,   //AsrActiRecog
    NULL,                                       //AsrBikingDetect
    NULL,                                       //AsrActiData
    NULL,                                       //AsrSleepAnalysis
    common_algo_step_init,                      //AsrStepStatistics
    sensor_algo_heartrate_init,                 //LowLatencyOffBody
    NULL,                                       //HeartRateECG,
    sensor_algo_heartrate_init,                 //StaticPPG
    sensor_algo_heartrate_init,                 //HeartRatePPG
    sensor_algo_heartrate_init,                 //PpgSpo2
    NULL,                                       //PpgSdnn
    sensor_algo_heartrate_init,                 //AsrPpgRri,
    sensor_algo_blood_pressure_init_api,        //AsrPpgBp,
    sensor_algo_blood_glucose_init_api,         //AsrPpgBg,
    sensor_algo_heartrate_init,                 //AsrPpgPressure,
    sensor_algo_heartrate_init,                 //AsrPpgHrv,
    sensor_algo_heartrate_init,                 //AsrPpgRr,
    sensor_algo_heartrate_init,                 //AsrPpgCombine,
    sensor_algo_heartrate_init,                 //EngineerModePPG,
    NULL,                                       //AsrHrCalibrate
    sensor_algo_heartrate_init,                 //AsrHrLeak
    sensor_algo_heartrate_init,                 //AsrHrIr
    sensor_algo_heartrate_init,                 //AsrHrBio
    sensor_algo_heartrate_init,                 //AsrBgHR
    sensor_algo_heartrate_init,                 //AsrBgPpgSpo2
    NULL,                                       //AsrBgPpgSdnn,
    sensor_algo_heartrate_init,                 //AsrBgPpgRri,
    sensor_algo_blood_pressure_init_api,        //AsrBgPpgBp
    sensor_algo_blood_glucose_init_api,         //AsrBgPpgBg,
    sensor_algo_heartrate_init,                 //AsrBgPpgPressure,
    sensor_algo_heartrate_init,                 //AsrBgPpgHrv,
    sensor_algo_heartrate_init,                 //AsrBgPpgRr,
    sensor_algo_compass_init_api,               //AsrCompass
    sensor_algo_fall_detection_init_api,        //AsrFallDetect
    NULL,                                       //Light lux
    NULL,                                       //barometric sensor
    NULL,                                       //pistance sensor
    NULL,                                       //temperature sensor
    NULL,                                       //uv sensor
    NULL,                                       //mag sensor
    NULL,                                       //gyro sensor
    NULL,                                       //3in1 sensor
    NULL,
    NULL,
    sensor_algo_twotap_detection_init_api,      //AsrDoubleTap
    sensor_algo_gesture_recognizer_init_api,    //AsrGesRecog
    sensor_algo_orientation_init,               //AsrOrientation
    sensor_algo_orientation_init,               //AsrOrientation_Soft
    sensor_algo_wakeup_init,                    //AsrWakeup
    NULL,
    sensor_sound_recognition_init_api,          //AsrSoundRecog
    sensor_algo_handwashing_detection_init_api, //AsrHandwashing
    NULL,                                       //BgBarometric
    sensor_algo_swimming_analysis_init_api,     //AsrSwimmingAnalysis
    NULL,
    NULL,
    sensor_algo_elliptical_rowing_init_api,     //AsrEllipRow
    NULL,                                       //AsrVadRaw
};

static void (*algo_process[MaxSensorType])(SensorType type, void *data, uint32_t size) = {
    NULL,                                           //Invalid type
    NULL,                                           //Accel sensor raw data obtain x y z axis
    common_algo_step_process,                       //AsrStepStatistics_soft
    common_algo_step_process,                       //AsrStepCount_soft
    NULL,                                           //StepCount
    sensor_algo_tilt_process_api,                   //AsrTilt
    NULL,                                           //AsrSigMotion
    NULL,                                           //AsrStepDetect
    common_algo_step_process,                       //AsrStepCount
    NULL,                                           //AsrStepCountWakeup
    sensor_algo_activity_recognizer_process_api,    //AsrActiRecog
    NULL,                                           //AsrBikingDetect
    NULL,                                           //AsrActiData
    NULL,                                           //AsrSleepAnalysis
    common_algo_step_process,                       //AsrStepStatistics
    sensor_algo_heartrate_process,                  //LowLatencyOffBody
    NULL,                                           //HeartRateECG,
    sensor_algo_heartrate_process,                  //StaticPPG
    sensor_algo_heartrate_process,                  //HeartRatePPG
    sensor_algo_heartrate_process,                  //PpgSpo2
    NULL,                                           //PpgSdnn
    sensor_algo_heartrate_process,                  //AsrPpgRri,
    sensor_algo_heartrate_process,                  //AsrPpgBp,
    sensor_algo_heartrate_process,                  //AsrPpgBg,
    sensor_algo_heartrate_process,                  //AsrPpgPressure,
    sensor_algo_heartrate_process,                  //AsrPpgHrv,
    sensor_algo_heartrate_process,                  //AsrPpgRr,
    sensor_algo_heartrate_process,                  //AsrPpgCombine,
    sensor_algo_heartrate_process,                  //EngineerModePPG,
    NULL,                                           //AsrHrCalibrate
    sensor_algo_heartrate_process,                  //AsrHrLeak
    sensor_algo_heartrate_process,                  //AsrHrIr
    sensor_algo_heartrate_process,                  //AsrHrBio
    sensor_algo_heartrate_process,                  //AsrBgHR
    sensor_algo_heartrate_process,                  //AsrBgPpgSpo2
    NULL,                                           //AsrBgPpgSdnn,
    sensor_algo_heartrate_process,                  //AsrBgPpgRri,
    sensor_algo_heartrate_process,                  //AsrBgPpgBp
    sensor_algo_heartrate_process,                  //AsrBgPpgBg,
    sensor_algo_heartrate_process,                  //AsrBgPpgPressure,
    sensor_algo_heartrate_process,                  //AsrBgPpgHrv,
    sensor_algo_heartrate_process,                  //AsrBgPpgRr,
    sensor_algo_compass_process_api,                //AsrCompass
    sensor_algo_fall_detection_process_api,         //AsrFallDetect
    NULL,                                           //Light lux
    NULL,                                           //barometric sensor
    NULL,                                           //pistance sensor
    NULL,                                           //temperature sensor
    NULL,                                           //uv sensor
    NULL,                                           //mag sensor
    NULL,                                           //gyro sensor
    NULL,                                           //3in1 sensor
    NULL,
    NULL,
    sensor_algo_twotap_detection_process_api,       //AsrDoubleTap
    sensor_algo_gesture_recognizer_process_api,     //AsrGesRecog
    sensor_algo_orientation_process,                //AsrOrientation
    sensor_algo_orientation_process,                //AsrOrientation_Soft
    sensor_algo_wakeup_process,                     //AsrWakeup
    NULL,
    sensor_sound_recognition_process_api,           //AsrSoundRecog
    sensor_algo_handwashing_detection_process_api,  //AsrHandwashing
    NULL,                                           //Bgbarometric
    sensor_algo_swimming_analysis_process_api,      //AsrSwimmingAnalysis
    NULL,
    NULL,
    sensor_algo_elliptical_rowing_process_api,      //AsrEllipRow
    NULL,                                           //AsrVadRaw
};

static void (*algo_clean_up[MaxSensorType])(SensorType type) = {
    NULL,                                           //Invalid type
    NULL,                                           //Accel sensor raw data obtain x y z axis
    common_algo_step_clean_up,                      //AsrStepStatistics_soft
    common_algo_step_clean_up,                      //AsrStepCount_soft
    NULL,                                           //StepCount
    sensor_algo_tilt_clean_up_api,                  //AsrTilt
    NULL,                                           //AsrSigMotion
    NULL,                                           //AsrStepDetect
    common_algo_step_clean_up,                      //AsrStepCount
    NULL,                                           //AsrStepCountWakeup
    sensor_algo_activity_recognizer_cleanup_api,    //AsrActiRecog
    NULL,                                           //AsrBikingDetect
    NULL,                                           //AsrActiData
    NULL,                                           //AsrSleepAnalysis
    common_algo_step_clean_up,                      //AsrStepStatistics
    sensor_algo_heartrate_clean_up,                 //LowLatencyOffBody
    NULL,                                           //HeartRateECG,
    sensor_algo_heartrate_clean_up,                 //StaticPPG
    sensor_algo_heartrate_clean_up,                 //HeartRatePPG
    sensor_algo_heartrate_clean_up,                 //PpgSpo2
    NULL,                                           //PpgSdnn
    sensor_algo_heartrate_clean_up,                 //AsrPpgRri,
    sensor_algo_blood_pressure_clean_up_api,        //AsrPpgBp,
    sensor_algo_blood_glucose_clean_up_api,         //AsrPpgBg,
    sensor_algo_heartrate_clean_up,                 //AsrPpgPressure,
    sensor_algo_heartrate_clean_up,                 //AsrPpgHrv,
    sensor_algo_heartrate_clean_up,                 //AsrPpgRr,
    sensor_algo_heartrate_clean_up,                 //AsrPpgCombine,
    sensor_algo_heartrate_clean_up,                 //EngineerModePPG,
    NULL,                                           //AsrHrCalibrate
    sensor_algo_heartrate_clean_up,                 //AsrHrLeak
    sensor_algo_heartrate_clean_up,                 //AsrHrIr
    sensor_algo_heartrate_clean_up,                 //AsrHrBio
    sensor_algo_heartrate_clean_up,                 //AsrBgHR
    sensor_algo_heartrate_clean_up,                 //AsrBgPpgSpo2
    NULL,                                           //AsrBgPpgSdnn,
    sensor_algo_heartrate_clean_up,                 //AsrBgPpgRri,
    sensor_algo_blood_pressure_clean_up_api,        //AsrBgPpgBp
    sensor_algo_blood_glucose_clean_up_api,         //AsrBgPpgBg,
    sensor_algo_heartrate_clean_up,                 //AsrBgPpgPressure,
    sensor_algo_heartrate_clean_up,                 //AsrBgPpgHrv,
    sensor_algo_heartrate_clean_up,                 //AsrBgPpgRr,
    sensor_algo_compass_clean_up_api,               //AsrCompass
    sensor_algo_fall_detection_cleanup_api,         //AsrFallDetect
    NULL,                                           //Light lux
    NULL,                                           //barometric sensor
    NULL,                                           //pistance sensor
    NULL,                                           //temperature sensor
    NULL,                                           //uv sensor
    NULL,                                           //mag sensor
    NULL,                                           //gyro sensor
    NULL,                                           //3in1 sensor
    NULL,
    NULL,
    sensor_algo_twotap_detection_clean_up_api,      //AsrDoubleTap
    sensor_algo_gesture_recognizer_clean_up_api,    //AsrGesRecog
    sensor_algo_orientation_clean_up,               //AsrOrientation
    sensor_algo_orientation_clean_up,               //AsrOrientation_Soft
    sensor_algo_wakeup_clean_up,                    //AsrWakeup
    NULL,                                           //Asr24hMonitor
    sensor_sound_recognition_clean_up_api,          //AsrSoundRecog
    sensor_algo_handwashing_detection_clean_up_api, //AsrHandwashing
    NULL,                                           //BgBarometric
    sensor_algo_swimming_analysis_clean_up_api,     //AsrSwimmingAnalysis
    NULL,
    NULL,
    sensor_algo_elliptical_rowing_clean_up_api,     //AsrEllipRow
    NULL,                                           //AsrVadRaw
};

static void (*algo_reinit[MaxSensorType])(SensorType type) = {
    NULL,                                       //Invalid type
    NULL,                                       //Accel sensor raw data obtain x y z axis
    NULL,                                       //AsrStepStatistics_soft
    NULL,                                       //AsrStepCount_soft
    NULL,                                       //StepCount
    NULL,                                       //AsrTilt
    NULL,                                       //AsrSigMotion
    NULL,                                       //AsrStepDetect
    NULL,                                       //AsrStepCount
    NULL,                                       //AsrStepCountWakeup
    NULL,                                       //AsrActiRecog
    NULL,                                       //AsrBikingDetect
    NULL,                                       //AsrActiData
    NULL,                                       //AsrSleepAnalysis
    NULL,                                       //AsrStepStatistics
    NULL,                                       //LowLatencyOffBody
    NULL,                                       //HeartRateECG,
    NULL,                                       //StaticPPG
    NULL,                                       //HeartRatePPG
    NULL,                                       //PpgSpo2
    NULL,                                       //PpgSdnn
    NULL,                                       //AsrPpgRri,
    NULL,                                       //AsrPpgBp,
    NULL,                                       //AsrPpgBg,
    NULL,                                       //AsrPpgPressure,
    NULL,                                       //AsrPpgHrv,
    NULL,                                       //AsrPpgRr,
    NULL,                                       //AsrPpgCombine,
    NULL,                                       //EngineerModePPG,
    NULL,                                       //AsrHrCalibrate
    NULL,                                       //AsrHRLeak
    NULL,                                       //AsrHrIr
    NULL,                                       //AsrHrBio
    NULL,                                       //AsrBgHR
    NULL,                                       //AsrBgPpgSpo2
    NULL,                                       //AsrBgPpgSdnn,
    NULL,                                       //AsrBgPpgRri,
    NULL,                                       //AsrBgPpgBp
    NULL,                                       //AsrBgPpgBg,
    NULL,                                       //AsrBgPpgPressure,
    NULL,                                       //AsrBgPpgHrv,
    NULL,                                       //AsrBgPpgRr,
    NULL,                                       //AsrCompass
    NULL,                                       //AsrFallDetect
    NULL,                                       //Light lux
    NULL,                                       //barometric sensor
    NULL,                                       //pistance sensor
    NULL,                                       //temperature sensor
    NULL,                                       //uv sensor
    NULL,                                       //mag sensor
    NULL,                                       //gyro sensor
    NULL,                                       //3in1 sensor
    NULL,
    NULL,
    NULL,                                       //AsrDoubleTap
    NULL,                                       //AsrGesRecog
    NULL,                                       //AsrOrientation
    NULL,                                       //AsrOrientation_Soft
    NULL,                                       //AsrWakeup
    NULL,
    NULL,                                       //AsrSoundRecog
    NULL,                                       //AsrHandwashing
    NULL,                                       //BgBarometric
    NULL,                                       //AsrSwimmingAnalysis
    NULL,
    NULL,
    NULL,                                       //AsrVadRaw
};

static void (*algo_tsrb_init[MaxSensorType])(Sensor_Item *item) = {
    NULL,                                       //Invalid type
    sensor_accel_tsrb_init,                     //Accel sensor raw data obtain x y z axis
    common_algo_step_tsrb_init,                 //AsrStepStatistics_soft
    common_algo_step_tsrb_init,                 //AsrStepCount_soft
    NULL,                                       //StepCount
    sensor_algo_tilt_tsrb_init,                 //AsrTilt
    NULL,                                       //AsrSigMotion
    NULL,                                       //AsrStepDetect
    common_algo_step_tsrb_init,                 //AsrStepCount
    NULL,                                       //AsrStepCountWakeup
    sensor_algo_activity_recognizer_tsrb_init,  //AsrActiRecog
    NULL,                                       //AsrBikingDetect
    NULL,                                       //AsrActiData
    NULL,                                       //AsrSleepAnalysis
    common_algo_step_tsrb_init,                 //AsrStepStatistics
    sensor_algo_heartrate_tsrb_init,            //LowLatencyOffBody
    NULL,                                       //HeartRateECG,
    sensor_algo_heartrate_tsrb_init,            //StaticPPG
    sensor_algo_heartrate_tsrb_init,            //HeartRatePPG
    sensor_algo_heartrate_tsrb_init,            //PpgSpo2
    NULL,                                       //PpgSdnn
    sensor_algo_heartrate_tsrb_init,            //AsrPpgRri,
    sensor_algo_blood_pressure_tsrb_init,       //AsrPpgBp,
    sensor_algo_blood_glucose_tsrb_init,        //AsrPpgBg,
    sensor_algo_heartrate_tsrb_init,            //AsrPpgPressure,
    sensor_algo_heartrate_tsrb_init,            //AsrPpgHrv,
    sensor_algo_heartrate_tsrb_init,            //AsrPpgRr,
    sensor_algo_heartrate_tsrb_init,            //AsrPpgCombine,
    sensor_algo_heartrate_tsrb_init,            //EngineerModePPG,
    NULL,                                       //AsrHrCalibrate
    sensor_algo_heartrate_tsrb_init,            //AsrHrLeak
    sensor_algo_heartrate_tsrb_init,            //AsrHrIr
    sensor_algo_heartrate_tsrb_init,            //AsrHrBio
    sensor_algo_heartrate_tsrb_init,            //AsrBgHR
    sensor_algo_heartrate_tsrb_init,            //AsrBgPpgSpo2
    NULL,                                       //AsrBgPpgSdnn,
    sensor_algo_heartrate_tsrb_init,            //AsrBgPpgRri,
    sensor_algo_blood_pressure_tsrb_init,       //AsrBgPpgBp
    sensor_algo_blood_glucose_tsrb_init,        //AsrBgPpgBg,
    sensor_algo_heartrate_tsrb_init,            //AsrBgPpgPressure,
    sensor_algo_heartrate_tsrb_init,            //AsrBgPpgHrv,
    sensor_algo_heartrate_tsrb_init,            //AsrBgPpgRr,
    sensor_algo_compass_tsrb_init,              //AsrCompass
    sensor_algo_fall_detection_tsrb_init,       //AsrFallDetect
    sensor_algo_als_light_tsrb_init,            //Light lux
    sensor_baro_tsrb_init,                      //barometric sensor
    sensor_ps_tsrb_init,                        //pistance sensor
    sensor_temperature_tsrb_init,               //temperature sensor
    sensor_uv_tsrb_init,                        //uv sensor
    sensor_mag_tsrb_init,                       //mag sensor
    sensor_gyro_tsrb_init,                      //gyro sensor
    sensor_algo_3in1_tsrb_init,                 //3in1 sensor
    NULL,
    NULL,
    sensor_algo_twotap_detection_tsrb_init,     //AsrDoubleTap
    sensor_algo_gesture_recognizer_tsrb_init,   //AsrGesRecog
    sensor_algo_orientation_tsrb_init,          //AsrOrientation
    sensor_algo_orientation_tsrb_init,          //AsrOrientation_soft
    sensor_algo_wakeup_tsrb_init,               //AsrWakeup
    NULL,
    sensor_sound_recognition_tsrb_init,         //AsrSoundRecog
    sensor_algo_handwashing_detection_tsrb_init,//AsrHandwashing
    sensor_baro_tsrb_init,                      //BgBarometric
    sensor_algo_swimming_analysis_tsrb_init,    //AsrSwimmingAnalysis
    NULL,
    NULL,
    sensor_algo_elliptical_rowing_tsrb_init,    //AsrEllipRow
    sensor_algo_vad_raw_tsrb_init,              //AsrVadRaw
};

void sensor_algo_init_func(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType) || (algo_init[type] == NULL)) {
        return;
    }

    algo_init[type](type);
}

void sensor_algo_process_func(SensorType type, void *data, uint32_t size)
{
    if ((type == Invalid_) || (type >= MaxSensorType) || (algo_process[type] == NULL)) {
        return;
    }

    algo_process[type](type, data, size);
}

void sensor_algo_clean_up_func(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType) || (algo_clean_up[type] == NULL)) {
        return;
    }

    algo_clean_up[type](type);
}

void sensor_algo_reinit_func(SensorType type)
{
    if ((type == Invalid_) || (type >= MaxSensorType) || (algo_reinit[type] == NULL)) {
        return;
    }

    algo_reinit[type](type);
}

void sensor_algo_tsrb_init(SensorType type, Sensor_Item *item)
{
    if ((type == Invalid_) || (type >= MaxSensorType) || (algo_tsrb_init[type] == NULL)) {
        return;
    }

    algo_tsrb_init[type](item);
}

/* 轴向改变时抬腕算法的缓冲buffer中存放轴向改变之前的gsensor数据，轴向改变之后的gsensor数据再输入算法与之前存放的gsensor数据比较可能会立即识别成抬腕或者翻腕的动作。
 * 为了规避以上情况，在这里reset一下AsrTilt算法。计步等其他使用gsensor数据的算法影响较小。对DoubleTap GesRecog的影响暂时不确定为保险起见这里做一下reset。
 */
void sensor_algo_reset_module_by_adjusts_gsensor_axis_direction(void)
{
    sensor_algo_clean_up_func(AsrTilt);
    sensor_algo_init_func(AsrTilt);

    //sensor_algo_clean_up_func(AsrDoubleTap); /* epic版本会死机 先注释掉 */
    sensor_algo_init_func(AsrDoubleTap);

    //sensor_algo_clean_up_func(AsrGesRecog);
    sensor_algo_init_func(AsrGesRecog);
}
