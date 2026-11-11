#include "hr_sensor_list.h"
#include "sensor_heartrate_api.h"

#ifdef USE_HR_SENSOR_PAH8112
#include "pah8112es.h"
#include "pah_comm.h"
#endif
#ifdef USE_HR_SENSOR_PAH8151HU
#include "pah8151hu.h"
#include "pah_815x_factory_test_v1.h"
#endif
#ifdef USE_HR_SENSOR_HRS3300
#include "hrs3300/hrs330x.h"
#endif
#ifdef USE_HR_SENSOR_BD1688
#include "bd1688/BD_health_math.h"
#endif
#ifdef USE_HR_SENSOR_GH3220
#include "gh3x2x_mini/gh3x2x_demo_config.h"
#endif
#ifdef USE_HR_SENSOR_VC9213
#include "vc921x_user_app.h"
#endif
#ifdef USE_HR_SENSOR_HX3918
#include "hx3918_main.h"
#endif
#ifdef USE_HR_SENSOR_MAX86174
#include "max86174_main.h"
#endif

uint8_t hr_sensor_result[HR_SENSOR_DATA_LEN];
uint32_t hr_sensor_power_flag;

static uint8_t hr_sensor_log_on;

static SensorDevice *hr_sensor;
static SensorDevice *spo_sensor;
static SensorDevice *rri_sensor;
static SensorDevice *offbody_sensor;
static SensorDevice *pressure_sensor;
static SensorDevice *hrv_sensor;
static SensorDevice *glu_sensor;
static SensorDevice *me_sensor;
static SensorDevice *bp_sensor;
static SensorDevice *rr_sensor;
static SensorDevice *combine_sensor;
static SensorDevice *cali_sensor;
static SensorDevice *leak_sensor;
static SensorDevice *ir_sensor;
static SensorDevice *bio_sensor;

static uint8_t hr_sensor_model[HR_SENSOR_MAX];

uint8_t get_hr_sensor_model(HR_SENSOR_MODEL_T model)
{
    return hr_sensor_model[model];
}

/*
 * heartrate seneor support algo and interrupt or not.
 *
 *           心率  血氧  血压  心率变异性  呼吸率  心跳间隔  压力   中断模式
 *  sensor   hr   spo2 bp   hrv(sdnn)  rr     rri      stress irq_mode
 * pah8112es Y    Y    Y    N          Y      Y        Y      Y
 * pah8151hu Y    Y    N    Y          Y      Y        N      Y
 * hrs3300   Y    N    Y    N          N      N        N      N
 * bd1688    Y    Y    Y    Y          N      N        N      N
 * vc9202    Y    Y    N    N          N      N        Y      Y
 * vc9213    Y    Y    Y    N          N      N        Y      Y
 * hx3918    Y    Y    Y    Y          N      N        N      Y
 */

/*
 *                  sample_rate  sample_period  channel_num  ppg_per_channel  total_ppg_num
 * pah8151   hr        20Hz           1000ms         3             20              60
 *           spo2      25Hz           1000ms         2             25              50
 *           rri       25Hz           1000ms         1             25              25
 *
 * pah8112   hr        20Hz           1000ms         1             20              20
 *           spo2      25Hz            800ms         2             20              40
 */

/*
 * algo test
 * pah8151              A0         Z1
 *          hr       140-160ms   20-30ms
 *          spo2     110ms       17ms
 *          rri      10ms        1-2ms
 *          hrv      130ms
 */

static SensorDevice *hr_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8112
    &pah8112es_hr,
#endif
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_hr,
#endif
#ifdef USE_HR_SENSOR_GH3220
    &gh3220_hr,
#endif
#ifdef USE_HR_SENSOR_BD1688
    &bd1688_hr,
#endif
#ifdef USE_HR_SENSOR_HRS3300
    &hrs3300_hr,
#endif
#ifdef USE_HR_SENSOR_VC9202
    &vc9202_hr,
#endif
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_hr,
#endif
#ifdef USE_HR_SENSOR_HX3918
    &hx3918_hr,
#endif
#ifdef USE_HR_SENSOR_MAX86174
    &max86174_hr,
#endif
    NULL,
};

static SensorDevice *spo_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8112
    &pah8112es_spo2,
#endif
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_spo2,
#endif
#ifdef USE_HR_SENSOR_VC9202
    &vc9202_spo2,
#endif
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_spo2,
#endif
#ifdef USE_HR_SENSOR_HX3918
    &hx3918_spo2,
#endif
#ifdef USE_HR_SENSOR_MAX86174
    &max86174_spo2,
#endif
    NULL,
};

static SensorDevice *rri_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8112
    &pah8112es_rri,
#endif
#ifdef USE_HR_SENSOR_VC9202
    &vc9202_rri,
#endif
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_rri,
#endif
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_rri,
#endif
    NULL,
};

static SensorDevice *pressure_sensor_arr[] = {
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_pressure,
#endif
#ifdef USE_HR_SENSOR_PAH8112
    &pah8112es_press,
#endif
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_press,
#endif
#ifdef USE_HR_SENSOR_HX3918
    &hx3918_pressure,
#endif
    NULL,
};

static SensorDevice *hrv_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_hrv,
#endif
#ifdef USE_HR_SENSOR_HX3918
    &hx3918_hrv,
#endif
    NULL,
};

static SensorDevice *offbody_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8112
    &pah8112es_offbody,    /* remove pah8112es touch detect for bottom current rise. */
#endif
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_offbody,
#endif
#ifdef USE_HR_SENSOR_HX3918
    &hx3918_offbody,
#endif
#ifdef USE_HR_SENSOR_BD1688
    &bd1688_offbody,
#endif
#ifdef USE_HR_SENSOR_VC9202
    &vc9202_offbody,
#endif
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_offbody,
#endif
#ifdef USE_HR_SENSOR_MAX86174
    &max86174_offbody,
#endif
    NULL,
};

static SensorDevice *glu_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_glu,
#endif
    NULL,
};

static SensorDevice *me_sensor_arr[] = {
    NULL,
};

static SensorDevice *bp_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_bp,
#endif
#ifdef USE_HR_SENSOR_PAH8112
    &pah8112es_bp,
#endif
    NULL,
};

static SensorDevice *rr_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_rr,
#endif
    NULL,
};

static SensorDevice *combine_sensor_arr[] = {
    NULL,
};

static SensorDevice *cali_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_cali,
#endif
#ifdef USE_HR_SENSOR_HX3918
    &hx3918_cali,
#endif
    NULL,
};

static SensorDevice *leak_sensor_arr[] = {
#ifdef USE_HR_SENSOR_PAH8151HU
    &pah8151hu_leak,
#endif
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_leak,
#endif
    NULL,
};

static SensorDevice *ir_sensor_arr[] = {
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_ir,
#endif
    NULL,
};

static SensorDevice *bio_sensor_arr[] = {
#ifdef USE_HR_SENSOR_VC9213
    &vc9213_bio,
#endif
    NULL,
};

void reset_hr_sensor_result(void)
{
    memset(hr_sensor_result, 0, HR_SENSOR_DATA_LEN - 1);
}

uint8_t *get_hr_sensor_result(void)
{
    return hr_sensor_result;
}

void set_hr_result(int result)
{
    hr_sensor_result[0] = (uint8_t)result;
}

void set_spo2_result(int result)
{
    hr_sensor_result[1] = (uint8_t)result;
}

void set_spo2_result_with_mems(uint8_t hr, uint8_t spo2, uint8_t trust_flag, uint8_t mems_rms)
{
    hr_sensor_result[0] = hr;
    hr_sensor_result[1] = spo2;
    hr_sensor_result[2] = trust_flag;
    hr_sensor_result[3] = mems_rms;
}

void set_hr_level_result(int result)
{
    hr_sensor_result[1] = (uint8_t)result;
}

void set_rri_result(int result)
{
    hr_sensor_result[0] = (uint8_t)result;
    hr_sensor_result[1] = (uint8_t)(result >> 8);
}

void set_hrv_stress_result(int result)
{
    hr_sensor_result[2] = (uint8_t)result;
}

void set_arr_result(int result)
{
    hr_sensor_result[3] = (uint8_t)result;
}

void set_rr_result(int result)
{
    hr_sensor_result[3] = (uint8_t)result;
}

void set_sdnn_result(int result)
{
    hr_sensor_result[3] = (uint8_t)result;
}

void set_bp_result(uint8_t sp, uint8_t dp)
{
    hr_sensor_result[2] = dp;
    hr_sensor_result[3] = sp;
}

void set_touch_result(int result)
{
    hr_sensor_result[4] = (uint8_t)result;
}

int hr_need_sync_acc_data(void)
{
    int ret = 0;

    if (get_hr_sensor_model(HR_SENSOR_PAH8151HU)) {
        ret = 1;
    }

    return ret;
}

void get_hr_sensror_power_info(void *buf, uint32_t on, SensorTag tag)
{
    if (buf) {
        SensorStatusInfo hr_sensor_power_info;

        hr_sensor_power_info.on = on ? 1 : 0;
        hr_sensor_power_info.sensor_tag = tag;

        memcpy(buf, &hr_sensor_power_info, sizeof(SensorStatusInfo));
    }
}

void set_cur_heart_rate_sensor(SensorTag tag)
{
    switch (tag) {
        case TAG_HEART:
            hr_sensor_device_register(hr_sensor);
            break;
        case TAG_SPO2:
            hr_sensor_device_register(spo_sensor);
            break;
        case TAG_RRI:
            hr_sensor_device_register(rri_sensor);
            break;
        case TAG_OFFBODY:
            hr_sensor_device_register(offbody_sensor);
            break;
        case TAG_PRESSURE:
            hr_sensor_device_register(pressure_sensor);
            break;
        case TAG_HRV:
            hr_sensor_device_register(hrv_sensor);
            break;
        case TAG_GLU:
            hr_sensor_device_register(glu_sensor);
            break;
        case TAG_ME:
            hr_sensor_device_register(me_sensor);
            break;
        case TAG_BP:
            hr_sensor_device_register(bp_sensor);
            break;
        case TAG_RR:
            hr_sensor_device_register(rr_sensor);
            break;
        case TAG_COMBINE:
            hr_sensor_device_register(combine_sensor);
            break;
        case TAG_HR_CALIBRATE:
            hr_sensor_device_register(cali_sensor);
            break;
        case TAG_HR_LEAK:
            hr_sensor_device_register(leak_sensor);
            break;
        case TAG_HR_IR:
            hr_sensor_device_register(ir_sensor);
            break;
        case TAG_HR_BIO:
            hr_sensor_device_register(bio_sensor);
            break;
        default:
            hr_sensor_device_register(hr_sensor);
            break;
    }
}

void hr_sensor_irq_handler(void)
{
    get_current_hr_sensor_device()->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(get_current_hr_sensor_device());
}

int hr_sensor_drv_init(void)
{
    hr_sensor = sensor_register(hr_sensor_arr);
    if (hr_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int spo_sensor_drv_init(void)
{
    spo_sensor = sensor_register(spo_sensor_arr);
    if (spo_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int rri_sensor_drv_init(void)
{
    rri_sensor = sensor_register(rri_sensor_arr);
    if (rri_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int offbody_sensor_drv_init(void)
{
    offbody_sensor = sensor_register(offbody_sensor_arr);
    if (offbody_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    hr_sensor_model[offbody_sensor->info->sensor_model] = 1;
    return IOT_ERR_SUCCESS;
}

int pressure_sensor_drv_init(void)
{
    pressure_sensor = sensor_register(pressure_sensor_arr);
    if (pressure_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int hrv_sensor_drv_init(void)
{
    hrv_sensor = sensor_register(hrv_sensor_arr);
    if (hrv_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int glu_sensor_drv_init(void)
{
    glu_sensor = sensor_register(glu_sensor_arr);
    if (glu_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int me_sensor_drv_init(void)
{
    me_sensor = sensor_register(me_sensor_arr);
    if (me_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int bp_sensor_drv_init(void)
{
    bp_sensor = sensor_register(bp_sensor_arr);
    if (bp_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int rr_sensor_drv_init(void)
{
    rr_sensor = sensor_register(rr_sensor_arr);
    if (rr_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int combine_sensor_drv_init(void)
{
    combine_sensor = sensor_register(combine_sensor_arr);
    if (combine_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int cali_sensor_drv_init(void)
{
    cali_sensor = sensor_register(cali_sensor_arr);
    if (cali_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int leak_sensor_drv_init(void)
{
    leak_sensor = sensor_register(leak_sensor_arr);
    if (leak_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int ir_sensor_drv_init(void)
{
    ir_sensor = sensor_register(ir_sensor_arr);
    if (ir_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

int bio_sensor_drv_init(void)
{
    bio_sensor = sensor_register(bio_sensor_arr);
    if (bio_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }
    return IOT_ERR_SUCCESS;
}

void set_hr_sensor_log_on(uint8_t value)
{
    hr_sensor_log_on = value;
}

uint8_t get_hr_sensor_log_on(void)
{
    return hr_sensor_log_on;
}

void execute_sensor_factory_test(uint32_t type)
{
#ifdef USE_HR_SENSOR_PAH8151HU
    uint32_t factory_mode;    //high 16bit: sensor type; low 16bit: test type.
    SensorDevice *dev = NULL;

    switch (type) {
        case AsrHrLeakTest:
            factory_mode = (Light_Leak_Test | (type << 16));
            dev = get_sensor_device(TAG_HR_LEAK);
            break;
        case AsrHrIrTest:
        case AsrHrBioTest:
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s unknown sensor type:%d.",__func__, type);
            break;
    }

    if (dev) {
        sensor_control(dev, SENSOR_CTRL_LAB_TEST_MODE, &factory_mode);
    }
#endif
}

