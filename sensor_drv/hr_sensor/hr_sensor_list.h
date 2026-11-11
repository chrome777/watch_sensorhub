#ifndef  __HR_SENSOR_LIST_H
#define __HR_SENSOR_LIST_H
#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GSENSER_DATA

typedef enum {
    HR_SENSOR_CAL_TO_AIR = 0,
    HR_SENSOR_CAL_TO_TOUCH,
} hr_sensor_cal_mode;

/*
 * 0, hr/static hr result/rri low 8bit.
 * 1, hr_trust/spo2/rri high 8bit.
 * 2, dpb result/trust flag(pah8112 spo2)/stress(0:ok status, 1/2:error status, >2:stress value.)/rri->acc low 8bit/sdnn.
 * 3, sdp result/mems_rms(pah8112 spo2)/rr result/rri->acc high 8bit.
 * 4, touch result.
 */
#define HR_SENSOR_DATA_LEN    5
extern uint8_t hr_sensor_result[HR_SENSOR_DATA_LEN];
extern uint32_t hr_sensor_power_flag;

typedef struct {
    char *buf;
    uint32_t count;
    uint8_t ch_num;
} hr_sensor_raw_data_t;

typedef enum {
    HR_SENSOR_PAH8112,
    HR_SENSOR_PAH8151HU,
    HR_SENSOR_GH3220,
    HR_SENSOR_BD1688,
    HR_SENSOR_HRS3300,
    HR_SENSOR_VC9202,
    HR_SENSOR_VC9213,
    HR_SENSOR_HX3918,
    HR_SENSOR_MAX86174,
    HR_SENSOR_MAX,
} HR_SENSOR_MODEL_T;

uint8_t get_hr_sensor_model(HR_SENSOR_MODEL_T model);

void get_hr_sensror_power_info(void *buf, uint32_t on, SensorTag tag);

int hr_sensor_drv_init(void);
int spo_sensor_drv_init(void);
int rri_sensor_drv_init(void);
void set_cur_heart_rate_sensor(SensorTag tag);
int offbody_sensor_drv_init(void);
int pressure_sensor_drv_init(void);
int hrv_sensor_drv_init(void);
int glu_sensor_drv_init(void);
int me_sensor_drv_init(void);
int bp_sensor_drv_init(void);
int rr_sensor_drv_init(void);
int combine_sensor_drv_init(void);
int cali_sensor_drv_init(void);
int leak_sensor_drv_init(void);
int ir_sensor_drv_init(void);
int bio_sensor_drv_init(void);

int hr_need_sync_acc_data(void);

void set_hr_sensor_log_on(uint8_t value);
uint8_t get_hr_sensor_log_on(void);


void reset_hr_sensor_result(void);
uint8_t *get_hr_sensor_result(void);
void set_hr_result(int result);
void set_spo2_result(int result);
void set_spo2_result_with_mems(uint8_t hr, uint8_t spo2, uint8_t trust_flag, uint8_t mems_rms);
void set_hr_level_result(int result);
void set_rri_result(int result);
void set_hrv_stress_result(int result);
void set_arr_result(int result);
void set_rr_result(int result);
void set_sdnn_result(int result);
void set_bp_result(uint8_t sp, uint8_t dp);
void set_touch_result(int result);

void hr_sensor_irq_handler(void);
void execute_sensor_factory_test(uint32_t type);

#ifdef __cplusplus
}
#endif
#endif
