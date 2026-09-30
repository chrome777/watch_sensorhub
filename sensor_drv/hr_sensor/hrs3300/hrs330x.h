#ifndef _HRS330X_H_
#define _HRS330X_H_

#include <stdint.h>
#include "sensor.h"

#ifdef USE_HR_SENSOR_HRS3300

extern SensorDevice hrs3300_hr;
extern SensorDevice hrs3300_offbody;

/*#define RTT_PRINT */
/*#define RAW_DATA_PRINTF */
/*#define FLT_DATA_PRINT */
/*#define HRS_DEBUG */

#define HRS330X_SLAVE_ADDR            0x44    /* 7 bit addr */
#define HRS330X_WRITE_ADDR            0x88
#define HRS330X_READ_ADDR             0x89

#define HRS330X_CHIP_ID               0x21
#define HRS330X_TIMER_PERIOD          40 //40ms

#ifndef bool
#define bool unsigned char
#endif

//#define GSENSER_DATA

/* algo status */
typedef enum {
    MSG_ALG_NOT_OPEN        = 0x01,         /* algo no open */
    MSG_NO_TOUCH            = 0x02,         /* fall off */
    MSG_PPG_LEN_TOO_SHORT   = 0x03,         /* data no enough */
    MSG_HR_READY            = 0x04,         /* hr data is valid */
    MSG_ALG_TIMEOUT         = 0x05,         /* time out */
    MSG_SETTLE              = 0x06          /* in the process of stabilization */
} hrs3300_msg_code_t;

typedef enum {
    MSG_BP_ALG_NOT_OPEN         = 0x01,     /* algo no open */
    MSG_BP_NO_TOUCH             = 0x02,     /* fall off */
    MSG_BP_PPG_LEN_TOO_SHORT    = 0x03,     /* data no enough */
    MSG_BP_READY                = 0x04,     /* bp data is valid */
    MSG_BP_ALG_TIMEOUT          = 0x05,     /* time out */
    MSG_BP_SETTLE               = 0x06      /* in the process of stabilization */
} hrs3300_bp_msg_code_t;

/* algo status and result */
typedef struct {
    hrs3300_msg_code_t alg_status;          /* algo status */
    uint32_t data_cnt;                      /* raw data number, increase 1 per 40ms*/
    uint8_t hr_result;                      /* hr result */
    uint8_t hr_result_qual;                 /* hr quality */
    bool object_flg;
} hrs3300_results_t;

typedef struct {
    hrs3300_bp_msg_code_t bp_alg_status;    /* algo status */
    uint8_t sbp;
    uint8_t dbp;
    uint32_t data_cnt;
    uint8_t hr_result;             /*20170614 ericy */
    bool object_flg;
} hrs3300_bp_results_t;

typedef struct {
    uint8_t heart_data;
    uint8_t sbp_data;
    uint8_t dbp_data;
} hrs330x_data_t;

int hrs330x_i2c_read_reg(uint8_t reg, uint8_t *pval);
int hrs330x_i2c_write_reg(uint8_t reg, uint8_t val);
uint8_t HRS330X_hrs_pid(void);
bool Hrs330x_chip_init(void);
void Hrs3300_chip_enable(void);
void Hrs3300_chip_disable(void);
uint16_t Hrs330x_read_hrs(void);
uint16_t Hrs330x_read_als(void);

/**
 * Hrs3300_set_exinf
 *
 * @age:
 * @height:
 * @weight:
 * @gender: (0-man, 1-woman).
 * @ref_sbp/ref_dbp: reference blood pressure value, default 0.
 */
extern void Hrs3300_set_exinf(uint8_t age, uint8_t height, uint8_t weight, uint8_t gender, uint8_t ref_sbp, uint8_t ref_dbp);

/* get hr algo status, always call this when measure hr. */
extern hrs3300_results_t Hrs3300_alg_get_results(void);
/* get bp algo status, always call this when measure bp. */
extern hrs3300_bp_results_t Hrs3300_alg_get_bp_results(void);

/* open hr algo, init algo. */
extern bool Hrs3300_alg_open(void);
/* open bp algo, init algo. */
extern void Hrs3300_bp_alg_open(void);
/**
 * Hrs3300_alg_send_data - timer handle, call this per 40ms.
 *
 * @new_raw_data: PPG raw data, get this when call Hrs330x_read_hrs().
 * @als_raw_data: light intensity.
 * @gsen_data_x/gsen_data_y/gsen_data_z: gsensor data, complement format, range +-2G
 */
extern bool Hrs3300_alg_send_data(int16_t new_raw_data, int16_t als_raw_data, int16_t gsen_data_x, int16_t gsen_data_y, int16_t gsen_data_z, uint16_t timer_time);
/* timer handle, call this per 20ms. */
extern bool Hrs3300_bp_alg_send_data(int16_t new_raw_data);
extern void Hrs3300_alg_close(void);

#endif  // USE_HR_SENSOR_HRS3300
#endif  // _HRS330X_H_
