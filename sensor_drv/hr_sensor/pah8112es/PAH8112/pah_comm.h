/*==============================================================================
* Edit History
*
* This section contains comments describing changes made to the module. Notice
* that changes are listed in reverse chronological order. Please use ISO format
* for dates.
*
* when       who       what, where, why
* ---------- ---       -----------------------------------------------------------
* 2016-04-12 bh        Add license information and revision information
* 2016-04-07 bh        Initial revision.
   ==============================================================================*/

#ifndef __pah_comm_h__
#define __pah_comm_h__

#include "pah_platform_types.h"
#include "pah8series_config.h"
#include "pah_accelerometer.h"
#include "sensor.h"
#include "hr_sensor_list.h"
#ifdef USE_CRANEW_SPORT
#include "hiview_log.h"
#endif

typedef struct pah_ppg_data {
    uint64_t timestamp;
    uint8_t *buf;
    uint32_t fifo_data_num_per_ch;
    uint32_t ch_num;
    int16_t *mems_data;
    uint32_t nf_mems;
    bool is_touched;
    char init_flag;
} pah_ppg_data_t;

typedef struct {
    int pah8112es_hr_result;
    int pah8112es_hr_grade;
    int pah8112es_spo2_result;
    int pah8112es_spo2_grade;
    int pah8112es_spo2_hr_result;
    int pah8112es_spo2_hr_result_grade;
    int pah8112es_vp_sbp_result;
    int pah8112es_vp_dbp_result;
    int pah8112es_hrv_sdnn_result;
    int pah8112es_rr_result;
    int pah8112es_stress_result;
} PAH8112esResult;

extern SensorDevice pah8112es_hr;
extern SensorDevice pah8112es_spo2;
extern SensorDevice pah8112es_rri;
extern SensorDevice pah8112es_offbody;
extern SensorDevice pah8112es_bp;
extern SensorDevice pah8112es_press;

#ifdef _ALGO_NON_USE_HEAP_SIZE
extern uint32_t pah_alg_buffer[PAH_ALG_MAX_SIZE / sizeof(uint32_t)];
#endif

/*****************************************
* Global Function Declaration
*****************************************/
/**
 * @brief This API write data from I2C module.
 *
 * This API provides an interface to write data to the I2C device.
 *
 * @return Return ture is success. (Need be return ture.)
 */
bool  pah_comm_write(uint8_t addr, uint8_t data);

/*****************************************
* Global Function Declaration
*****************************************/
/**
 * @brief This API read data from I2C module.
 *
 * This API provides an interface to read data to the I2C device.
 *
 * @return Return ture is success. (Need be return ture.)
 */
bool  pah_comm_read(uint8_t addr, uint8_t *data);

/*****************************************
* Global Function Declaration
*****************************************/
/**
 * @briefThis API reads data from I2C module.
 *
 * This API provides an interface to reads data to the I2C device.
 * Read data maximum 255.
 *
 * @return Return ture is success. (Need be return ture.)
 */
bool  pah_comm_burst_read(uint8_t addr, uint8_t *data, uint8_t num);

/*****************************************
* Global Function Declaration
*****************************************/
/**
 * @briefThis API reads data from I2C module.
 *
 * This API provides an interface to reads data to the I2C device .
 *
 * @return Return ture is success. (Need be return ture.)
 */
bool pah_comm_burst_read_fifo(uint8_t addr, uint8_t *data, uint16_t num, uint8_t *cks_out);

/**
 * @brief Macro to be used in a formatted string to a pass float number to the log.
 *
 * Macro should be used in formatted string instead of the %f specifier together with
 * @ref LOG_FLOAT macro.
 * Example: LOG_INFO("My float number" LOG_FLOAT_MARKER "\r\n", LOG_FLOAT(f)))
 */
#define LOG_FLOAT_MARKER "%c%d.%05d"

/**
 * @brief Macro for dissecting a float number into two numbers (integer and residuum).
 */
#define LOG_FLOAT(val) ((val >= 0.0f)?32:45), (int32_t)((val >= 0.0f)?val:val * -1), (int32_t)(((val > 0) ? (val) - (int32_t)(val): (int32_t)(val) - (val)) * 100000)

//V2.5
#if 1
#define debug_printf(...) SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ## __VA_ARGS__)
#else
#define debug_printf(...) do {} while (0)
#endif

#if 1
#define log_printf(...) SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ## __VA_ARGS__)
#else
#define log_printf(...) do {} while (0)
#endif

#endif  // header guard
