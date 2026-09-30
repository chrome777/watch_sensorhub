/*
 * ________________________________________________________________________________________________________
 * Copyright (c) 2016-2016 InvenSense Inc. All rights reserved.
 *
 * This software, related documentation and any modifications thereto (collectively “Software”) is subject
 * to InvenSense and its licensors' intellectual property rights under U.S. and international copyright
 * and other intellectual property rights laws.
 *
 * InvenSense and its licensors retain all intellectual property and proprietary rights in and to the Software
 * and any use, reproduction, disclosure or distribution of the Software without an express license agreement
 * from InvenSense is strictly prohibited.
 *
 * EXCEPT AS OTHERWISE PROVIDED IN A LICENSE AGREEMENT BETWEEN THE PARTIES, THE SOFTWARE IS
 * PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED
 * TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT.
 * EXCEPT AS OTHERWISE PROVIDED IN A LICENSE AGREEMENT BETWEEN THE PARTIES, IN NO EVENT SHALL
 * INVENSENSE BE LIABLE FOR ANY DIRECT, SPECIAL, INDIRECT, INCIDENTAL, OR CONSEQUENTIAL DAMAGES, OR ANY
 * DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF CONTRACT,
 * NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE
 * OF THE SOFTWARE.
 * ________________________________________________________________________________________________________
 */
#ifndef __ICM42670_PEDOMETER_H__
#define __ICM42670_PEDOMETER_H__

#include <stdint.h>
#include "inv_imu_transport.h"
#include "inv_imu_defs.h"
#include "inv_imu_driver.h"
#include "inv_imu_apex.h"
#include "sensor.h"

/*
 * Select communication link between SmartMotion and IMU
 */
//#define SERIF_TYPE UI_SPI4
#define SERIF_TYPE                         UI_I2C

#define PEDOMETER_FREQUENCY_MODE APEX_CONFIG1_DMP_ODR_25Hz

/*
 * Pedometer power save mode
 * Use type APEX_CONFIG0_DMP_POWER_SAVE_t to define pedometer power save mode
 * These types are defined in inv_imu_defs.h.
 */
#define PEDOMETER_POWER_SAVE_MODE APEX_CONFIG0_DMP_POWER_SAVE_EN

/*
 * Default value for the WOM threshold
 * Resolution of the threshold is 3.9 mg (= 1g / 256)
 */
#define DEFAULT_WOM_THS 13 /* = 13 * 1000 / 256 = 50.8 mg */

/*
 * Peak threshold value to be considered as a valid step (mg)
 * Use type APEX_CONFIG3_PEDO_AMP_TH_t to define the valid step peak threshold
 * These types are defined in inv_imu_defs.h
 */
#define PEDOMETER_VALID_STEP_THRESHOLD APEX_CONFIG3_PEDO_AMP_TH_62_MG

/*
 * Minimum number of steps that must be detected before the pedometer step count begins incrementing
 */
#define PEDOMETER_STEP_COUNTER_THRESHOLD 5

/*
 * Duration of non-walk in number of samples to exit the current walk mode.
 * PEDOMETER_STEP_COUNTER_THRESHOLD number of steps above must again be detected before step count starts to increase
 * Use type APEX_CONFIG4_PEDO_SB_TIMER_TH_t to define the non-walk duration
 * These types are defined in inv_imu_defs.h
 *
 * \note The recommended values according to the frequency mode selected are :
 * APEX_CONFIG4_PEDO_SB_TIMER_TH_100_SAMPLES in Low Power mode
 * APEX_CONFIG4_PEDO_SB_TIMER_TH_150_SAMPLES in Normal mode
 */
#define PEDOMETER_NON_WALK_DURATION APEX_CONFIG4_PEDO_SB_TIMER_TH_100_SAMPLES

/*
 * Minimum number of low latency steps that must be detected before the pedometer step count begins incrementing
 */
#define PEDOMETER_STEP_DETECTOR_THRESHOLD 2

/*
 * Sensitivity mode: Normal or Slow walk
 * Use type APEX_CONFIG9_SENSITIVITY_MODE_t to define sensitivity mode
 * These types are defined in inv_imu_defs.h.
 */
#define PEDOMETER_SENSITIVITY_MODE APEX_CONFIG9_SENSITIVITY_MODE_NORMAL

/**
 * \brief This function configures the device in order to output accelerometer.
 *
 * \return 0 on success, negative value on error.
 */
int configure_imu_device_step(void    *func);
/**
 * \brief This function extracts data from the IMU FIFO.
 *
 * The function just calls IMU driver function inv_imu_get_data_from_fifo.
 * But note that for each packet extracted from FIFO, a user defined function is called to
 * allow custom handling of each packet.
 *
 * \return 0 on success, negative value on error.
 */

int32_t inv_imu_get_step_data(SensorDevice *dev, uint8_t step_detect_status, uint8_t step_cnt_ovflw);
int inv_aglo_step_counter_detect_on(bool on_off);
int stop_imu_device_step(void);

#endif /* !_ICM42670_PEDOMETER_H_ */
