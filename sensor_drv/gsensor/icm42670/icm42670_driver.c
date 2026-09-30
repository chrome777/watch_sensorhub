#include "inv_imu_driver.h"
#include "inv_imu_defs.h"
#include "inv_imu_extfunc.h"
#include "inv_imu_driver.h"
#include "inv_imu_version.h"
#include "inv_imu_apex.h"
#include "inv_imu_selftest.h"
#include "icm42670_pedometer.h"

#ifdef USE_GSENSOR_ICM42670

#undef USE_FIFO
#define USE_FIFO 1

#define SCALED_DATA_G_DPS 1
#define USE_LOW_NOISE_MODE   1
#define USE_HIGH_RES_MODE    0

SensorDevice *icm42670_sensor = NULL;
struct inv_imu_device icm_driver;
struct inv_imu_serif icm_serif;

static uint8_t has_identify = 0;
static int resume_dmp(struct inv_imu_device *s);
static int32_t icm42670_close_accel_data_interrupt(void);

static gsensor_support_hardware_info_t icm42670_hardware_info = {
    .support_hardware_step = (HW_STEP && HW_STEP_EN),
    .support_hardware_orientation = (HW_ORIENTATION && HW_ORIENTATION_EN),
};

gsensor_support_hardware_info_t *get_icm42670_hardware_info(void)
{
    return &icm42670_hardware_info;
}

uint16_t get_icm42670_accel_sample_range(SensorDevice *dev)
{
    uint16_t sample_range = ACCEL_CONFIG0_FS_SEL_16g;

    if (!dev) {
        return sample_range;
    }

    /* SAMPLE_RANGE_4G表示从正2G到负2G的范围值, ACCEL_CONFIG0_FS_SEL_2g表示±2G */
    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            sample_range = ACCEL_CONFIG0_FS_SEL_2g;
            break;
        case SAMPLE_RANGE_8G:
            sample_range = ACCEL_CONFIG0_FS_SEL_4g;
            break;
        case SAMPLE_RANGE_16G:
            sample_range = ACCEL_CONFIG0_FS_SEL_8g;
            break;
        case SAMPLE_RANGE_32G:
            sample_range = ACCEL_CONFIG0_FS_SEL_16g;
            break;
        default:
            break;
    }

    return sample_range;
}

void delay_ms(unsigned int time)
{
    sensor_delay_ms(time);
}

void inv_imu_sleep_us(uint32_t us)
{
    uint32_t ms = us / 1000;

    sensor_delay_ms(ms);
}

int inv_imu_get_id(SensorDevice *dev, uint8_t *id)
{
    uint8_t chip_id = 0;
    uint8_t retry = 3;

    do {
        i2c_platform_read_inv(ICM_WHOAMI_ADDR, &chip_id, 1);
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "inv_imu_get_id retry:%d id:0x%x", retry, chip_id);
        if (dev->info->chip_id == chip_id) {
            break;
        }
        sensor_delay_ms(2);
        retry--;
    } while (retry);

    if (retry <= 0) {
        return -1;
    }

    *id = chip_id;

    return 0;
}

int inv_imu_set_endianness(struct inv_imu_device *s, INTF_CONFIG0_DATA_ENDIAN_t endianness)
{
    int status = 0;
    uint8_t value;

    status |= inv_imu_read_reg(s, INTF_CONFIG0, 1, &value);
    value &= ~INTF_CONFIG0_SENSOR_DATA_ENDIAN_MASK;
    value |= (uint8_t)endianness;
    status |= inv_imu_write_reg(s, INTF_CONFIG0, 1, &value);

    if (!status) {
        s->endianness_data = (uint8_t)endianness;
    }

    return status;
}

int inv_imu_get_endianness(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t value;

    status |= inv_imu_read_reg(s, INTF_CONFIG0, 1, &value);
    if (!status) {
        s->endianness_data = value & INTF_CONFIG0_SENSOR_DATA_ENDIAN_MASK;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "inv_imu_get_endianness %d", s->endianness_data);

    return status;
}

int inv_imu_reset_dmp(struct inv_imu_device *s, const APEX_CONFIG0_DMP_MEM_RESET_t sram_reset)
{
    const int ref_timeout = 5000; /*50 ms*/
    int status = 0;
    int timeout = ref_timeout;
    uint8_t data_dmp_reset;
    uint8_t value = 0;

    status |= inv_imu_switch_on_mclk(s);

    /* Reset DMP internal memories */
    status |= inv_imu_read_reg(s, APEX_CONFIG0, 1, &value);
    value &= ~APEX_CONFIG0_DMP_MEM_RESET_EN_MASK;
    value |= (sram_reset & APEX_CONFIG0_DMP_MEM_RESET_EN_MASK);
    status |= inv_imu_write_reg(s, APEX_CONFIG0, 1, &value);

    inv_imu_sleep_us(1000);

    /* Make sure reset procedure has finished by reading back mem_reset_en bit */
    do {
        inv_imu_sleep_us(10);
        status |= inv_imu_read_reg(s, APEX_CONFIG0, 1, &data_dmp_reset);
    } while (((data_dmp_reset & APEX_CONFIG0_DMP_MEM_RESET_EN_MASK) != APEX_CONFIG0_DMP_MEM_RESET_DIS) && timeout-- && !status);

    status |= inv_imu_switch_off_mclk(s);

    if (timeout <= 0) {
        return INV_ERROR_TIMEOUT;
    }

    return status;
}

int inv_imu_reset_fifo(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t fifo_flush_status = (uint8_t)SIGNAL_PATH_RESET_FIFO_FLUSH_EN;

    status |= inv_imu_switch_on_mclk(s);

    status |= inv_imu_write_reg(s, SIGNAL_PATH_RESET, 1, &fifo_flush_status);
    inv_imu_sleep_us(10);

    /* Wait for FIFO flush (idle bit will go high at appropriate time and unlock flush) */
    while ((status == 0)
           && ((fifo_flush_status & SIGNAL_PATH_RESET_FIFO_FLUSH_MASK)
               == (uint8_t)SIGNAL_PATH_RESET_FIFO_FLUSH_EN)) {
        status |= inv_imu_read_reg(s, SIGNAL_PATH_RESET, 1, &fifo_flush_status);
    }

    status |= inv_imu_switch_off_mclk(s);

    return status;
}

static int select_rcosc(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &data);
    data &= ~PWR_MGMT0_ACCEL_LP_CLK_SEL_MASK;
    data |= PWR_MGMT0_ACCEL_LP_CLK_RCOSC;
    status |= inv_imu_write_reg(s, PWR_MGMT0, 1, &data);

    return status;
}

static int select_wuosc(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &data);
    data &= ~PWR_MGMT0_ACCEL_LP_CLK_SEL_MASK;
    data |= PWR_MGMT0_ACCEL_LP_CLK_WUOSC;
    status |= inv_imu_write_reg(s, PWR_MGMT0, 1, &data);

    return status;
}

#if 0
static int reload_otp(struct inv_imu_device *s)
{
    int status = INV_ERROR_SUCCESS;
    uint8_t data;

    status |= inv_imu_switch_on_mclk(s);

    /*
     * Set otp_copy_mode register field
     */
    status |= inv_imu_read_reg(s, OTP_CONFIG_MREG1, 1, &data);
    data &= ~OTP_CONFIG_OTP_COPY_MODE_MASK;
    data |= OTP_CONFIG_OTP_COPY_TRIM;
    status |= inv_imu_write_reg(s, OTP_CONFIG_MREG1, 1, &data);

    /*
     * Set otp_power_down register field
     */
    status |= inv_imu_read_reg(s, OTP_CTRL7_MREG2, 1, &data);
    data &= ~OTP_CTRL7_OTP_PWR_DOWN_MASK;
    data |= OTP_CTRL7_PWR_DOWN_DIS;
    status |= inv_imu_write_reg(s, OTP_CTRL7_MREG2, 1, &data);

    /*
     * Wait for 300us for the OTP to fully power up
     */
    inv_imu_sleep_us(300);

    /*
     * Set otp_reload register field
     */
    status |= inv_imu_read_reg(s, OTP_CTRL7_MREG2, 1, &data);
    data &= ~OTP_CTRL7_OTP_RELOAD_MASK;
    data |= OTP_CTRL7_OTP_RELOAD_EN;
    status |= inv_imu_write_reg(s, OTP_CTRL7_MREG2, 1, &data);

    /*
     * Wait for 280 us for the OTP to load
     */
    inv_imu_sleep_us(280);

    status |= inv_imu_switch_off_mclk(s);

    return status;
}

#endif
int inv_imu_configure_wom(struct inv_imu_device *s,
                          const uint8_t wom_x_th,
                          const uint8_t wom_y_th,
                          const uint8_t wom_z_th,
                          WOM_CONFIG_WOM_INT_MODE_t wom_int,
                          WOM_CONFIG_WOM_INT_DUR_t wom_dur)
{
    int status = 0;
    uint8_t data[3];
    uint8_t value;

    data[0] = wom_x_th; /* Set X threshold */
    data[1] = wom_y_th; /* Set Y threshold */
    data[2] = wom_z_th; /* Set Z threshold */
    status |= inv_imu_write_reg(s, ACCEL_WOM_X_THR_MREG1, sizeof(data), &data[0]);

    /* Compare current sample with the previous sample and WOM from the 3 axis are ORed or ANDed to produce WOM signal. */
    status |= inv_imu_read_reg(s, WOM_CONFIG, 1, &value);
    value &= ~WOM_CONFIG_WOM_INT_MODE_MASK;
    value |= (uint8_t)WOM_CONFIG_WOM_MODE_CMP_PREV | (uint8_t)wom_int;

    /* Configure the number of overthreshold event to wait before producing the WOM signal. */
    value &= ~WOM_CONFIG_WOM_INT_DUR_MASK;
    value |= (uint8_t)wom_dur;
    status |= inv_imu_write_reg(s, WOM_CONFIG, 1, &value);

    return status;
}

int inv_imu_enable_wom(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t value;
    inv_imu_interrupt_parameter_t config_int = { (inv_imu_interrupt_value)0 };

    /* Disable fifo threshold int1 */
    status |= inv_imu_get_config_int1(s, &config_int);
    config_int.INV_FIFO_THS = INV_IMU_DISABLE;
    status |= inv_imu_set_config_int1(s, &config_int);

    /* Enable WOM */
    status |= inv_imu_read_reg(s, WOM_CONFIG, 1, &value);
    value &= ~WOM_CONFIG_WOM_EN_MASK;
    value |= (uint8_t)WOM_CONFIG_WOM_EN_ENABLE;
    status |= inv_imu_write_reg(s, WOM_CONFIG, 1, &value);

    return status;
}

int inv_imu_disable_wom(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t value;
    inv_imu_interrupt_parameter_t config_int = { (inv_imu_interrupt_value)0 };

    /* Disable WOM */
    status |= inv_imu_read_reg(s, WOM_CONFIG, 1, &value);
    value &= ~WOM_CONFIG_WOM_EN_MASK;
    value |= WOM_CONFIG_WOM_EN_DISABLE;
    status |= inv_imu_write_reg(s, WOM_CONFIG, 1, &value);

    /* Enable fifo threshold int1 */
    status |= inv_imu_get_config_int1(s, &config_int);
    config_int.INV_FIFO_THS = INV_IMU_ENABLE;
    status |= inv_imu_set_config_int1(s, &config_int);

    return status;
}

int inv_imu_set_accel_lp_avg(struct inv_imu_device *s, ACCEL_CONFIG1_ACCEL_FILT_AVG_t acc_avg)
{
    uint8_t value;
    int status = 0;

    status |= inv_imu_read_reg(s, ACCEL_CONFIG1, 1, &value);
    if (status) {
        return status;
    }

    value &= ~ACCEL_CONFIG1_ACCEL_UI_AVG_MASK;
    value |= acc_avg;

    status |= inv_imu_write_reg(s, ACCEL_CONFIG1, 1, &value);

    return status;
}

int inv_imu_start_dmp(struct inv_imu_device *s)
{
    int status = 0;

    /* On first enabling of DMP, reset internal state */
    if (!s->dmp_is_on) {
        /* Reset SRAM to 0's */
        status |= inv_imu_reset_dmp(s, APEX_CONFIG0_DMP_MEM_RESET_APEX_ST_EN);
        if (status) {
            return status;
        }
        s->dmp_is_on = 1;
    }

    /* Initialize DMP */
    status |= resume_dmp(s);

    return status;
}

static int resume_dmp(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t value;
    uint64_t start;

    status |= inv_imu_read_reg(s, APEX_CONFIG0, 1, &value);
    value &= ~APEX_CONFIG0_DMP_INIT_EN_MASK;
    value |= (uint8_t)APEX_CONFIG0_DMP_INIT_EN;
    status |= inv_imu_write_reg(s, APEX_CONFIG0, 1, &value);

    /* wait to make sure dmp_init_en = 0 */
    start = inv_imu_get_time_us();
    do {
        inv_imu_read_reg(s, APEX_CONFIG0, 1, &value);
        inv_imu_sleep_us(100);

        if ((value & APEX_CONFIG0_DMP_INIT_EN_MASK) == 0) {
            break;
        }
    } while (inv_imu_get_time_us() - start < 50000);

    return status;
}

int inv_imu_enable_accel_low_power_mode(struct inv_imu_device *s)
{
    int status = 0;
    PWR_MGMT0_ACCEL_MODE_t accel_mode;
    PWR_MGMT0_GYRO_MODE_t gyro_mode;
    ACCEL_CONFIG0_ODR_t acc_odr_bitfield;
    uint32_t accel_odr_us = 0;
    uint8_t pwr_mgmt0_reg;
    uint8_t accel_config0_reg;
    uint8_t value;

    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    accel_mode = (PWR_MGMT0_ACCEL_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_ACCEL_MODE_MASK);
    gyro_mode = (PWR_MGMT0_GYRO_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_GYRO_MODE_MASK);

    /* Check if the accelerometer is the only one enabled */
    if ((accel_mode != PWR_MGMT0_ACCEL_MODE_LP)
        && ((gyro_mode == PWR_MGMT0_GYRO_MODE_OFF)
            || (gyro_mode == PWR_MGMT0_GYRO_MODE_STANDBY))) {
        /* Get accelerometer's ODR for next required wait */
        status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &accel_config0_reg);
        acc_odr_bitfield = (ACCEL_CONFIG0_ODR_t)(accel_config0_reg & ACCEL_CONFIG0_ACCEL_ODR_MASK);
        accel_odr_us = inv_imu_convert_odr_bitfield_to_us(acc_odr_bitfield);
        /* Select the RC OSC as clock source for the accelerometer */
        status |= select_rcosc(s);
    }

    /* Enable/Switch the accelerometer in/to low power mode */
    /* Read a new time because select_rcosc() modified it */
    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    pwr_mgmt0_reg &= ~PWR_MGMT0_ACCEL_MODE_MASK;
    pwr_mgmt0_reg |= PWR_MGMT0_ACCEL_MODE_LP;
    status |= inv_imu_write_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    inv_imu_sleep_us(200);
    delay_ms(200);
    if ((accel_mode != PWR_MGMT0_ACCEL_MODE_LP)
        && ((gyro_mode == PWR_MGMT0_GYRO_MODE_OFF)
            || (gyro_mode == PWR_MGMT0_GYRO_MODE_STANDBY))) {
        /* Wait one accelerometer ODR before switching to the WU OSC */
        if (accel_odr_us > 200) { /* if ODR is smaller than 200 us, we already waited for one ODR above. */
            inv_imu_sleep_us(accel_odr_us - 200);
        }
        status |= select_wuosc(s);
    }

    if (accel_mode == PWR_MGMT0_ACCEL_MODE_OFF) {
        /* First data are wrong after accel enable using IIR filter
           There is no signal that says accel start-up has completed and data are stable using FIR filter
           So keep track of the time at start-up to discard the invalid data, about 20ms after enable
         */
        if (s->fifo_is_used) {
            s->accel_start_time_us = inv_imu_get_time_us();
        }
    }

    /* Enable the automatic RCOSC power on so that FIFO is entirely powered on */
    status |= inv_imu_read_reg(s, FIFO_CONFIG6_MREG1, 1, &value);
    value &= ~FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_MASK;
    status |= inv_imu_write_reg(s, FIFO_CONFIG6_MREG1, 1, &value);

    return status;
}

int inv_imu_enable_accel_low_noise_mode(struct inv_imu_device *s)
{
    int status = 0;
    PWR_MGMT0_ACCEL_MODE_t accel_mode;
    PWR_MGMT0_GYRO_MODE_t gyro_mode;
    ACCEL_CONFIG0_ODR_t acc_odr_bitfield;
    uint32_t accel_odr_us;
    uint8_t pwr_mgmt0_reg;
    uint8_t accel_config0_reg;

    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    accel_mode = (PWR_MGMT0_ACCEL_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_ACCEL_MODE_MASK);
    gyro_mode = (PWR_MGMT0_GYRO_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_GYRO_MODE_MASK);
    /* Check if the accelerometer is the only one enabled */
    if ((accel_mode == PWR_MGMT0_ACCEL_MODE_LP)
        && ((gyro_mode == PWR_MGMT0_GYRO_MODE_OFF)
            || (gyro_mode == PWR_MGMT0_GYRO_MODE_STANDBY))) {
        /* Get accelerometer's ODR for next required wait */
        status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &accel_config0_reg);
        acc_odr_bitfield = (ACCEL_CONFIG0_ODR_t)(accel_config0_reg & ACCEL_CONFIG0_ACCEL_ODR_MASK);
        accel_odr_us = inv_imu_convert_odr_bitfield_to_us(acc_odr_bitfield);
        /* Select the RC OSC as clock source for the accelerometer */
        status |= select_rcosc(s);
        /* Wait one accel ODR before switching to low noise mode */
        inv_imu_sleep_us(accel_odr_us);
    }

    /* Enable/Switch the accelerometer in/to low noise mode */
    /* Read a new time because select_rcosc() modified it */
    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    pwr_mgmt0_reg &= ~PWR_MGMT0_ACCEL_MODE_MASK;
    pwr_mgmt0_reg |= PWR_MGMT0_ACCEL_MODE_LN;
    status |= inv_imu_write_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    /*inv_imu_sleep_us(200); */
    delay_ms(1);
    if (accel_mode == PWR_MGMT0_ACCEL_MODE_OFF) {
        /* First data are wrong after accel enable using IIR filter
           There is no signal that says accel start-up has completed and data are stable using FIR filter
           So keep track of the time at start-up to discard the invalid data, about 20ms after enable
         */
        if (s->fifo_is_used) {
            s->accel_start_time_us = inv_imu_get_time_us();
        }
    }

    return status;
}

int inv_imu_disable_accel(struct inv_imu_device *s)
{
    int status = 0;
    int stop_fifo_usage = 0;
    uint32_t accel_odr_us;
    PWR_MGMT0_GYRO_MODE_t gyro_mode;
    ACCEL_CONFIG0_ODR_t acc_odr_bitfield;
    uint8_t pwr_mgmt0_reg;
    uint8_t accel_config0_reg, fifo_cfg_6_reg;

    /* Get accelerometer's ODR for next required wait */
    status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &accel_config0_reg);
    acc_odr_bitfield = (ACCEL_CONFIG0_ODR_t)(accel_config0_reg & ACCEL_CONFIG0_ACCEL_ODR_MASK);
    accel_odr_us = inv_imu_convert_odr_bitfield_to_us(acc_odr_bitfield);

    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    gyro_mode = (PWR_MGMT0_GYRO_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_GYRO_MODE_MASK);
    if ((gyro_mode == PWR_MGMT0_GYRO_MODE_OFF) && s->fifo_is_used) {
        /*
         * Accel is off and gyro is about to be turned off.
         * Flush FIFO so that there is no old data at next enable time
         */
        stop_fifo_usage = 1;
    }

    /* Check if accel is the last sensor enabled and bit rcosc dis is not set */
    status |= inv_imu_read_reg(s, FIFO_CONFIG6_MREG1, 1, &fifo_cfg_6_reg);
    if ((gyro_mode == PWR_MGMT0_GYRO_MODE_OFF)
        && ((fifo_cfg_6_reg & FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_MASK) == 0)) {
        /*
         * Disable the automatic RCOSC power on to avoid extra power consumption
         * in sleep mode (all sensors and clocks off)
         */
        fifo_cfg_6_reg |= ((1 & FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_MASK)
                           << FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_POS);
        status |= inv_imu_write_reg(s, FIFO_CONFIG6_MREG1, 1, &fifo_cfg_6_reg);
        inv_imu_sleep_us(accel_odr_us);
    }

    pwr_mgmt0_reg &= ~PWR_MGMT0_ACCEL_MODE_MASK;
    pwr_mgmt0_reg |= PWR_MGMT0_ACCEL_MODE_OFF;
    status |= inv_imu_write_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);

    if (stop_fifo_usage && s->fifo_is_used) {
        /* Reset FIFO explicitly so there is no data left in FIFO once all sensors are off */
        status |= inv_imu_reset_fifo(s);
    }

    return status;
}

int inv_imu_enable_gyro_low_noise_mode(struct inv_imu_device *s)
{
    int status = 0;
    PWR_MGMT0_ACCEL_MODE_t accel_mode;
    PWR_MGMT0_GYRO_MODE_t gyro_mode;
    ACCEL_CONFIG0_ODR_t acc_odr_bitfield;
    uint32_t accel_odr_us;
    uint8_t pwr_mgmt0_reg;
    uint8_t accel_config0_reg;
    uint64_t current_time;

    /*
     * Powering the gyroscope on immediately after powering it off can result in device failure.
     * The gyroscope proof mass can continue vibrating after it has been powered off,
     * and powering it back on immediately can result in unpredictable proof mass movement.
     * After powering the gyroscope off, a period of > 20 ms should be allowed
     * to elapse before it is powered back on.
     */
    if (s->gyro_power_off_tmst != UINT32_MAX) {
        current_time = inv_imu_get_time_us();
        /* Handle rollover */
        if (current_time <= s->gyro_power_off_tmst) {
            current_time += UINT32_MAX;
        }
        /* If 20 ms are not elapsed since power-off error is returned */
        if ((current_time - s->gyro_power_off_tmst) <= GYR_POWER_OFF_DUR_US) {
            return INV_ERROR_HW;
        }
    }

    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    accel_mode = (PWR_MGMT0_ACCEL_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_ACCEL_MODE_MASK);
    gyro_mode = (PWR_MGMT0_GYRO_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_GYRO_MODE_MASK);
    /* Check if the accelerometer is the only one enabled */
    if ((accel_mode == PWR_MGMT0_ACCEL_MODE_LP)
        && ((gyro_mode == PWR_MGMT0_GYRO_MODE_OFF)
            || (gyro_mode == PWR_MGMT0_GYRO_MODE_STANDBY))) {
        /* Get accelerometer's ODR for next required wait */
        status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &accel_config0_reg);
        acc_odr_bitfield = (ACCEL_CONFIG0_ODR_t)(accel_config0_reg & ACCEL_CONFIG0_ACCEL_ODR_MASK);
        accel_odr_us = inv_imu_convert_odr_bitfield_to_us(acc_odr_bitfield);
        /* Select the RC OSC as clock source for the accelerometer */
        status |= select_rcosc(s);
        /* Wait one accel ODR before enabling the gyroscope */
        inv_imu_sleep_us(accel_odr_us);
    }

    /* Enable/Switch the gyroscope in/to low noise mode */
    /* Read a new time because select_rcosc() modified it */
    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    pwr_mgmt0_reg &= ~PWR_MGMT0_GYRO_MODE_MASK;
    pwr_mgmt0_reg |= (uint8_t)PWR_MGMT0_GYRO_MODE_LN;
    status |= inv_imu_write_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    /*inv_imu_sleep_us(200); */
    delay_ms(1);
    if (gyro_mode == PWR_MGMT0_GYRO_MODE_OFF) {
        /* First data are wrong after gyro enable using IIR filter
           There is no signal that says Gyro start-up has completed and data are stable using FIR filter
           and the Gyro max start-up time is 40ms
           So keep track of the time at start-up to discard the invalid data, about 60ms after enable
         */
        if (s->fifo_is_used) {
            s->gyro_start_time_us = inv_imu_get_time_us();
        }
    }

    return status;
}

int inv_imu_disable_gyro(struct inv_imu_device *s)
{
    int status = 0;
    int stop_fifo_usage = 0;
    ACCEL_CONFIG0_ODR_t acc_odr_bitfield;
    uint32_t accel_odr_us;
    PWR_MGMT0_ACCEL_MODE_t accel_mode;
    uint8_t pwr_mgmt0_reg;
    uint8_t accel_config0_reg, fifo_cfg_6_reg;

    /* Get accelerometer's ODR for next required wait */
    status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &accel_config0_reg);
    acc_odr_bitfield = (ACCEL_CONFIG0_ODR_t)(accel_config0_reg & ACCEL_CONFIG0_ACCEL_ODR_MASK);
    accel_odr_us = inv_imu_convert_odr_bitfield_to_us(acc_odr_bitfield);

    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    accel_mode = (PWR_MGMT0_ACCEL_MODE_t)(pwr_mgmt0_reg & PWR_MGMT0_ACCEL_MODE_MASK);

    if ((accel_mode == PWR_MGMT0_ACCEL_MODE_OFF) && s->fifo_is_used) {
        /*
         * Accel is off and gyro is about to be turned off.
         * Flush FIFO so that there is no old data at next enable time
         */
        stop_fifo_usage = 1;
    }

    /* Check if the accelerometer is enabled in low power mode */
    if (accel_mode == PWR_MGMT0_ACCEL_MODE_LP) {
        /* Select the RC OSC as clock source for the accelerometer */
        status |= select_rcosc(s);
    }

    /* Check if gyro is the last sensor enabled and bit rcosc dis is not set */
    status |= inv_imu_read_reg(s, FIFO_CONFIG6_MREG1, 1, &fifo_cfg_6_reg);
    if ((accel_mode == PWR_MGMT0_ACCEL_MODE_OFF)
        && ((fifo_cfg_6_reg & FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_MASK) == 0)) {

        GYRO_CONFIG0_ODR_t gyro_odr_bitfield;
        uint32_t gyro_odr_us;
        uint8_t gyro_config0_reg;

        /* Read gyro odr to apply it to the sleep */
        status |= inv_imu_read_reg(s, GYRO_CONFIG0, 1, &gyro_config0_reg);
        gyro_odr_bitfield = (GYRO_CONFIG0_ODR_t)(gyro_config0_reg & GYRO_CONFIG0_GYRO_ODR_MASK);
        gyro_odr_us = inv_imu_convert_odr_bitfield_to_us(gyro_odr_bitfield);

        /*
         * Disable the automatic RCOSC power on to avoid extra power consumption
         * in sleep mode (all sensors and clocks off)
         */
        fifo_cfg_6_reg |= ((1 & FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_MASK)
                           << FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_POS);
        status |= inv_imu_write_reg(s, FIFO_CONFIG6_MREG1, 1, &fifo_cfg_6_reg);
        inv_imu_sleep_us(gyro_odr_us);
    }

    /* Read a new time because select_rcosc() modified it */
    status |= inv_imu_read_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    pwr_mgmt0_reg &= ~PWR_MGMT0_GYRO_MODE_MASK;
    pwr_mgmt0_reg |= PWR_MGMT0_GYRO_MODE_OFF;
    status |= inv_imu_write_reg(s, PWR_MGMT0, 1, &pwr_mgmt0_reg);
    /* keep track of gyro power-off time */
    s->gyro_power_off_tmst = inv_imu_get_time_us();

    if (accel_mode == PWR_MGMT0_ACCEL_MODE_LP) {
        /* Wait based on accelerometer ODR */
        inv_imu_sleep_us(2 * accel_odr_us);
        /* Select the WU OSC as clock source for the accelerometer */
        status |= select_wuosc(s);
    }

    if (stop_fifo_usage && s->fifo_is_used) {
        /* Reset FIFO explicitly so there is no data left in FIFO once all sensors are off */
        status |= inv_imu_reset_fifo(s);
    }

    return status;
}

int inv_imu_get_config_int1(struct inv_imu_device *s, inv_imu_interrupt_parameter_t *it)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, INT_SOURCE0, 1, &data);
    it->INV_UI_FSYNC = (inv_imu_interrupt_value)((data & INT_SOURCE0_FSYNC_INT1_EN_MASK) >> INT_SOURCE0_FSYNC_INT1_EN_POS);
    it->INV_UI_DRDY = (inv_imu_interrupt_value)((data & INT_SOURCE0_DRDY_INT1_EN_MASK) >> INT_SOURCE0_DRDY_INT1_EN_POS);
    it->INV_FIFO_THS = (inv_imu_interrupt_value)((data & INT_SOURCE0_FIFO_THS_INT1_EN_MASK) >> INT_SOURCE0_FIFO_THS_INT1_EN_POS);
    it->INV_FIFO_FULL = (inv_imu_interrupt_value)((data & INT_SOURCE0_FIFO_FULL_INT1_EN_MASK) >> INT_SOURCE0_FIFO_FULL_INT1_EN_POS);

    status |= inv_imu_read_reg(s, INT_SOURCE1, 1, &data);
    it->INV_SMD = (inv_imu_interrupt_value)((data & INT_SOURCE1_SMD_INT1_EN_MASK) >> INT_SOURCE1_SMD_INT1_EN_POS);
    it->INV_WOM_X = (inv_imu_interrupt_value)((data & INT_SOURCE1_WOM_X_INT1_EN_MASK) >> INT_SOURCE1_WOM_X_INT1_EN_POS);
    it->INV_WOM_Y = (inv_imu_interrupt_value)((data & INT_SOURCE1_WOM_Y_INT1_EN_MASK) >> INT_SOURCE1_WOM_Y_INT1_EN_POS);
    it->INV_WOM_Z = (inv_imu_interrupt_value)((data & INT_SOURCE1_WOM_Z_INT1_EN_MASK) >> INT_SOURCE1_WOM_Z_INT1_EN_POS);

    status |= inv_imu_read_reg(s, INT_SOURCE6_MREG1, 1, &data);
    it->INV_FF = (inv_imu_interrupt_value)((data & INT_SOURCE6_FF_INT1_EN_MASK) >> INT_SOURCE6_FF_INT1_EN_POS);
    it->INV_LOWG = (inv_imu_interrupt_value)((data & INT_SOURCE6_LOWG_INT1_EN_MASK) >> INT_SOURCE6_LOWG_INT1_EN_POS);
    it->INV_STEP_DET = (inv_imu_interrupt_value)((data & INT_SOURCE6_STEP_DET_INT1_EN_MASK) >> INT_SOURCE6_STEP_DET_INT1_EN_POS);
    it->INV_STEP_CNT_OVFL = (inv_imu_interrupt_value)((data & INT_SOURCE6_STEP_CNT_OFL_INT1_EN_MASK) >> INT_SOURCE6_STEP_CNT_OFL_INT1_EN_POS);
    it->INV_TILT_DET = (inv_imu_interrupt_value)((data & INT_SOURCE6_TILT_DET_INT1_EN_MASK) >> INT_SOURCE6_TILT_DET_INT1_EN_POS);

    return status;
}

static int inv_imu_get_status_int1(struct inv_imu_device *s, inv_imu_interrupt_parameter_t *it)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, INT_STATUS, 1, &data);
    it->INV_UI_FSYNC = (inv_imu_interrupt_value)((data & INT_STATUS_FSYNC_INT_MASK) >> INT_STATUS_FSYNC_INT_POS);
    it->INV_UI_DRDY = (inv_imu_interrupt_value)((data & INT_STATUS_PLL_RDY_INT_MASK) >> INT_STATUS_PLL_RDY_INT_POS);
    it->INV_FIFO_THS = (inv_imu_interrupt_value)((data & INT_STATUS_FIFO_THS_INT_MASK) >> INT_STATUS_FIFO_THS_INT_POS);
    it->INV_FIFO_FULL = (inv_imu_interrupt_value)((data & INT_STATUS_FIFO_FULL_INT_MASK) >> INT_STATUS_FIFO_FULL_INT_POS);

    status |= inv_imu_read_reg(s, INT_STATUS2, 1, &data);
    it->INV_SMD = (inv_imu_interrupt_value)((data & INT_STATUS2_SMD_INT_MASK) >> INT_STATUS2_SMD_INT_POS);
    it->INV_WOM_X = (inv_imu_interrupt_value)((data & INT_STATUS2_WOM_X_INT_MASK) >> INT_STATUS2_WOM_X_INT_POS);
    it->INV_WOM_Y = (inv_imu_interrupt_value)((data & INT_STATUS2_WOM_Y_INT_MASK) >> INT_STATUS2_WOM_Y_INT_POS);
    it->INV_WOM_Z = (inv_imu_interrupt_value)((data & INT_STATUS2_WOM_Z_INT_MASK) >> INT_STATUS2_WOM_Z_INT_POS);

    return status;
}

int inv_imu_device_reset(struct inv_imu_device *s)
{
    int status = INV_ERROR_SUCCESS;
    uint8_t data;
    uint8_t device_config_backup;
    uint8_t intf_config1_backup;

    status |= inv_imu_set_endianness(s, INTF_CONFIG0_DATA_LITTLE_ENDIAN);

    /* Backup registers to configure serial interface */
    status |= inv_imu_read_reg(s, DEVICE_CONFIG, 1, &device_config_backup);
    status |= inv_imu_read_reg(s, INTF_CONFIG1, 1, &intf_config1_backup);

    /* Trigger soft reset (bit is automatically cleared once the reset is completed) */
    data = (uint8_t)SIGNAL_PATH_RESET_SOFT_RESET_DEVICE_CONFIG_EN;
    status |= inv_imu_write_reg(s, SIGNAL_PATH_RESET, 1, &data);

    /* Check status and return if an error occured */

    /* Clear the reset done int */
    status |= inv_imu_read_reg(s, INT_STATUS, 1, &data);
    if (data != INT_STATUS_RESET_DONE_INT_MASK) {
        status |= INV_ERROR_UNEXPECTED;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "inv INT_STATUS = %x", data);
    }

    /* Make sure `need_mclk_cnt` is cleared (`reload_otp()` will need it)*/
    s->transport.need_mclk_cnt = 0;
    /* Reload OTP procedure (See AN-000273) */
    /*status |= reload_otp(s); */

    /* Restore registers to configure serial interface */
    status |= inv_imu_write_reg(s, DEVICE_CONFIG, 1, &device_config_backup);
    status |= inv_imu_write_reg(s, INTF_CONFIG1, 1, &intf_config1_backup);

    /* Init transport layer */
    status |= inv_imu_init_transport(s);

    status |= inv_imu_set_endianness(s, INTF_CONFIG0_DATA_LITTLE_ENDIAN);

    /* Read and set endianness for further processing */
    status |= inv_imu_get_endianness(s);

    return status;
}

#if 0
static int configure_serial_interface(struct inv_imu_device *s)
{
    uint8_t value;
    int status = 0;

    /* Enable I2C 50ns spike filtering */
    status |= inv_imu_read_reg(s, INTF_CONFIG1, 1, &value);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "inv read INTF_CONFIG1 value = %x", value);
    value &= ~(INTF_CONFIG1_I3C_SDR_EN_MASK | INTF_CONFIG1_I3C_DDR_EN_MASK);
    /*value |= (0 | 0); */
    status |= inv_imu_write_reg(s, INTF_CONFIG1, 1, &value);

    return status;
}

#endif
int inv_imu_set_timestamp_resolution(struct inv_imu_device *s, const TMST_CONFIG1_RESOL_t timestamp_resol)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, TMST_CONFIG1_MREG1, 1, &data);
    data &= ~TMST_CONFIG1_TMST_RES_MASK;
    data |= timestamp_resol;
    status |= inv_imu_write_reg(s, TMST_CONFIG1_MREG1, 1, &data);

    return status;
}

int inv_imu_set_config_int1(struct inv_imu_device *s, inv_imu_interrupt_parameter_t *it)
{
    int status = 0;
    uint8_t data[2];

    status |= inv_imu_read_reg(s, INT_SOURCE0, 2, &data[0]);

    data[0] &= ~(INT_SOURCE0_FSYNC_INT1_EN_MASK
                 | INT_SOURCE0_DRDY_INT1_EN_MASK
                 | INT_SOURCE0_FIFO_THS_INT1_EN_MASK
                 | INT_SOURCE0_FIFO_FULL_INT1_EN_MASK);
    data[0] |= ((it->INV_UI_FSYNC != 0) << INT_SOURCE0_FSYNC_INT1_EN_POS);
    data[0] |= ((it->INV_UI_DRDY != 0) << INT_SOURCE0_DRDY_INT1_EN_POS);
    data[0] |= ((it->INV_FIFO_THS != 0) << INT_SOURCE0_FIFO_THS_INT1_EN_POS);
    data[0] |= ((it->INV_FIFO_FULL != 0) << INT_SOURCE0_FIFO_FULL_INT1_EN_POS);

    data[1] &= ~(INT_SOURCE1_SMD_INT1_EN_MASK
                 | INT_SOURCE1_WOM_X_INT1_EN_MASK
                 | INT_SOURCE1_WOM_Y_INT1_EN_MASK
                 | INT_SOURCE1_WOM_Z_INT1_EN_MASK);
    data[1] |= ((it->INV_SMD != 0) << INT_SOURCE1_SMD_INT1_EN_POS);
    data[1] |= ((it->INV_WOM_X != 0) << INT_SOURCE1_WOM_X_INT1_EN_POS);
    data[1] |= ((it->INV_WOM_Y != 0) << INT_SOURCE1_WOM_Y_INT1_EN_POS);
    data[1] |= ((it->INV_WOM_Z != 0) << INT_SOURCE1_WOM_Z_INT1_EN_POS);

    status |= inv_imu_write_reg(s, INT_SOURCE0, 2, &data[0]);

    status |= inv_imu_read_reg(s, INT_SOURCE6_MREG1, 1, &data[0]);

    data[0] &= ~(INT_SOURCE6_FF_INT1_EN_MASK
                 | INT_SOURCE6_LOWG_INT1_EN_MASK
                 | INT_SOURCE6_STEP_DET_INT1_EN_MASK
                 | INT_SOURCE6_STEP_CNT_OFL_INT1_EN_MASK
                 | INT_SOURCE6_TILT_DET_INT1_EN_MASK);
    data[0] |= ((it->INV_FF != 0) << INT_SOURCE6_FF_INT1_EN_POS);
    data[0] |= ((it->INV_LOWG != 0) << INT_SOURCE6_LOWG_INT1_EN_POS);
    data[0] |= ((it->INV_STEP_DET != 0) << INT_SOURCE6_STEP_DET_INT1_EN_POS);
    data[0] |= ((it->INV_STEP_CNT_OVFL != 0) << INT_SOURCE6_STEP_CNT_OFL_INT1_EN_POS);
    data[0] |= ((it->INV_TILT_DET != 0) << INT_SOURCE6_TILT_DET_INT1_EN_POS);
    status |= inv_imu_write_reg(s, INT_SOURCE6_MREG1, 1, &data[0]);

    return status;
}

uint32_t inv_imu_convert_odr_bitfield_to_us(uint32_t odr_bitfield)
{
/*
   odr bitfield - frequency : odr ms
              - N/A
              - N/A
              - N/A
              - N/A
              - N/A
              - 1.6k      : 0.625ms
   (default) 6 - 800       : 1.25ms
              - 400       : 2.5 ms
              - 200       : 5 ms
              - 100       : 10 ms
             0 - 50       : 20 ms
             1 - 25       : 40 ms
             2 - 12.5     : 80 ms
             3 - 6.25     : 160 ms
             4 - 3.125    : 320 ms
             5 - 1.5625   : 640 ms
 */

    switch (odr_bitfield) {
        case ACCEL_CONFIG0_ODR_1600_HZ:    return 625;
        case ACCEL_CONFIG0_ODR_800_HZ:     return 1250;
        case ACCEL_CONFIG0_ODR_400_HZ:     return 2500;
        case ACCEL_CONFIG0_ODR_200_HZ:     return 5000;
        case ACCEL_CONFIG0_ODR_100_HZ:     return 10000;
        case ACCEL_CONFIG0_ODR_50_HZ:      return 20000;
        case ACCEL_CONFIG0_ODR_25_HZ:      return 40000;
        case ACCEL_CONFIG0_ODR_12_5_HZ:    return 80000;
        case ACCEL_CONFIG0_ODR_6_25_HZ:    return 160000;
        case ACCEL_CONFIG0_ODR_3_125_HZ:   return 320000;
        case ACCEL_CONFIG0_ODR_1_5625_HZ:
        default:                           return 640000;
    }
}

static int init_hardware_from_ui(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t value;
    inv_imu_interrupt_parameter_t config_int = { (inv_imu_interrupt_value)0 };

    /* Based on datasheet, start up time for register read/write after POR is 1ms and supply ramp time is 3ms */
    inv_imu_sleep_us(3000);

    status |= inv_imu_device_reset(s);

    /* Deactivate FSYNC by default */
    /*status |= inv_imu_disable_fsync(s); */

    /* Set default timestamp resolution 16us (Mobile use cases) */
    status |= inv_imu_set_timestamp_resolution(s, TMST_CONFIG1_RESOL_16us);

    /* Enable push pull on INT1 to avoid moving in Test Mode after a soft reset */
    status |= inv_imu_read_reg(s, INT_CONFIG, 1, &value);
    value &= ~INT_CONFIG_INT1_DRIVE_CIRCUIT_MASK;
    value |= (uint8_t)INT_CONFIG_INT1_DRIVE_CIRCUIT_PP;
    status |= inv_imu_write_reg(s, INT_CONFIG, 1, &value);

    /* Configure the INT1 interrupt pulse as active high */
    status |= inv_imu_read_reg(s, INT_CONFIG, 1, &value);
    value &= ~INT_CONFIG_INT1_POLARITY_MASK;
    value |= (uint8_t)INT_CONFIG_INT1_POLARITY_HIGH;
    status |= inv_imu_write_reg(s, INT_CONFIG, 1, &value);

    /* Set interrupt config */
    config_int.INV_UI_FSYNC = INV_IMU_DISABLE;
    config_int.INV_UI_DRDY = INV_IMU_DISABLE;
    config_int.INV_FIFO_THS = INV_IMU_ENABLE;
    config_int.INV_FIFO_FULL = INV_IMU_DISABLE;
    config_int.INV_SMD = INV_IMU_ENABLE;
    config_int.INV_WOM_X = INV_IMU_ENABLE;
    config_int.INV_WOM_Y = INV_IMU_ENABLE;
    config_int.INV_WOM_Z = INV_IMU_ENABLE;
    config_int.INV_FF = INV_IMU_ENABLE;
    config_int.INV_LOWG = INV_IMU_ENABLE;
    config_int.INV_STEP_DET = INV_IMU_ENABLE;
    config_int.INV_STEP_CNT_OVFL = INV_IMU_ENABLE;
    config_int.INV_TILT_DET = INV_IMU_ENABLE;
    status |= inv_imu_set_config_int1(s, &config_int);

    /* Enable FIFO: use 16-bit format by default (i.e. high res is disabled) */
    status |= inv_imu_configure_fifo(icm42670_sensor, s, INV_IMU_FIFO_DISABLED, 10);

    /*
     * Disable the automatic RCOSC power on to avoid
     * extra power consumption in sleep mode (all sensors and clocks off)
     */
    status |= inv_imu_read_reg(s, FIFO_CONFIG6_MREG1, 1, &value);
    value |= ((1 & FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_MASK) << FIFO_CONFIG6_RCOSC_REQ_ON_FIFO_THS_DIS_POS);
    status |= inv_imu_write_reg(s, FIFO_CONFIG6_MREG1, 1, &value);

    return status;
}

uint64_t inv_imu_get_time_us(void)
{
    return 0;
}

static const inv_imu_convert cvt_map = { { 1, 1, -1 }, { 1, 0, 2 } };
/*{
    { { 1, 1, 1}, {0, 1, 2} },
    { {-1, 1, 1}, {1, 0, 2} },
    { {-1,-1, 1}, {0, 1, 2} },
    { { 1,-1, 1}, {1, 0, 2} },

    { {-1, 1, -1}, {0, 1, 2} },
    { { 1, 1, -1}, {1, 0, 2} },
    { { 1,-1, -1}, {0, 1, 2} },
    { {-1,-1, -1}, {1, 0, 2} }
   };
 */

int get_acc_raw(acc_val_t *acc_val)
{
    int status = 0;
    uint8_t accel_reg[ACCEL_DATA_SIZE];
    int16_t accel[3] = { 0 };

    status = inv_imu_read_reg(&icm_driver, ACCEL_DATA_X1, ACCEL_DATA_SIZE, &accel_reg[0]);

    if (icm_driver.endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
        accel[cvt_map.map[0]] = cvt_map.sign[0] * ((accel_reg[0] << 8) | accel_reg[1]);
        accel[cvt_map.map[1]] = cvt_map.sign[1] * ((accel_reg[2] << 8) | accel_reg[3]);
        accel[cvt_map.map[2]] = cvt_map.sign[2] * ((accel_reg[4] << 8) | accel_reg[5]);
    }
    else {
        accel[cvt_map.map[0]] = cvt_map.sign[0] * ((accel_reg[1] << 8) | accel_reg[0]);
        accel[cvt_map.map[1]] = cvt_map.sign[1] * ((accel_reg[3] << 8) | accel_reg[2]);
        accel[cvt_map.map[2]] = cvt_map.sign[2] * ((accel_reg[5] << 8) | accel_reg[4]);
    }

    acc_val->x = accel[0];
    acc_val->y = accel[1];
    acc_val->z = accel[2];

    /*g_sensor_update_acc(acc_val); */

    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "acc:%d, %d, %d", acc_val->x, acc_val->y, acc_val->z); */
    return status;
}

int get_gyro_raw(gyro_val_t *gyro_val)
{
    int status = 0;
    uint8_t gyro_reg[GYRO_DATA_SIZE];
    int16_t gyro[3] = { 0 };

    status = inv_imu_read_reg(&icm_driver, GYRO_DATA_X1, GYRO_DATA_SIZE, &gyro_reg[0]);

    if (icm_driver.endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
        gyro[cvt_map.map[0]] = cvt_map.sign[0] * ((gyro_reg[0] << 8) | gyro_reg[1]);
        gyro[cvt_map.map[1]] = cvt_map.sign[1] * ((gyro_reg[2] << 8) | gyro_reg[3]);
        gyro[cvt_map.map[2]] = cvt_map.sign[2] * ((gyro_reg[4] << 8) | gyro_reg[5]);
    }
    else {
        gyro[cvt_map.map[0]] = cvt_map.sign[0] * ((gyro_reg[1] << 8) | gyro_reg[0]);
        gyro[cvt_map.map[1]] = cvt_map.sign[1] * ((gyro_reg[3] << 8) | gyro_reg[2]);
        gyro[cvt_map.map[2]] = cvt_map.sign[2] * ((gyro_reg[5] << 8) | gyro_reg[4]);
    }

    gyro_val->x = gyro[0];
    gyro_val->y = gyro[1];
    gyro_val->z = gyro[2];

    return status;
}

void get_acc_gravity_data(acc_gravity_val_t *gravity_acc)
{
    acc_val_t acc;

    get_acc_raw(&acc);
    gravity_acc->timestamp = sensor_get_ms();

    /*axis_acc[0] = (acc.x * PRE_G) / INT16_MAX * icm_driver.accel_fsr_g; */
    /*axis_acc[1] = (acc.y * PRE_G) / INT16_MAX * icm_driver.accel_fsr_g; */
    /*axis_acc[2] = (acc.z * PRE_G) / INT16_MAX * icm_driver.accel_fsr_g; */

    /*icm_driver.accel_k = PRE_G / INT16_MAX * icm_driver.accel_fsr_g; */
    gravity_acc->x = acc.x * icm_driver.accel_k;
    gravity_acc->y = acc.y * icm_driver.accel_k;
    gravity_acc->z = acc.z * icm_driver.accel_k;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "acc:%f, %f, %f", gravity_acc->x, gravity_acc->y, gravity_acc->z);
}

void get_gyro_gravity_data(acc_gravity_val_t *gravity_gyro)
{
    gyro_val_t gyro;

    get_gyro_raw(&gyro);
    gravity_gyro->timestamp = sensor_get_ms();

    /*axis_gyro[0] = (gyro.x * PRE_RAD) / INT16_MAX * icm_driver.gyro_fsr_dps; */
    /*axis_gyro[1] = (gyro.y * PRE_RAD) / INT16_MAX * icm_driver.gyro_fsr_dps; */
    /*axis_gyro[2] = (gyro.z * PRE_RAD) / INT16_MAX * icm_driver.gyro_fsr_dps; */

    /*icm_driver.gyro_k = PRE_RAD / INT16_MAX * icm_driver.gyro_fsr_dps; */
    gravity_gyro->x = gyro.x * icm_driver.gyro_k;
    gravity_gyro->y = gyro.y * icm_driver.gyro_k;
    gravity_gyro->z = gyro.z * icm_driver.gyro_k;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "gyro:%f, %f, %f", gravity_gyro->x, gravity_gyro->y, gravity_gyro->z);
}

int inv_imu_set_accel_frequency(struct inv_imu_device *s, const ACCEL_CONFIG0_ODR_t frequency)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &data);
    data &= ~ACCEL_CONFIG0_ACCEL_ODR_MASK;
    data |= frequency;
    status |= inv_imu_write_reg(s, ACCEL_CONFIG0, 1, &data);

    return status;
}

int inv_imu_set_gyro_frequency(struct inv_imu_device *s, const GYRO_CONFIG0_ODR_t frequency)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, GYRO_CONFIG0, 1, &data);
    data &= ~GYRO_CONFIG0_GYRO_ODR_MASK;
    data |= frequency;
    status |= inv_imu_write_reg(s, GYRO_CONFIG0, 1, &data);

    return status;
}

uint32_t inv_imu_get_fifo_timestamp_resolution_us_q24(struct inv_imu_device *s)
{
    int status = 0;
    uint8_t tmst_config1_reg;
    TMST_CONFIG1_RESOL_t tmst_resol;
    uint32_t scale_factor_q24 = 1 << 24;

    status |= inv_imu_read_reg(s, TMST_CONFIG1_MREG1, 1, &tmst_config1_reg);
    if (status < 0) {
        return 0;
    }

    tmst_resol = (TMST_CONFIG1_RESOL_t)(tmst_config1_reg & TMST_CONFIG1_TMST_RES_MASK);

    if (tmst_resol == TMST_CONFIG1_RESOL_16us) {
        return 16 * scale_factor_q24;
    }
    else if (tmst_resol == TMST_CONFIG1_RESOL_1us) {
        return 1 * scale_factor_q24;
    }

    /* Should not happen, return 0 */
    return 0;
}

int inv_imu_get_accel_fsr(struct inv_imu_device *s, ACCEL_CONFIG0_FS_SEL_t *accel_fsr_g)
{
    int status = 0;
    uint8_t accel_config0_reg;

    if ((s->fifo_highres_enabled) && (s->fifo_is_used == INV_IMU_FIFO_ENABLED)) {
        *accel_fsr_g = ACCEL_CONFIG0_FS_SEL_MAX;
    }
    else {
        status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &accel_config0_reg);
        *accel_fsr_g = (ACCEL_CONFIG0_FS_SEL_t)(accel_config0_reg & ACCEL_CONFIG0_ACCEL_UI_FS_SEL_MASK);
    }

    return status;
}

int inv_imu_get_gyro_fsr(struct inv_imu_device *s, GYRO_CONFIG0_FS_SEL_t *gyro_fsr_dps)
{
    int status = 0;
    uint8_t gyro_config0_reg;

    if ((s->fifo_highres_enabled) && (s->fifo_is_used == INV_IMU_FIFO_ENABLED)) {
        *gyro_fsr_dps = GYRO_CONFIG0_FS_SEL_MAX;
    }
    else {
        status |= inv_imu_read_reg(s, GYRO_CONFIG0, 1, &gyro_config0_reg);
        *gyro_fsr_dps = (GYRO_CONFIG0_FS_SEL_t)(gyro_config0_reg & GYRO_CONFIG0_GYRO_UI_FS_SEL_MASK);
    }

    return status;
}

static void get_accel_and_gyr_fsr(uint16_t *accel_fsr_g, uint16_t *gyro_fsr_dps)
{
    ACCEL_CONFIG0_FS_SEL_t accel_fsr_bitfield;
    GYRO_CONFIG0_FS_SEL_t gyro_fsr_bitfield;

    inv_imu_get_accel_fsr(&icm_driver, &accel_fsr_bitfield);
    switch (accel_fsr_bitfield) {
        case ACCEL_CONFIG0_FS_SEL_2g:
            *accel_fsr_g = 2;
            break;
        case ACCEL_CONFIG0_FS_SEL_4g:
            *accel_fsr_g = 4;
            break;
        case ACCEL_CONFIG0_FS_SEL_8g:
            *accel_fsr_g = 8;
            break;
        case ACCEL_CONFIG0_FS_SEL_16g:
            *accel_fsr_g = 16;
            break;
        default:
            *accel_fsr_g = 0;
    }

    inv_imu_get_gyro_fsr(&icm_driver, &gyro_fsr_bitfield);
    switch (gyro_fsr_bitfield) {
        case GYRO_CONFIG0_FS_SEL_250dps:
            *gyro_fsr_dps = 250;
            break;
        case GYRO_CONFIG0_FS_SEL_500dps:
            *gyro_fsr_dps = 500;
            break;
        case GYRO_CONFIG0_FS_SEL_1000dps:
            *gyro_fsr_dps = 1000;
            break;
        case GYRO_CONFIG0_FS_SEL_2000dps:
            *gyro_fsr_dps = 2000;
            break;
        default:
            *gyro_fsr_dps = 0;
    }
}

void imu_callback(struct sensor_dat_point_t *buf, inv_imu_sensor_event_t *event, uint64_t timestamp)
{
    uint64_t timestamp;
    int16_t accel[3], gyro[3];
    struct sensor_dat_point_t points;

    memset(&points, 0x00, sizeof(struct sensor_dat_point_t));

#if SCALED_DATA_G_DPS
    float accel_g[3];
    float gyro_dps[3];
    float temp_degc;
    uint16_t accel_fsr_g, gyro_fsr_dps;
#endif

#if USE_FIFO
    static uint64_t last_fifo_timestamp = 0;
    static uint32_t rollover_num = 0;
    /* Handle rollover */
    if (last_fifo_timestamp > event->timestamp_fsync) {
        rollover_num++;
    }
    last_fifo_timestamp = event->timestamp_fsync;

    /* Compute timestamp in us */
    timestamp = event->timestamp_fsync + rollover_num * UINT16_MAX;
    timestamp *= inv_imu_get_fifo_timestamp_resolution_us_q24(&icm_driver);
    timestamp /= (1UL << 24);
    icm_driver.fifo_highres_enabled = 0;

    if (icm_driver.fifo_highres_enabled) {
        accel[0] = (((int32_t)event->accel[0] << 4)) | event->accel_high_res[0];
        accel[1] = (((int32_t)event->accel[1] << 4)) | event->accel_high_res[1];
        accel[2] = (((int32_t)event->accel[2] << 4)) | event->accel_high_res[2];

        gyro[0] = (((int32_t)event->gyro[0] << 4)) | event->gyro_high_res[0];
        gyro[1] = (((int32_t)event->gyro[1] << 4)) | event->gyro_high_res[1];
        gyro[2] = (((int32_t)event->gyro[2] << 4)) | event->gyro_high_res[2];
    }
    else {
        accel[0] = event->accel[0];
        accel[1] = event->accel[1];
        accel[2] = event->accel[2];

        gyro[0] = event->gyro[0];
        gyro[1] = event->gyro[1];
        gyro[2] = event->gyro[2];
    }
#else

    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "imu_callback  ax:%d ay:%d az:%d \r\n",event->accel[0],event->accel[1],event->accel[2]); */

    accel[0] = event->accel[0];
    accel[1] = event->accel[1];
    accel[2] = event->accel[2];

    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "imu_callback  gx:%d gy:%d gz:%d \r\n",event->gyro[0],event->gyro[1],event->gyro[2]); */
    gyro[0] = event->gyro[0];
    gyro[1] = event->gyro[1];
    gyro[2] = event->gyro[2];

    /* Force sensor_mask so it gets displayed below */
    event->sensor_mask |= (1 << INV_SENSOR_TEMPERATURE);
    event->sensor_mask |= (1 << INV_SENSOR_ACCEL);
    event->sensor_mask |= (1 << INV_SENSOR_GYRO);
#endif

#if SCALED_DATA_G_DPS
    /*
     * Convert raw data into scaled data in g and dps
     */
    get_accel_and_gyr_fsr(&accel_fsr_g, &gyro_fsr_dps);
    if (event->sensor_mask & (1 << INV_SENSOR_ACCEL)) {
        points.timestamp = timestamp;
        points.axis = TripleAxisSensorEvent;
        points.x = accel[0];
        points.y = accel[1];
        points.z = accel[2];
        memcpy(buf, (void *)(&points), sizeof(struct sensor_dat_point_t));
        icm42670_sensor->data_len++;
        if (icm42670_sensor->data_len >= 32) {
            icm42670_sensor->data_len = 0;
        }
    }

    if (event->sensor_mask & (1 << INV_SENSOR_GYRO)) {
        gyro_dps[0] = (float)(gyro[0] * gyro_fsr_dps) / UINT16_MAX;
        gyro_dps[1] = (float)(gyro[1] * gyro_fsr_dps) / UINT16_MAX;
        gyro_dps[2] = (float)(gyro[2] * gyro_fsr_dps) / UINT16_MAX;
    }
    if (USE_HIGH_RES_MODE || !USE_FIFO) {
        temp_degc = 25 + ((float)event->temperature / 128);
    }
    else {
        temp_degc = 25 + ((float)event->temperature / 2);
    }

    /*
     * Output scaled data on UART link
     */
    if (event->sensor_mask & (1 << INV_SENSOR_ACCEL) && event->sensor_mask & (1 << INV_SENSOR_GYRO)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%lld: %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f",
                         timestamp,
                         accel_g[0], accel_g[1], accel_g[2],
                         temp_degc,
                         gyro_dps[0], gyro_dps[1], gyro_dps[2]);
    }
    else if (event->sensor_mask & (1 << INV_SENSOR_GYRO)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%lld: NA, NA, NA, %.3f, %.3f, %.3f, %.3f",
                         timestamp,
                         temp_degc,
                         gyro_dps[0], gyro_dps[1], gyro_dps[2]);
    }
    else if (event->sensor_mask & (1 << INV_SENSOR_ACCEL)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%lld: %.3f, %.3f, %.3f, %.3f, NA, NA, NA",
                         timestamp,
                         accel_g[0], accel_g[1], accel_g[2],
                         temp_degc);
    }
#else
    /*
     * Output raw data on UART link
     */
    if (event->sensor_mask & (1 << INV_SENSOR_ACCEL) && event->sensor_mask & (1 << INV_SENSOR_GYRO)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%u: %d, %d, %d, %d, %d, %d, %d",
                         (uint32_t)timestamp,
                         accel[0], accel[1], accel[2],
                         event->temperature,
                         gyro[0], gyro[1], gyro[2]);
    }
    else if (event->sensor_mask & (1 << INV_SENSOR_GYRO)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%u: NA, NA, NA, %d, %d, %d, %d",
                         (uint32_t)timestamp,
                         event->temperature,
                         gyro[0], gyro[1], gyro[2]);
    }
    else if (event->sensor_mask & (1 << INV_SENSOR_ACCEL)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%lld: %d, %d, %d, %d, NA, NA, NA",
                         timestamp,
                         accel[0], accel[1], accel[2],
                         event->temperature);
    }
#endif
}

int inv_imu_configure_fifo(SensorDevice *dev, struct inv_imu_device *s, INV_IMU_FIFO_CONFIG_t fifo_config, uint32_t water_level)
{
    int status = 0;
    uint8_t data;
    inv_imu_interrupt_parameter_t config_int = { (inv_imu_interrupt_value)0 };

    s->fifo_is_used = fifo_config;

    inv_imu_switch_on_mclk(s);

    switch (fifo_config) {

        case INV_IMU_FIFO_ENABLED:
            /* Configure:
               - FIFO record mode i.e FIFO count unit is packet
               - FIFO snapshot mode i.e drop the data when the FIFO overflows
               - Timestamp is logged in FIFO
               - Little Endian fifo_count
             */

            status |= inv_imu_read_reg(s, INTF_CONFIG0, 1, &data);
            data &= ~(INTF_CONFIG0_FIFO_COUNT_FORMAT_MASK
                      | INTF_CONFIG0_FIFO_COUNT_ENDIAN_MASK);
            data |= (uint8_t)INTF_CONFIG0_FIFO_COUNT_REC_RECORD
                    | (uint8_t)INTF_CONFIG0_FIFO_COUNT_LITTLE_ENDIAN;
            status |= inv_imu_write_reg(s, INTF_CONFIG0, 1, &data);

            status |= inv_imu_read_reg(s, FIFO_CONFIG1, 1, &data);
            data &= ~(FIFO_CONFIG1_FIFO_MODE_MASK
                      | FIFO_CONFIG1_FIFO_BYPASS_MASK);
            data |= (uint8_t)FIFO_CONFIG1_FIFO_MODE_SNAPSHOT
                    | (uint8_t)FIFO_CONFIG1_FIFO_BYPASS_OFF;
            status |= inv_imu_write_reg(s, FIFO_CONFIG1, 1, &data);

            status |= inv_imu_read_reg(s, TMST_CONFIG1_MREG1, 1, &data);
            data &= ~TMST_CONFIG1_TMST_EN_MASK;
            data |= TMST_CONFIG1_TMST_EN;
            status |= inv_imu_write_reg(s, TMST_CONFIG1_MREG1, 1, &data);

            /* restart and reset FIFO configuration */
            status |= inv_imu_read_reg(s, FIFO_CONFIG5_MREG1, 1, &data);

            if (dev->tag == TAG_ACCEL) {
                data &= ~(FIFO_CONFIG5_FIFO_ACCEL_EN_MASK
                          | FIFO_CONFIG5_FIFO_TMST_FSYNC_EN_MASK
                          | FIFO_CONFIG5_FIFO_HIRES_EN_MASK);
                data |= ((uint8_t)FIFO_CONFIG5_ACCEL_EN
                         | (uint8_t)FIFO_CONFIG5_TMST_FSYNC_EN
                         | (uint8_t)FIFO_CONFIG5_WM_GT_TH_EN);
                status |= inv_imu_write_reg(s, FIFO_CONFIG5_MREG1, 1, &data);
            }

            if (dev->tag == TAG_GYRO) {
                data &= ~(FIFO_CONFIG5_FIFO_GYRO_EN_MASK
                          | FIFO_CONFIG5_FIFO_TMST_FSYNC_EN_MASK
                          | FIFO_CONFIG5_FIFO_HIRES_EN_MASK);
                data |= ((uint8_t)FIFO_CONFIG5_GYRO_EN
                         | (uint8_t)FIFO_CONFIG5_TMST_FSYNC_EN
                         | (uint8_t)FIFO_CONFIG5_WM_GT_TH_EN);
                status |= inv_imu_write_reg(s, FIFO_CONFIG5_MREG1, 1, &data);
            }
            /* Configure FIFO WM so that INT is triggered for each packet */
            data = water_level;
            status |= inv_imu_write_reg(s, FIFO_CONFIG2, 1, &data);

            /* Disable Data Ready Interrupt */
            status |= inv_imu_get_config_int1(s, &config_int);
            config_int.INV_UI_DRDY = INV_IMU_DISABLE;
            config_int.INV_FIFO_FULL = INV_IMU_ENABLE;
            config_int.INV_FIFO_THS = INV_IMU_ENABLE;
            status |= inv_imu_set_config_int1(s, &config_int);
            break;

        case INV_IMU_FIFO_DISABLED:
            /* make sure FIFO is disabled */
            status |= inv_imu_read_reg(s, FIFO_CONFIG1, 1, &data);
            data &= ~FIFO_CONFIG1_FIFO_BYPASS_MASK;
            data |= (uint8_t)FIFO_CONFIG1_FIFO_BYPASS_ON;
            status |= inv_imu_write_reg(s, FIFO_CONFIG1, 1, &data);

            /* restart and reset FIFO configuration */
            status |= inv_imu_read_reg(s, FIFO_CONFIG5_MREG1, 1, &data);
            data &= ~(FIFO_CONFIG5_FIFO_GYRO_EN_MASK
                      | FIFO_CONFIG5_FIFO_ACCEL_EN_MASK
                      | FIFO_CONFIG5_FIFO_TMST_FSYNC_EN_MASK);
            data |= ((uint8_t)FIFO_CONFIG5_GYRO_DIS
                     | (uint8_t)FIFO_CONFIG5_ACCEL_DIS
                     | (uint8_t)FIFO_CONFIG5_TMST_FSYNC_EN);
            status |= inv_imu_write_reg(s, FIFO_CONFIG5_MREG1, 1, &data);

            /* Enable Data Ready Interrupt */
            status |= inv_imu_get_config_int1(s, &config_int);
            config_int.INV_UI_DRDY = INV_IMU_ENABLE;
            status |= inv_imu_set_config_int1(s, &config_int);
            break;

        default:
            status = -1;
    }

    status |= inv_imu_switch_off_mclk(s);

    return status;
}

int inv_imu_set_accel_fsr(struct inv_imu_device *s, ACCEL_CONFIG0_FS_SEL_t accel_fsr_g)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, ACCEL_CONFIG0, 1, &data);
    data &= ~ACCEL_CONFIG0_ACCEL_UI_FS_SEL_MASK;
    data |= accel_fsr_g;
    status |= inv_imu_write_reg(s, ACCEL_CONFIG0, 1, &data);

    return status;
}

int inv_imu_set_gyro_fsr(struct inv_imu_device *s, GYRO_CONFIG0_FS_SEL_t gyro_fsr_dps)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, GYRO_CONFIG0, 1, &data);
    data &= ~GYRO_CONFIG0_GYRO_UI_FS_SEL_MASK;
    data |= gyro_fsr_dps;
    status |= inv_imu_write_reg(s, GYRO_CONFIG0, 1, &data);

    return status;
}

int inv_imu_get_data_from_registers(struct inv_imu_device *s)
{
    int status = 0;
    /*uint8_t int_status; */
    uint8_t temperature[2];
    uint8_t accel[ACCEL_DATA_SIZE];
    uint8_t gyro[GYRO_DATA_SIZE];
    inv_imu_sensor_event_t event;
    struct sensor_dat_point_t *dst_buf = NULL;

    dst_buf = (struct sensor_dat_point_t *)(icm42670_sensor->data_buf);

    /* Ensure data ready status bit is set */
    /*	if ((status |= inv_imu_read_reg(s, INT_STATUS_DRDY, 1, &int_status))) */
    /*	return status; */

    /*if (int_status & INT_STATUS_DRDY_DATA_RDY_INT_MASK) { */

    status |= inv_imu_read_reg(s, TEMP_DATA1, 2, &temperature[0]);

    if (s->endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
        event.temperature = (((int16_t)temperature[0]) << 8) | temperature[1];
    }
    else {
        event.temperature = (((int16_t)temperature[1]) << 8) | temperature[0];
    }

    status |= inv_imu_read_reg(s, ACCEL_DATA_X1, ACCEL_DATA_SIZE, &accel[0]);

    if (s->endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
        event.accel[0] = (accel[0] << 8) | accel[1];
        event.accel[1] = (accel[2] << 8) | accel[3];
        event.accel[2] = (accel[4] << 8) | accel[5];
    }
    else {
        event.accel[0] = (accel[1] << 8) | accel[0];
        event.accel[1] = (accel[3] << 8) | accel[2];
        event.accel[2] = (accel[5] << 8) | accel[4];
    }

    status |= inv_imu_read_reg(s, GYRO_DATA_X1, GYRO_DATA_SIZE, &gyro[0]);

    if (s->endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
        event.gyro[0] = (gyro[0] << 8) | gyro[1];
        event.gyro[1] = (gyro[2] << 8) | gyro[3];
        event.gyro[2] = (gyro[4] << 8) | gyro[5];
    }
    else {
        event.gyro[0] = (gyro[1] << 8) | gyro[0];
        event.gyro[1] = (gyro[3] << 8) | gyro[2];
        event.gyro[2] = (gyro[5] << 8) | gyro[4];
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "event.accel[0] = %d event.accel[1]=%d event.accel[2] = %d", event.accel[0], event.accel[1], event.accel[2]);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "event.gyro[0] = %d event.gyro[1]=%d event.gyro[2] = %d", event.gyro[0], event.gyro[1], event.gyro[2]);
    /* call sensor event callback */
    if (s->sensor_event_cb) {
        s->sensor_event_cb(dst_buf, &event, icm42670_sensor->new_timestamp);
    }
    /*imu_callback(&event); */

    /* Only perform dummy write if needed (fix for HW bug: COR-1672) */
    if (s->transport.serif.serif_type == UI_I2C) {
        status |= inv_imu_write_reg(s, WHO_AM_I, 0, 0);
    }
    /* */
    /*else: Data Ready was not reached*/

    return status;
}

int inv_imu_get_data_from_fifo(struct inv_imu_device *s)
{
    uint64_t cur_time_ns = 0;
    int status = 0;
    uint16_t packet_count_i, packet_count, total_packet_count = 0;
    uint16_t packet_size = FIFO_HEADER_SIZE
                           + FIFO_ACCEL_DATA_SIZE
                           + FIFO_GYRO_DATA_SIZE
                           + FIFO_TEMP_DATA_SIZE
                           + FIFO_TS_FSYNC_SIZE;
    fifo_header_t *header;
    struct sensor_dat_point_t *dst_buf = NULL;

    icm42670_sensor->data_len = 0;
    dst_buf = (struct sensor_dat_point_t *)(icm42670_sensor->data_buf);
    uint8_t data[2];

    /*
     * Force the idle bit to disable
     * The chip expects no delay between reading the FIFO count and reading FIFO data.
     * If the program is interrupted for more than 1ms, the chip will switch the clock,
     * and we won't guarantee the proper functioning of the "read fifo" operation.
     */
    status |= inv_imu_switch_on_mclk(s);

    /* FIFO record mode configured at driver init, so we read packet number, not byte count */
    if ((status |= inv_imu_read_reg(s, FIFO_COUNTH, 2, &data[0])) != INV_ERROR_SUCCESS) {
        status |= inv_imu_switch_off_mclk(s);
        return status;
    }

    total_packet_count = (uint16_t)(data[0] | (data[1] << 8));
    packet_count = total_packet_count;
    update_sensor_dev_interval_time(icm42670_sensor, packet_count);

    while (packet_count > 0) {
        uint16_t invalid_frame_cnt = 0;
        /* Read FIFO only when data is expected in FIFO */
        /* fifo_idx type variable must be large enough to parse the FIFO_MIRRORING_SIZE */
        uint16_t fifo_idx = 0;

        if (s->fifo_highres_enabled) {
            packet_size = FIFO_20BYTES_PACKET_SIZE;
        }

        if ((status |= inv_imu_read_reg(s, FIFO_DATA, packet_size * packet_count, s->fifo_data))) {
            /*
             * Sensor data is in FIFO according to FIFO_COUNT but failed to read FIFO,
             * reset FIFO and try next chance
             */
            status |= inv_imu_reset_fifo(s);
            status |= inv_imu_switch_off_mclk(s);
            return status;
        }
        cur_time_ns = icm42670_sensor->new_timestamp - packet_count * icm42670_sensor->interval_time;

        for (packet_count_i = 0; packet_count_i < packet_count; packet_count_i++) {
            inv_imu_sensor_event_t event;
            event.sensor_mask = 0;
            header = (fifo_header_t *)&s->fifo_data[fifo_idx];
            fifo_idx += FIFO_HEADER_SIZE;

            /* Decode invalid frame, this typically happens if packet_count is greater
               than 2 in case of WOM event since FIFO_THS IRQ is disabled if WOM is enabled,
               and we wake up only upon a WOM event so we can have more than 1 ACC packet in FIFO
               and we do not wait the oscillator wake-up time so we will receive 1 invalid packet,
               which we will read again upon next FIFO read operation thanks to while() loop*/
            if ((header->Byte == 0x80)) {
                uint8_t is_invalid_frame = 1;
                /* Check N-FIFO_HEADER_SIZE remaining bytes are all 0 to be invalid frame */
                for (uint8_t i = 0; i < (packet_size - FIFO_HEADER_SIZE); i++) {
                    if (s->fifo_data[fifo_idx + i]) {
                        is_invalid_frame = 0;
                        break;
                    }
                }
                /* In case of invalid frame read FIFO will be retried for this packet */
                invalid_frame_cnt += is_invalid_frame;
            }
            else {
                /* Decode packet */
                if (header->bits.msg_bit) {
                    /* MSG BIT set in FIFO header, Resetting FIFO */
                    status |= inv_imu_reset_fifo(s);
                    status |= inv_imu_switch_off_mclk(s);
                    return INV_ERROR;
                }

                if (header->bits.accel_bit) {
                    if (s->endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
                        event.accel[0] = (s->fifo_data[0 + fifo_idx] << 8) | s->fifo_data[1 + fifo_idx];
                        event.accel[1] = (s->fifo_data[2 + fifo_idx] << 8) | s->fifo_data[3 + fifo_idx];
                        event.accel[2] = (s->fifo_data[4 + fifo_idx] << 8) | s->fifo_data[5 + fifo_idx];
                    }
                    else {
                        event.accel[0] = (s->fifo_data[1 + fifo_idx] << 8) | s->fifo_data[0 + fifo_idx];
                        event.accel[1] = (s->fifo_data[3 + fifo_idx] << 8) | s->fifo_data[2 + fifo_idx];
                        event.accel[2] = (s->fifo_data[5 + fifo_idx] << 8) | s->fifo_data[4 + fifo_idx];
                    }
                    fifo_idx += FIFO_ACCEL_DATA_SIZE;
                }

                if (header->bits.gyro_bit) {
                    if (s->endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
                        event.gyro[0] = (s->fifo_data[0 + fifo_idx] << 8) | s->fifo_data[1 + fifo_idx];
                        event.gyro[1] = (s->fifo_data[2 + fifo_idx] << 8) | s->fifo_data[3 + fifo_idx];
                        event.gyro[2] = (s->fifo_data[4 + fifo_idx] << 8) | s->fifo_data[5 + fifo_idx];
                    }
                    else {
                        event.gyro[0] = (s->fifo_data[1 + fifo_idx] << 8) | s->fifo_data[0 + fifo_idx];
                        event.gyro[1] = (s->fifo_data[3 + fifo_idx] << 8) | s->fifo_data[2 + fifo_idx];
                        event.gyro[2] = (s->fifo_data[5 + fifo_idx] << 8) | s->fifo_data[4 + fifo_idx];
                    }
                    fifo_idx += FIFO_GYRO_DATA_SIZE;
                }

                if ((header->bits.accel_bit) || (header->bits.gyro_bit)) {
                    /*
                     * The coarse temperature (8 or 16B FIFO packet format)
                     * range is ± 64 degrees with 0.5°C resolution.
                     * but the fine temperature range (2 bytes) (20B FIFO packet format) is
                     * ± 256 degrees with (1/128)°C resolution
                     */
                    if (header->bits.twentybits_bit) {
                        if (s->endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
                            event.temperature = (((int16_t)s->fifo_data[0 + fifo_idx]) << 8)
                                                | s->fifo_data[1 + fifo_idx];
                        }
                        else {
                            event.temperature = (((int16_t)s->fifo_data[1 + fifo_idx]) << 8)
                                                | s->fifo_data[0 + fifo_idx];
                        }
                        fifo_idx += FIFO_TEMP_DATA_SIZE + FIFO_TEMP_HIGH_RES_SIZE;

                        /* new temperature data */
                        if (event.temperature != INVALID_VALUE_FIFO) {
                            event.sensor_mask |= (1 << INV_SENSOR_TEMPERATURE);
                        }
                    }
                    else {
                        /* cast to int8_t since FIFO is in 16 bits mode (temperature on 8 bits) */
                        event.temperature = (int8_t)s->fifo_data[0 + fifo_idx];
                        fifo_idx += FIFO_TEMP_DATA_SIZE;

                        /* new temperature data */
                        if (event.temperature != INVALID_VALUE_FIFO_1B) {
                            event.sensor_mask |= (1 << INV_SENSOR_TEMPERATURE);
                        }
                    }
                }

                if ((header->bits.timestamp_bit) || (header->bits.fsync_bit)) {
                    if (s->endianness_data == INTF_CONFIG0_DATA_BIG_ENDIAN) {
                        event.timestamp_fsync = (s->fifo_data[0 + fifo_idx] << 8) | s->fifo_data[1 + fifo_idx];
                    }
                    else {
                        event.timestamp_fsync = (s->fifo_data[1 + fifo_idx] << 8) | s->fifo_data[0 + fifo_idx];
                    }
                    fifo_idx += FIFO_TS_FSYNC_SIZE;
                    /* new fsync event */
                    if (header->bits.fsync_bit) {
                        event.sensor_mask |= (1 << INV_SENSOR_FSYNC_EVENT);
                    }
                }

                if (header->bits.accel_bit) {
                    if ((event.accel[0] != INVALID_VALUE_FIFO)
                        && (event.accel[1] != INVALID_VALUE_FIFO)
                        && (event.accel[2] != INVALID_VALUE_FIFO)) {
                        if (s->accel_start_time_us == UINT32_MAX) {
                            event.sensor_mask |= (1 << INV_SENSOR_ACCEL);
                        }
                        else {
                            if (!header->bits.fsync_bit) {
                                /* Discard first data after startup to let output to settle */
                                if ((inv_imu_get_time_us() - s->accel_start_time_us) >= ACC_STARTUP_TIME_US) {
                                    s->accel_start_time_us = UINT16_MAX;
                                    event.sensor_mask |= (1 << INV_SENSOR_ACCEL);
                                }
                            }
                        }

                        if ((event.sensor_mask & (1 << INV_SENSOR_ACCEL)) && (header->bits.twentybits_bit)) {
                            event.accel_high_res[0] = (s->fifo_data[0 + fifo_idx] >> 4) & 0xF;
                            event.accel_high_res[1] = (s->fifo_data[1 + fifo_idx] >> 4) & 0xF;
                            event.accel_high_res[2] = (s->fifo_data[2 + fifo_idx] >> 4) & 0xF;
                        }
                    }
                }

                if (header->bits.gyro_bit) {
                    if ((event.gyro[0] != INVALID_VALUE_FIFO)
                        && (event.gyro[1] != INVALID_VALUE_FIFO)
                        && (event.gyro[2] != INVALID_VALUE_FIFO)) {
                        if (s->gyro_start_time_us == UINT32_MAX) {
                            event.sensor_mask |= (1 << INV_SENSOR_GYRO);
                        }
                        else {
                            if (!header->bits.fsync_bit) {
                                /* Discard first data after startup to let output to settle */
                                if ((inv_imu_get_time_us() - s->gyro_start_time_us) >= GYR_STARTUP_TIME_US) {
                                    s->gyro_start_time_us = UINT16_MAX;
                                    event.sensor_mask |= (1 << INV_SENSOR_GYRO);
                                }
                            }
                        }

                        if ((event.sensor_mask & (1 << INV_SENSOR_GYRO)) && (header->bits.twentybits_bit)) {
                            event.gyro_high_res[0] = (s->fifo_data[0 + fifo_idx]) & 0xF;
                            event.gyro_high_res[1] = (s->fifo_data[1 + fifo_idx]) & 0xF;
                            event.gyro_high_res[2] = (s->fifo_data[2 + fifo_idx]) & 0xF;
                        }
                    }
                }

                if (header->bits.twentybits_bit) {
                    fifo_idx += FIFO_ACCEL_GYRO_HIGH_RES_SIZE;
                }

                /* call sensor event callback */
                if (s->sensor_event_cb) {
                    s->sensor_event_cb(dst_buf, &event, cur_time_ns);
                    dst_buf++;
                }
            }   /* end of else invalid frame */
            cur_time_ns += icm42670_sensor->interval_time;
        }       /* end of FIFO read for loop */
        packet_count = invalid_frame_cnt;
    }           /*end of while: packet_count > 0*/
    icm42670_sensor->old_timestamp = cur_time_ns;

    status |= inv_imu_switch_off_mclk(s);

    return total_packet_count;
}

int inv_imu_init(struct inv_imu_device *s, struct inv_imu_serif *serif, void (*sensor_event_cb)(struct sensor_dat_point_t *buf, inv_imu_sensor_event_t *event, uint64_t timestamp))
{
    int status = 0;

    memset(s, 0, sizeof(*s));

    s->transport.serif = *serif;

    /* Based on datasheet, start up time for register read/write after POR is 1ms and supply ramp time is 3ms */
    inv_imu_sleep_us(3000);

    /*if ((status |= configure_serial_interface(s)) != 0 ) */
    /*	APP_LOG_INFO("inv status = %x",status); */

    /* register the callback to be executed each time inv_imu_get_data_from_fifo extracts
     * a packet from fifo or inv_imu_get_data_from_registers read data */
    s->sensor_event_cb = sensor_event_cb;
    serif->context = 0;          /* no need */
    serif->read_reg = i2c_platform_read_inv;
    serif->write_reg = i2c_platform_write_inv;
    serif->max_read = 1024 * 32;    /* maximum number of bytes allowed per serial read */
    serif->max_write = 1024 * 32;   /* maximum number of bytes allowed per serial write */
    serif->serif_type = UI_I2C;
    /* initialize hardware */
    status |= init_hardware_from_ui(s);

    /* First Gyro data wrong after enable
     * Keep track of the time when enabling the Gyro and set a default value at init */
    s->gyro_start_time_us = UINT16_MAX;
    /* First Accel data wrong after enable
     * Keep track of the time when enabling the Accel and set a default value at init */
    s->accel_start_time_us = UINT16_MAX;
    /* Gyro power-off to power-on transition can cause ring down issue
     * This variable keeps track of timestamp when gyro is power off. Set to UINT32_MAX at init
     */
    s->gyro_power_off_tmst = UINT16_MAX;

    return status;
}

static int32_t icm42670_init(SensorDevice *dev)
{
    int ret = 0;
    uint8_t chip_id = 0;

    if (has_identify) {
        return IOT_ERR_SUCCESS;
    }

    memset(&icm_driver, 0x00, sizeof(struct inv_imu_device));
    inv_imu_sleep_us(3000);
    ret = inv_imu_get_id(dev, &chip_id);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s get id failed", __func__);
        goto error;
    }
    ret = inv_imu_init(&icm_driver, &icm_serif, imu_callback);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "status = %d\n", ret);
        /*return IOT_ERR_S_FAILURE; */
    }
    has_identify = 1;
    icm42670_sensor = &icm42670_accel_sensor;

    return IOT_ERR_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

static int32_t icm42670_io_read_data(SensorDevice *dev)
{
    int ret = 0;
    uint32_t packet_size = 0;
    inv_imu_interrupt_parameter_t it;

    memset(&it, 0, sizeof(inv_imu_interrupt_parameter_t));
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = inv_imu_get_data_from_registers(&icm_driver);
            if (ret) {
                goto error;
            }
            break;
        case SENSOR_FIFO_MODE:
            ret = inv_imu_get_status_int1(&icm_driver, &it);
            if (ret) {
                goto error;
            }
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "accel the fifo full = %d, fifo threshold = %d, step detect = %d\n", it.INV_FIFO_FULL, it.INV_FIFO_THS, it.INV_STEP_DET);
            if (it.INV_FIFO_FULL || it.INV_FIFO_THS) {
                packet_size = inv_imu_get_data_from_fifo(&icm_driver);
            }
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "read fifo packet size = %d", packet_size);
            break;
        default:
            break;
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t icm42670_range_selection(SensorDevice *dev)
{
    int ret = 0;

    if (dev->tag == TAG_ACCEL) {
        ret = inv_imu_set_accel_fsr(&icm_driver, (ACCEL_CONFIG0_FS_SEL_t)(get_icm42670_accel_sample_range(dev->info->sample_range)));
        if (ret) {
            goto error;
        }
    }

    if (dev->tag == TAG_GYRO) {
        ret = inv_imu_set_gyro_fsr(&icm_driver, (GYRO_CONFIG0_FS_SEL_t)(dev->info->sample_range));
        if (ret) {
            goto error;
        }
    }
    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t icm42670_set_odr(SensorDevice *dev)
{
    int ret = 0;
    ACCEL_CONFIG0_ODR_t accel_frequency;
    GYRO_CONFIG0_ODR_t gyro_frequency;

    switch (dev->info->odr) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            accel_frequency = ACCEL_CONFIG0_ODR_12_5_HZ;
            gyro_frequency = GYRO_CONFIG0_ODR_12_5_HZ;
            break;
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            accel_frequency = ACCEL_CONFIG0_ODR_25_HZ;
            gyro_frequency = GYRO_CONFIG0_ODR_25_HZ;
            break;
        case SENSOR_SAMPLING_FREQUENCY_35HZ:
            accel_frequency = ACCEL_CONFIG0_ODR_25_HZ;
            gyro_frequency = GYRO_CONFIG0_ODR_25_HZ;
            break;
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            accel_frequency = ACCEL_CONFIG0_ODR_50_HZ;
            gyro_frequency = GYRO_CONFIG0_ODR_50_HZ;
            break;
        default:
            accel_frequency = ACCEL_CONFIG0_ODR_50_HZ;
            gyro_frequency = GYRO_CONFIG0_ODR_50_HZ;
            break;
    }

    if (dev->tag == TAG_ACCEL) {
        ret = inv_imu_set_accel_frequency(&icm_driver, accel_frequency);
        if (ret) {
            goto error;
        }
    }

    if (dev->tag == TAG_GYRO) {
        ret = inv_imu_set_gyro_frequency(&icm_driver, gyro_frequency);
        if (ret) {
            goto error;
        }
    }
    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t icm42670_set_mode(SensorDevice *dev)
{
    int ret = 0;
    INV_IMU_FIFO_CONFIG_t fifo_config;

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            fifo_config = INV_IMU_FIFO_DISABLED;
            ret = inv_imu_configure_fifo(icm42670_sensor, &icm_driver, fifo_config, dev->info->fifo_wm);
            if (ret) {
                goto error;
            }
            break;
        case SENSOR_FIFO_MODE:
            fifo_config = INV_IMU_FIFO_ENABLED;
            ret = inv_imu_configure_fifo(icm42670_sensor, &icm_driver, fifo_config, dev->info->fifo_wm);
            if (ret) {
                goto error;
            }

            break;
        default:
            break;
    }
    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

/********************************************************************************************
* before:
* icm42670_set_power function be used for icm42670 close and open
* now:
* bacause icm42670 have hardware step counter,hardware step counter working with gsensor
*         so gsensor not disable,only close fifo int mode
********************************************************************************************/
static int32_t icm42670_set_power(SensorDevice *dev, uint8_t on)
{
    int ret = 0;

    if (on) {
        if (dev->tag == TAG_ACCEL) {
            inv_imu_sleep_us(3000);
            ret = inv_imu_enable_accel_low_power_mode(&icm_driver);
            if (ret) {
                goto error;
            }
        }

        if (dev->tag == TAG_GYRO) {
            ret = inv_imu_enable_gyro_low_noise_mode(&icm_driver);
            if (ret) {
                goto error;
            }
        }
    }
    else {
        dev->old_timestamp = 0;

        if (dev->tag == TAG_ACCEL) {
            //ret = inv_imu_disable_accel(&icm_driver);//step is always on,don't close accel sensor
            icm42670_close_accel_data_interrupt();
            if (ret) {
                goto error;
            }
        }

        if (dev->tag == TAG_GYRO) {
            ret = inv_imu_disable_gyro(&icm_driver);
            if (ret) {
                goto error;
            }
        }
    }
    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t icm42670_selftest(void)
{
    int ret = 0;
    inv_imu_selftest_parameters_t st_params;
    inv_imu_selftest_output_t st_output;

    st_params.st_control = SELFTEST_EN;
    st_params.st_num_samples = ST_CONFIG_16_SAMPLES;
    ret = inv_imu_run_selftest(&icm_driver, st_params, &st_output);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t icm42670_interrupt_src_detect(SensorDevice *dev, uint8_t *status)
{
    int ret = 0;

    (void)dev;
    ret = inv_imu_read_reg(&icm_driver, INT_STATUS, 1, status);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "inv INT_STATUS = %x", status);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t icm42670_close_accel_data_interrupt(void)
{
    int rc = 0;
    inv_imu_interrupt_parameter_t config_int = { (inv_imu_interrupt_value)0 };

    /* Disable fifo threshold, data ready and WOM interrupts INT1 */
    rc |= inv_imu_get_config_int1(&icm_driver, &config_int);
    config_int.INV_FIFO_THS = INV_IMU_DISABLE;
    config_int.INV_FIFO_FULL = INV_IMU_DISABLE;
    rc |= inv_imu_set_config_int1(&icm_driver, &config_int);

    return rc;
}

static int32_t icm42670_clear_latch(SensorDevice *dev)
{
    (void)dev;
    return 0;
}

static int32_t icm42670_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            ret = icm42670_range_selection(dev);
            break;
        case SENSOR_CTRL_SET_ODR:
            ret = icm42670_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = icm42670_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = icm42670_set_power(dev, *(uint32_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            ret = icm42670_selftest();
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = icm42670_interrupt_src_detect(dev, (uint8_t *)arg);
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            ret = icm42670_clear_latch(dev);
            break;
        case SENSOR_CTRL_ALGO_INIT:
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps icm42670_ops = {
    .init = icm42670_init,
    .io_read_data = icm42670_io_read_data,
    .control = icm42670_control,
};

const SensorHardWareInfo icm42670_hw_info = {
    .i2c_dev = G_SENSOR_I2C_INDEX,
    .slave_addr = ICM42670_IIC_ADDR,
    .pin_conf_index = 0,
    .gpio_irq_1 = G_SENSOR_GPIO_INT1,
    .gpio_irq_2 = G_SENSOR_GPIO_INT2,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 32,
    .chip_id = 0x67,
};

static SensorInfo icm42670_accel_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .senstive = 2048,//resolution 16 bit,Â±16g,senstive = 2048
    .algo_init_param = NULL, /* NULL, refer to  algo_init_for_all_sensors */
    .hardware_info = &icm42670_hw_info,
};

/*if need support more sports function, sensor odr set 35hz*/
static SensorInfo icm42670_gyro_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = GYRO_CONFIG0_FS_SEL_2000dps,
    .hardware_info = &icm42670_hw_info,
};

SensorDevice icm42670_accel_sensor = {
    .ops = &icm42670_ops,
    .name = "icm42670",
    .tag = TAG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &icm42670_accel_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_icm42670_hardware_info,
};

SensorDevice icm42670_gyro_sensor = {
    .ops = &icm42670_ops,
    .name = "icm42670",
    .tag = TAG_GYRO,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &icm42670_gyro_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
};

#endif
