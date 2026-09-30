#include "lsm6dsv_drv.h"
#include "lsm6dsv_reg.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef CONFIG_GSENSOR_USE_SPI
#include "accel_sensor_list.h"
#endif

#ifdef USE_GSENSOR_LSM6DSV

#undef LOG_TAG
#define LOG_TAG "lsm6dsv"

/* Configuration */

#define LSM6DSV_CALIBRATION_COUNT              100
#define LSM6DSV_CALIBRATION_VERIFY_COUNT       10
#define LSM6DSV_SELFTEST_SAMPLE_COUNT          5
#define LSM6DSV_SELFTEST_SETTLE_MS             100
#define LSM6DSV_DRDY_TIMEOUT_MS                500
#define LSM6DSV_BOOT_TIME_MS                   10

#define LSM6DSV_ACC_ST_MIN_MG                  50.0f
#define LSM6DSV_ACC_ST_MAX_MG                  1700.0f
#define LSM6DSV_GY_ST_MIN_MDPS                 150000.0f
#define LSM6DSV_GY_ST_MAX_MDPS                 700000.0f

#define LSM6DSV_FIFO_ENTRY_SIZE                7
#define LSM6DSV_FIFO_TAG_SHIFT                 3

#define LSM6DSV_FIFO_READ_MAX_ENTRIES          LSM6DSV_FIFO_MAX

#define LSM6DSV_FIFO_RAW_BYTES \
    (LSM6DSV_FIFO_READ_MAX_ENTRIES * LSM6DSV_FIFO_ENTRY_SIZE)
#define LSM6DSV_FIFO_RAW_BUF_SIZE \
        round_up(LSM6DSV_FIFO_RAW_BYTES, __DMA_ALIGNED_LINE_SIZE) /* DMA buffer size 大小 32字节对齐 */

#define LSM6DSV_MDPS_TO_RAD_S                  0.0000174532925199433f

/* Private types */

typedef union {
    int16_t i16bit[3];
    uint8_t u8bit[6];
} lsm6dsv_axis3bit16_t;

typedef struct {
    lsm6dsv_data_rate_t data_rate;
    lsm6dsv_fifo_xl_batch_t xl_batch;
    lsm6dsv_fifo_gy_batch_t gy_batch;
    lsm6dsv_xl_mode_t xl_mode;
    lsm6dsv_gy_mode_t gy_mode;
    uint8_t high_accuracy_odr_selector;
    uint32_t actual_millihz;
    uint64_t period_ns;
} lsm6dsv_odr_cfg_t;

typedef struct {
    bool valid;
    bool has_accel;
    bool has_gyro;
    bool accel_consumed;
    bool gyro_consumed;
    uint16_t entries;
    uint8_t raw[LSM6DSV_FIFO_RAW_BUF_SIZE]
        __attribute__((aligned(__DMA_ALIGNED_LINE_SIZE))); /* DMA buffer 起始地址 32字节对齐 */
} lsm6dsv_fifo_snapshot_t;

/* 用于记录当前的sensor的运行状态 */
typedef struct {
    bool accel_powered;
    bool gyro_powered;
    uint32_t requested_odr;
    uint64_t actual_period_ns;
} lsm6dsv_runtime_t;

/* Private state */

static stmdev_ctx_t dev_ctx;
static uint8_t lsm6dsv_has_init = 0;
static uint32_t cur_gsensor_odr = SENSOR_SAMPLING_FREQUENCY_25HZ;

static lsm6dsv_runtime_t lsm6dsv_runtime = {
    .accel_powered = false,
    .gyro_powered = false,
    .requested_odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .actual_period_ns = 40000000,
};
static lsm6dsv_fifo_snapshot_t fifo_snapshot;

static int16_t accel_offset_x;
static int16_t accel_offset_y;
static int16_t accel_offset_z;
static int16_t gyro_offset_x;
static int16_t gyro_offset_y;
static int16_t gyro_offset_z;

/* 目前硬件计步和方向识别还没有实现功能，暂时从软件上关闭使能 */
static gsensor_support_hardware_info_t lsm6dsv_hardware_info = {
    .support_hardware_step = 0,
    .support_hardware_orientation = 0,
};

/* Forward declarations */

static int32_t lsm6dsv_accel_set_range(SensorDevice *sensor);
static int32_t lsm6dsv_gyro_set_range(SensorDevice *sensor);
static int32_t lsm6dsv_fifo_reconfigure(void);
static int32_t lsm6dsv_restore_runtime_config(void);

/* Platform board api */

static void lsm6dsv_mdelay(uint32_t millisec)
{
    sensor_delay_ms(millisec);
}

static int32_t lsm6dsv_write(void *handle, uint8_t reg, const uint8_t *bufp, uint16_t len)
{
    int32_t ret;

    (void)handle;

    if ((bufp == NULL) || (len == 0)) {
        return IOT_ERR_S_FAILURE;
    }

#ifdef CONFIG_GSENSOR_USE_SPI
    ret = sensor_spi_write(gsensor_spi_info_get(), reg, bufp, len);
#else
    ret = sensor_i2c_write(lsm6dsv_accel_sensor.info->hardware_info->i2c_dev,
                           LSM6DSV_FORWARD_SLAVE_ADDR, reg,
                           (uint8_t *)bufp, len);
#endif

    return ret;
}

static int32_t lsm6dsv_read(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len)
{
    int32_t ret;

    (void)handle;

    if ((bufp == NULL) || (len == 0)) {
        return IOT_ERR_S_FAILURE;
    }

#ifdef CONFIG_GSENSOR_USE_SPI
    ret = sensor_spi_read(gsensor_spi_info_get(), reg, bufp, len);
#else
    ret = sensor_i2c_read(lsm6dsv_accel_sensor.info->hardware_info->i2c_dev,
                          LSM6DSV_FORWARD_SLAVE_ADDR, reg, bufp, len);
#endif

    return ret;
}

gsensor_support_hardware_info_t *get_lsm6dsv_hardware_info(void)
{
    return &lsm6dsv_hardware_info;
}

stmdev_ctx_t *get_lsm6dsv_stmdev_ctx(void)
{
    return &dev_ctx;
}

uint8_t get_lsm6dsv_has_inited(void)
{
    return lsm6dsv_has_init;
}

uint16_t get_lsm6dsv_accel_sample_range(SensorDevice *dev)
{
    uint16_t sample_range = LSM6DSV_16g;

    if (!dev) {
        return sample_range;
    }

    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            sample_range = LSM6DSV_2g;
            break;
        case SAMPLE_RANGE_8G:
            sample_range = LSM6DSV_4g;
            break;
        case SAMPLE_RANGE_16G:
            sample_range = LSM6DSV_8g;
            break;
        case SAMPLE_RANGE_32G:
            sample_range = LSM6DSV_16g;
            break;
        default:
            break;
    }

    return sample_range;
}

static float lsm6dsv_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static int16_t lsm6dsv_saturate_i16(int32_t value)
{
    if (value > INT16_MAX) {
        return INT16_MAX;
    }

    if (value < INT16_MIN) {
        return INT16_MIN;
    }

    return (int16_t)value;
}

static int16_t lsm6dsv_get_le16(const uint8_t *data)
{
    uint16_t value;

    value = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    return (int16_t)value;
}

static void lsm6dsv_fifo_snapshot_reset(void)
{
    fifo_snapshot.valid = false;
    fifo_snapshot.has_accel = false;
    fifo_snapshot.has_gyro = false;
    fifo_snapshot.accel_consumed = false;
    fifo_snapshot.gyro_consumed = false;
    fifo_snapshot.entries = 0;
}

static void lsm6dsv_fifo_snapshot_try_release(void)
{
    bool accel_done;
    bool gyro_done;

    if (!fifo_snapshot.valid) {
        return;
    }

    accel_done = !fifo_snapshot.has_accel || fifo_snapshot.accel_consumed;
    gyro_done = !fifo_snapshot.has_gyro || fifo_snapshot.gyro_consumed;

    if (accel_done && gyro_done) {
        lsm6dsv_fifo_snapshot_reset();
    }
}

static int32_t lsm6dsv_get_odr_cfg(uint32_t requested_odr, lsm6dsv_odr_cfg_t *cfg)
{
    if (cfg == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    memset(cfg, 0, sizeof(*cfg));

    /*
     * LSM6DSV has a global high-accuracy ODR selector shared by XL/GY.  Therefore this
     * adapter deliberately keeps accelerometer and gyro at one common ODR,
     *
     * For 10/25/35/50/100/200 Hz requests, the closest LSM6DSV high-accuracy
     * ODR is selected.  FIFO BDR codes are then aligned by the device to the
     * active high-accuracy ODR (or an integer sub-multiple of it).
     */
    switch (requested_odr) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            cfg->data_rate = LSM6DSV_ODR_HA02_AT_12Hz5;
            cfg->xl_batch = LSM6DSV_XL_BATCHED_AT_15Hz;
            cfg->gy_batch = LSM6DSV_GY_BATCHED_AT_15Hz;
            cfg->xl_mode = LSM6DSV_XL_HIGH_ACCURACY_ODR_MD;
            cfg->gy_mode = LSM6DSV_GY_HIGH_ACCURACY_ODR_MD;
            cfg->high_accuracy_odr_selector = 2;
            cfg->actual_millihz = 12500;
            cfg->period_ns = 80000000;
            break;

        case SENSOR_SAMPLING_FREQUENCY_15HZ:
            cfg->data_rate = LSM6DSV_ODR_AT_15Hz;
            cfg->xl_batch = LSM6DSV_XL_BATCHED_AT_15Hz;
            cfg->gy_batch = LSM6DSV_GY_BATCHED_AT_15Hz;
            cfg->xl_mode = LSM6DSV_XL_HIGH_PERFORMANCE_MD;
            cfg->gy_mode = LSM6DSV_GY_HIGH_PERFORMANCE_MD;
            cfg->high_accuracy_odr_selector = 0;
            cfg->actual_millihz = 15000;
            cfg->period_ns = 66666667;
            break;

        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            cfg->data_rate = LSM6DSV_ODR_HA02_AT_25Hz;
            cfg->xl_batch = LSM6DSV_XL_BATCHED_AT_30Hz;
            cfg->gy_batch = LSM6DSV_GY_BATCHED_AT_30Hz;
            cfg->xl_mode = LSM6DSV_XL_HIGH_ACCURACY_ODR_MD;
            cfg->gy_mode = LSM6DSV_GY_HIGH_ACCURACY_ODR_MD;
            cfg->high_accuracy_odr_selector = 2;
            cfg->actual_millihz = 25000;
            cfg->period_ns = 40000000;
            break;

        case SENSOR_SAMPLING_FREQUENCY_35HZ:
            cfg->data_rate = LSM6DSV_ODR_HA01_AT_31Hz25;
            cfg->xl_batch = LSM6DSV_XL_BATCHED_AT_30Hz;
            cfg->gy_batch = LSM6DSV_GY_BATCHED_AT_30Hz;
            cfg->xl_mode = LSM6DSV_XL_HIGH_ACCURACY_ODR_MD;
            cfg->gy_mode = LSM6DSV_GY_HIGH_ACCURACY_ODR_MD;
            cfg->high_accuracy_odr_selector = 1;
            cfg->actual_millihz = 31250;
            cfg->period_ns = 32000000;
            break;

        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            cfg->data_rate = LSM6DSV_ODR_HA02_AT_50Hz;
            cfg->xl_batch = LSM6DSV_XL_BATCHED_AT_60Hz;
            cfg->gy_batch = LSM6DSV_GY_BATCHED_AT_60Hz;
            cfg->xl_mode = LSM6DSV_XL_HIGH_ACCURACY_ODR_MD;
            cfg->gy_mode = LSM6DSV_GY_HIGH_ACCURACY_ODR_MD;
            cfg->high_accuracy_odr_selector = 2;
            cfg->actual_millihz = 50000;
            cfg->period_ns = 20000000;
            break;

        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            cfg->data_rate = LSM6DSV_ODR_HA02_AT_100Hz;
            cfg->xl_batch = LSM6DSV_XL_BATCHED_AT_120Hz;
            cfg->gy_batch = LSM6DSV_GY_BATCHED_AT_120Hz;
            cfg->xl_mode = LSM6DSV_XL_HIGH_ACCURACY_ODR_MD;
            cfg->gy_mode = LSM6DSV_GY_HIGH_ACCURACY_ODR_MD;
            cfg->high_accuracy_odr_selector = 2;
            cfg->actual_millihz = 100000;
            cfg->period_ns = 10000000;
            break;

        case SENSOR_SAMPLING_FREQUENCY_200HZ:
            cfg->data_rate = LSM6DSV_ODR_HA02_AT_200Hz;
            cfg->xl_batch = LSM6DSV_XL_BATCHED_AT_240Hz;
            cfg->gy_batch = LSM6DSV_GY_BATCHED_AT_240Hz;
            cfg->xl_mode = LSM6DSV_XL_HIGH_ACCURACY_ODR_MD;
            cfg->gy_mode = LSM6DSV_GY_HIGH_ACCURACY_ODR_MD;
            cfg->high_accuracy_odr_selector = 2;
            cfg->actual_millihz = 200000;
            cfg->period_ns = 5000000;
            break;

        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "unsupported lsm6dsv odr %u\n", (unsigned int)requested_odr);
            return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_set_high_accuracy_odr_selector(uint8_t selector)
{
    lsm6dsv_haodr_cfg_t reg = {0};
    int32_t ret;

    ret = lsm6dsv_read_reg(&dev_ctx, LSM6DSV_HAODR_CFG, (uint8_t *)&reg, 1);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    reg.haodr_sel = selector & 0x03;
    ret = lsm6dsv_write_reg(&dev_ctx, LSM6DSV_HAODR_CFG, (uint8_t *)&reg, 1);

    return (ret == 0) ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;
}

static int32_t lsm6dsv_apply_shared_odr(void)
{
    lsm6dsv_odr_cfg_t cfg;
    int32_t ret;

    ret = lsm6dsv_get_odr_cfg(lsm6dsv_runtime.requested_odr, &cfg);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = lsm6dsv_set_high_accuracy_odr_selector(cfg.high_accuracy_odr_selector);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    if (lsm6dsv_runtime.accel_powered) {
        ret = lsm6dsv_xl_mode_set(&dev_ctx, cfg.xl_mode);
        if (ret == 0) {
            ret = lsm6dsv_xl_data_rate_set(&dev_ctx, cfg.data_rate);
        }
    } else {
        ret = lsm6dsv_xl_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF);
    }

    if (ret != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsv apply accel odr failed %d\n", ret);
        return IOT_ERR_S_FAILURE;
    }

    if (lsm6dsv_runtime.gyro_powered) {
        ret = lsm6dsv_gy_mode_set(&dev_ctx, cfg.gy_mode);
        if (ret == 0) {
            ret = lsm6dsv_gy_data_rate_set(&dev_ctx, cfg.data_rate);
        }
    } else {
        ret = lsm6dsv_gy_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF);
    }

    if (ret != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsv apply gyro odr failed %d\n", ret);
        return IOT_ERR_S_FAILURE;
    }

    lsm6dsv_runtime.actual_period_ns = cfg.period_ns;

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_fifo_pause(void)
{
    int32_t ret;

    lsm6dsv_fifo_snapshot_reset();
    ret = lsm6dsv_fifo_mode_set(&dev_ctx, LSM6DSV_BYPASS_MODE);
    return (ret == 0) ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;
}

static int32_t lsm6dsv_fifo_reconfigure(void)
{
    lsm6dsv_odr_cfg_t cfg;
    lsm6dsv_pin_int_route_t int1_route;
    uint32_t watermark = 0;
    bool accel_fifo;
    bool gyro_fifo;
    bool irq_enable;
    int32_t ret;

    accel_fifo = lsm6dsv_runtime.accel_powered &&
                 ((lsm6dsv_accel_sensor.info->work_mode == SENSOR_FIFO_MODE) ||
                  (lsm6dsv_accel_sensor.info->work_mode == SENSOR_FIFO_POLLING) ||
                  (lsm6dsv_accel_sensor.info->work_mode ==
                   SENSOR_FIFO_INT_AND_POLLING_MODE));
    gyro_fifo = lsm6dsv_runtime.gyro_powered &&
                ((lsm6dsv_gyro_sensor.info->work_mode == SENSOR_FIFO_MODE) ||
                 (lsm6dsv_gyro_sensor.info->work_mode == SENSOR_FIFO_POLLING) ||
                 (lsm6dsv_gyro_sensor.info->work_mode ==
                  SENSOR_FIFO_INT_AND_POLLING_MODE));

    /* FIFO uses the interrupt path by default.  Even when a FIFO polling
     * mode is selected by the framework, keep FIFO watermark/full/overrun
     * interrupt routing enabled.
     */
    irq_enable = accel_fifo || gyro_fifo;

    ret = lsm6dsv_get_odr_cfg(lsm6dsv_runtime.requested_odr, &cfg);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /* Enter bypass before changing BDR/watermark.  This also discards stale
     * samples produced with an old ODR/range, preventing mixed-rate frames.
     */
    ret = lsm6dsv_fifo_mode_set(&dev_ctx, LSM6DSV_BYPASS_MODE);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }
    lsm6dsv_fifo_snapshot_reset();

    ret = lsm6dsv_fifo_xl_batch_set(&dev_ctx,
                                    accel_fifo ? cfg.xl_batch :
                                    LSM6DSV_XL_NOT_BATCHED);
    if (ret == 0) {
        ret = lsm6dsv_fifo_gy_batch_set(&dev_ctx,
                                        gyro_fifo ? cfg.gy_batch :
                                        LSM6DSV_GY_NOT_BATCHED);
    }
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (accel_fifo) {
        watermark += lsm6dsv_accel_sensor.info->fifo_wm;
    }
    if (gyro_fifo) {
        watermark += lsm6dsv_gyro_sensor.info->fifo_wm;
    }

    memset(&int1_route, 0, sizeof(int1_route));
    ret = lsm6dsv_pin_int1_route_get(&dev_ctx, &int1_route);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    int1_route.fifo_th = irq_enable ? 1 : 0;
    int1_route.fifo_full = irq_enable ? 1 : 0;
    int1_route.fifo_ovr = irq_enable ? 1 : 0;

    ret = lsm6dsv_pin_int1_route_set(&dev_ctx, &int1_route);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (!accel_fifo && !gyro_fifo) {
        return IOT_ERR_S_SUCCESS;
    }

    if ((watermark == 0) || (watermark > LSM6DSV_FIFO_MAX)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"invalid lsm6dsv fifo watermark %u\n", (unsigned int)watermark);
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_fifo_watermark_set(&dev_ctx, (uint8_t)watermark);
    if (ret == 0) {
        /* FIFO mode stops instead of overwriting old samples at full. */
        ret = lsm6dsv_fifo_mode_set(&dev_ctx, LSM6DSV_FIFO_MODE);
    }

    return (ret == 0) ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;
}

static int32_t lsm6dsv_fifo_flush_and_restore(void)
{
    int32_t ret;

    ret = lsm6dsv_fifo_mode_set(&dev_ctx, LSM6DSV_BYPASS_MODE);
    lsm6dsv_fifo_snapshot_reset();
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_delay_ms(1);
    return lsm6dsv_fifo_reconfigure();
}

/* Range and conversion helpers */

static int32_t lsm6dsv_accel_range_to_fs(const SensorDevice *sensor,
                                         lsm6dsv_xl_full_scale_t *fs,
                                         uint32_t *sensitivity)
{
    if ((sensor == NULL) || (sensor->info == NULL) ||
        (fs == NULL) || (sensitivity == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    switch (sensor->info->sample_range) {
        case SAMPLE_RANGE_4G:
            *fs = LSM6DSV_2g;
            *sensitivity = 16384;
            break;
        case SAMPLE_RANGE_8G:
            *fs = LSM6DSV_4g;
            *sensitivity = 8192;
            break;
        case SAMPLE_RANGE_16G:
            *fs = LSM6DSV_8g;
            *sensitivity = 4096;
            break;
        case SAMPLE_RANGE_32G:
            *fs = LSM6DSV_16g;
            *sensitivity = 2048;
            break;
        default:
            return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_accel_set_range(SensorDevice *sensor)
{
    lsm6dsv_xl_full_scale_t fs;
    uint32_t sensitivity;
    int32_t ret;

    ret = lsm6dsv_accel_range_to_fs(sensor, &fs, &sensitivity);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = lsm6dsv_xl_full_scale_set(&dev_ctx, fs);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    sensor->info->senstive = sensitivity;
    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_gyro_get_fs(const SensorDevice *sensor,
                                   lsm6dsv_gy_full_scale_t *fs)
{
    uint16_t value;

    if ((sensor == NULL) || (sensor->info == NULL) || (fs == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    value = sensor->info->sample_range;
    switch (value) {
        case LSM6DSV_125dps:
        case LSM6DSV_250dps:
        case LSM6DSV_500dps:
        case LSM6DSV_1000dps:
        case LSM6DSV_2000dps:
        case LSM6DSV_4000dps:
            *fs = (lsm6dsv_gy_full_scale_t)value;
            return IOT_ERR_S_SUCCESS;
        default:
            return IOT_ERR_S_FAILURE;
    }
}

static int32_t lsm6dsv_gyro_set_range(SensorDevice *sensor)
{
    lsm6dsv_gy_full_scale_t fs;
    int32_t ret;

    ret = lsm6dsv_gyro_get_fs(sensor, &fs);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = lsm6dsv_gy_full_scale_set(&dev_ctx, fs);
    return (ret == 0) ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;
}

static float lsm6dsv_gyro_raw_to_rad_s(const SensorDevice *sensor,
                                       int16_t raw)
{
    lsm6dsv_gy_full_scale_t fs;
    float mdps;

    if (lsm6dsv_gyro_get_fs(sensor, &fs) != IOT_ERR_S_SUCCESS) {
        fs = LSM6DSV_2000dps;
    }

    switch (fs) {
        case LSM6DSV_125dps:
            mdps = lsm6dsv_from_fs125_to_mdps(raw);
            break;
        case LSM6DSV_250dps:
            mdps = lsm6dsv_from_fs250_to_mdps(raw);
            break;
        case LSM6DSV_500dps:
            mdps = lsm6dsv_from_fs500_to_mdps(raw);
            break;
        case LSM6DSV_1000dps:
            mdps = lsm6dsv_from_fs1000_to_mdps(raw);
            break;
        case LSM6DSV_4000dps:
            mdps = lsm6dsv_from_fs4000_to_mdps(raw);
            break;
        case LSM6DSV_2000dps:
        default:
            mdps = lsm6dsv_from_fs2000_to_mdps(raw);
            break;
    }

    return mdps * LSM6DSV_MDPS_TO_RAD_S;
}

/* FIFO snapshot handling */

static int32_t lsm6dsv_fifo_snapshot_fill(void)
{
    lsm6dsv_fifo_status_t status = {0};
    uint16_t i;
    uint16_t entries;
    uint32_t bytes;
    uint8_t tag;
    int32_t ret;

    if (fifo_snapshot.valid) {
        return IOT_ERR_S_SUCCESS;
    }

    ret = lsm6dsv_fifo_status_get(&dev_ctx, &status);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (status.fifo_ovr != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsv fifo overrun, level=%u\n", (unsigned int)status.fifo_level);
        (void)lsm6dsv_fifo_flush_and_restore();
        return IOT_ERR_S_FAILURE;
    }

    if (status.fifo_level == 0) {
        return IOT_ERR_S_SUCCESS;
    }

    if (status.fifo_level > LSM6DSV_FIFO_READ_MAX_ENTRIES) {
        /* Never truncate a snapshot because that would make timestamps and
         * paired ACC/GY consumption ambiguous.  Fail closed and flush.
         */
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "lsm6dsv fifo level unsafe %u > %u\n",
                         (unsigned int)status.fifo_level,
                         (unsigned int)LSM6DSV_FIFO_READ_MAX_ENTRIES);
        (void)lsm6dsv_fifo_flush_and_restore();
        return IOT_ERR_S_FAILURE;
    }

    entries = status.fifo_level;
    bytes = (uint32_t)entries * LSM6DSV_FIFO_ENTRY_SIZE;

    ret = lsm6dsv_read_reg(&dev_ctx, LSM6DSV_FIFO_DATA_OUT_TAG, fifo_snapshot.raw, (uint16_t)bytes);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    fifo_snapshot.entries = entries;
    fifo_snapshot.has_accel = false;
    fifo_snapshot.has_gyro = false;

    for (i = 0; i < entries; i++) {
        tag = fifo_snapshot.raw[(uint32_t)i * LSM6DSV_FIFO_ENTRY_SIZE] >> LSM6DSV_FIFO_TAG_SHIFT;

        if (tag == (uint8_t)LSM6DSV_XL_NC_TAG) {
            fifo_snapshot.has_accel = true;
        } else if (tag == (uint8_t)LSM6DSV_GY_NC_TAG) {
            fifo_snapshot.has_gyro = true;
        }
    }

    fifo_snapshot.accel_consumed = !fifo_snapshot.has_accel || !lsm6dsv_runtime.accel_powered;
    fifo_snapshot.gyro_consumed = !fifo_snapshot.has_gyro || !lsm6dsv_runtime.gyro_powered;
    fifo_snapshot.valid = true;

    lsm6dsv_fifo_snapshot_try_release();
    return IOT_ERR_S_SUCCESS;
}

static uint16_t lsm6dsv_fifo_snapshot_count(uint8_t wanted_tag)
{
    uint16_t i;
    uint16_t count = 0;
    uint8_t tag;

    for (i = 0; i < fifo_snapshot.entries; i++) {
        tag = fifo_snapshot.raw[(uint32_t)i * LSM6DSV_FIFO_ENTRY_SIZE] >> LSM6DSV_FIFO_TAG_SHIFT;
        if (tag == wanted_tag) {
            count++;
        }
    }

    return count;
}

static uint64_t lsm6dsv_get_first_timestamp(SensorDevice *dev, uint16_t sample_count)
{
    uint64_t period;
    uint64_t span;

    if ((dev == NULL) || (sample_count == 0)) {
        return 0;
    }

    update_sensor_dev_interval_time(dev, sample_count);
    period = dev->interval_time;
    if (period == 0) {
        period = lsm6dsv_runtime.actual_period_ns;
        dev->interval_time = period;
    }

    if (dev->new_timestamp == 0) {
        if (dev->old_timestamp != 0) {
            return dev->old_timestamp + period;
        }
        return 0;
    }

    span = (uint64_t)(sample_count - 1) * period;
    return (dev->new_timestamp >= span) ? (dev->new_timestamp - span) : 0;
}

#ifdef A_G_DATA_ALTERNATING_INPUT
static int32_t lsm6dsv_fifo_extract_accel_gyro(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst;
    lsm6dsv_axis3bit16_t adjusted;
    uint16_t accel_count;
    uint16_t gyro_count;
    uint16_t timestamp_count;
    uint16_t i;
    uint16_t out = 0;
    uint8_t *entry;
    uint8_t tag;
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    uint64_t first_timestamp;
    uint64_t accel_timestamp;
    uint64_t gyro_timestamp;
    uint64_t sample_timestamp;
    uint64_t last_timestamp = 0;
    uint64_t period;

    if ((dev == NULL) || (dev->data_buf == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;

    if (!fifo_snapshot.valid) {
        return IOT_ERR_S_SUCCESS;
    }

    accel_count = lsm6dsv_fifo_snapshot_count((uint8_t)LSM6DSV_XL_NC_TAG);
    gyro_count = lsm6dsv_fifo_snapshot_count((uint8_t)LSM6DSV_GY_NC_TAG);

    if ((accel_count == 0) && (gyro_count == 0)) {
        fifo_snapshot.accel_consumed = true;
        fifo_snapshot.gyro_consumed = true;
        lsm6dsv_fifo_snapshot_try_release();
        return IOT_ERR_S_SUCCESS;
    }

    timestamp_count = (accel_count > gyro_count) ? accel_count : gyro_count;
    first_timestamp = lsm6dsv_get_first_timestamp(dev, timestamp_count);
    period = (dev->interval_time != 0) ? dev->interval_time : lsm6dsv_runtime.actual_period_ns;
    accel_timestamp = first_timestamp;
    gyro_timestamp = first_timestamp;
    dst = (struct sensor_dat_point_t *)dev->data_buf;

    for (i = 0; i < fifo_snapshot.entries; i++) {
        entry = &fifo_snapshot.raw[(uint32_t)i * LSM6DSV_FIFO_ENTRY_SIZE];
        tag = entry[0] >> LSM6DSV_FIFO_TAG_SHIFT;

        if ((tag != (uint8_t)LSM6DSV_XL_NC_TAG) && (tag != (uint8_t)LSM6DSV_GY_NC_TAG)) {
            continue;
        }

        raw_x = lsm6dsv_get_le16(&entry[1]);
        raw_y = lsm6dsv_get_le16(&entry[3]);
        raw_z = lsm6dsv_get_le16(&entry[5]);

        if (tag == (uint8_t)LSM6DSV_XL_NC_TAG) {
            gsensor_adjust_axis_direction(TAG_ACCEL, (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_x - accel_offset_x),
                                                    (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_y - accel_offset_y),
                                                    (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_z - accel_offset_z),
                                                    &adjusted.i16bit[0], &adjusted.i16bit[1],
                                                    &adjusted.i16bit[2]);

            sample_timestamp = accel_timestamp;
            dst[out].timestamp = sample_timestamp;
            dst[out].axis = TripleAxisSensorEvent;
            dst[out].x = (float)adjusted.i16bit[0];
            dst[out].y = (float)adjusted.i16bit[1];
            dst[out].z = (float)adjusted.i16bit[2];
            accel_timestamp += period;
        } else {
            gsensor_adjust_axis_direction(TAG_GYRO, (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_x - gyro_offset_x),
                                                    (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_y - gyro_offset_y),
                                                    (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_z - gyro_offset_z),
                                                    &adjusted.i16bit[0], &adjusted.i16bit[1],
                                                    &adjusted.i16bit[2]);

            sample_timestamp = gyro_timestamp;
            dst[out].timestamp = sample_timestamp;
            dst[out].axis = TripleAxisGyroscope;
            dst[out].x = lsm6dsv_gyro_raw_to_rad_s(&lsm6dsv_gyro_sensor, adjusted.i16bit[0]);
            dst[out].y = lsm6dsv_gyro_raw_to_rad_s(&lsm6dsv_gyro_sensor, adjusted.i16bit[1]);
            dst[out].z = lsm6dsv_gyro_raw_to_rad_s(&lsm6dsv_gyro_sensor, adjusted.i16bit[2]);
            gyro_timestamp += period;
        }

        if ((out == 0) || (sample_timestamp > last_timestamp)) {
            last_timestamp = sample_timestamp;
        }
        out++;
    }

    dev->data_len = out;
    if (out != 0) {
        dev->old_timestamp = last_timestamp;
    }

    fifo_snapshot.accel_consumed = true;
    fifo_snapshot.gyro_consumed = true;
    lsm6dsv_fifo_snapshot_try_release();

    return IOT_ERR_S_SUCCESS;
}
#endif

static int32_t lsm6dsv_fifo_extract_accel(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst;
    lsm6dsv_axis3bit16_t adjusted;
    uint16_t sample_count;
    uint16_t i;
    uint16_t out = 0;
    uint8_t *entry;
    uint8_t tag;
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    uint64_t timestamp;
    uint64_t period;

    if ((dev == NULL) || (dev->data_buf == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;

    if (!fifo_snapshot.valid || fifo_snapshot.accel_consumed) {
        return IOT_ERR_S_SUCCESS;
    }

    sample_count = lsm6dsv_fifo_snapshot_count((uint8_t)LSM6DSV_XL_NC_TAG);
    if (sample_count == 0) {
        fifo_snapshot.accel_consumed = true;
        lsm6dsv_fifo_snapshot_try_release();
        return IOT_ERR_S_SUCCESS;
    }

    timestamp = lsm6dsv_get_first_timestamp(dev, sample_count);
    period = (dev->interval_time != 0) ? dev->interval_time : lsm6dsv_runtime.actual_period_ns;
    dst = (struct sensor_dat_point_t *)dev->data_buf;

    for (i = 0; i < fifo_snapshot.entries; i++) {
        entry = &fifo_snapshot.raw[(uint32_t)i * LSM6DSV_FIFO_ENTRY_SIZE];
        tag = entry[0] >> LSM6DSV_FIFO_TAG_SHIFT;
        if (tag != (uint8_t)LSM6DSV_XL_NC_TAG) {
            continue;
        }

        raw_x = lsm6dsv_get_le16(&entry[1]);
        raw_y = lsm6dsv_get_le16(&entry[3]);
        raw_z = lsm6dsv_get_le16(&entry[5]);

        gsensor_adjust_axis_direction(
            TAG_ACCEL,
            (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_x - accel_offset_x),
            (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_y - accel_offset_y),
            (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_z - accel_offset_z),
            &adjusted.i16bit[0], &adjusted.i16bit[1], &adjusted.i16bit[2]);

        dst[out].timestamp = timestamp;
        dst[out].axis = TripleAxisSensorEvent;
        dst[out].x = (float)adjusted.i16bit[0];
        dst[out].y = (float)adjusted.i16bit[1];
        dst[out].z = (float)adjusted.i16bit[2];
        out++;
        timestamp += period;
    }

    dev->data_len = out;
    if (out != 0) {
        dev->old_timestamp = timestamp - period;
    }

    fifo_snapshot.accel_consumed = true;
    lsm6dsv_fifo_snapshot_try_release();

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_fifo_extract_gyro(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst;
    lsm6dsv_axis3bit16_t adjusted;
    uint16_t sample_count;
    uint16_t i;
    uint16_t out = 0;
    uint8_t *entry;
    uint8_t tag;
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    uint64_t timestamp;
    uint64_t period;

    if ((dev == NULL) || (dev->data_buf == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;

    if (!fifo_snapshot.valid || fifo_snapshot.gyro_consumed) {
        return IOT_ERR_S_SUCCESS;
    }

    sample_count = lsm6dsv_fifo_snapshot_count(
        (uint8_t)LSM6DSV_GY_NC_TAG);
    if (sample_count == 0) {
        fifo_snapshot.gyro_consumed = true;
        lsm6dsv_fifo_snapshot_try_release();
        return IOT_ERR_S_SUCCESS;
    }

    timestamp = lsm6dsv_get_first_timestamp(dev, sample_count);
    period = (dev->interval_time != 0) ? dev->interval_time : lsm6dsv_runtime.actual_period_ns;
    dst = (struct sensor_dat_point_t *)dev->data_buf;

    for (i = 0; i < fifo_snapshot.entries; i++) {
        entry = &fifo_snapshot.raw[(uint32_t)i * LSM6DSV_FIFO_ENTRY_SIZE];
        tag = entry[0] >> LSM6DSV_FIFO_TAG_SHIFT;
        if (tag != (uint8_t)LSM6DSV_GY_NC_TAG) {
            continue;
        }

        raw_x = lsm6dsv_get_le16(&entry[1]);
        raw_y = lsm6dsv_get_le16(&entry[3]);
        raw_z = lsm6dsv_get_le16(&entry[5]);

        gsensor_adjust_axis_direction(
            TAG_GYRO,
            (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_x - gyro_offset_x),
            (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_y - gyro_offset_y),
            (uint16_t)lsm6dsv_saturate_i16((int32_t)raw_z - gyro_offset_z),
            &adjusted.i16bit[0], &adjusted.i16bit[1], &adjusted.i16bit[2]);

        dst[out].timestamp = timestamp;
        dst[out].axis = TripleAxisGyroscope;
        dst[out].x = lsm6dsv_gyro_raw_to_rad_s(dev, adjusted.i16bit[0]);
        dst[out].y = lsm6dsv_gyro_raw_to_rad_s(dev, adjusted.i16bit[1]);
        dst[out].z = lsm6dsv_gyro_raw_to_rad_s(dev, adjusted.i16bit[2]);
        out++;
        timestamp += period;
    }

    dev->data_len = out;
    if (out != 0) {
        dev->old_timestamp = timestamp - period;
    }

    fifo_snapshot.gyro_consumed = true;
    lsm6dsv_fifo_snapshot_try_release();

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_fifo_read_for_sensor(SensorDevice *dev, bool accel)
{
    int32_t ret;

    ret = lsm6dsv_fifo_snapshot_fill();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    if (!fifo_snapshot.valid) {
        if (dev != NULL) {
            dev->data_len = 0;
        }
        return IOT_ERR_S_SUCCESS;
    }

#ifdef A_G_DATA_ALTERNATING_INPUT
    if (accel) {
        return lsm6dsv_fifo_extract_accel_gyro(dev);
    }
#endif

    return accel ? lsm6dsv_fifo_extract_accel(dev) :
                   lsm6dsv_fifo_extract_gyro(dev);
}

/* Polling reads */

static int32_t lsm6dsv_accel_poll_read(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst;
    lsm6dsv_axis3bit16_t adjusted;
    int16_t raw[3] = {0};
    int32_t ret;

    if ((dev == NULL) || (dev->data_buf == NULL) ||
        !lsm6dsv_runtime.accel_powered) {
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_acceleration_raw_get(&dev_ctx, raw);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    gsensor_adjust_axis_direction(
        TAG_ACCEL,
        (uint16_t)lsm6dsv_saturate_i16((int32_t)raw[0] - accel_offset_x),
        (uint16_t)lsm6dsv_saturate_i16((int32_t)raw[1] - accel_offset_y),
        (uint16_t)lsm6dsv_saturate_i16((int32_t)raw[2] - accel_offset_z),
        &adjusted.i16bit[0], &adjusted.i16bit[1], &adjusted.i16bit[2]);

    dst = (struct sensor_dat_point_t *)dev->data_buf;
    dst[0].timestamp = dev->new_timestamp;
    dst[0].axis = TripleAxisSensorEvent;
    dst[0].x = (float)adjusted.i16bit[0];
    dst[0].y = (float)adjusted.i16bit[1];
    dst[0].z = (float)adjusted.i16bit[2];
    dev->data_len = 1;
    dev->old_timestamp = dst[0].timestamp;

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_gyro_poll_read(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst;
    lsm6dsv_axis3bit16_t adjusted;
    int16_t raw[3] = {0};
    int32_t ret;

    if ((dev == NULL) || (dev->data_buf == NULL) ||
        !lsm6dsv_runtime.gyro_powered) {
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_angular_rate_raw_get(&dev_ctx, raw);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    gsensor_adjust_axis_direction(
        TAG_GYRO,
        (uint16_t)lsm6dsv_saturate_i16((int32_t)raw[0] - gyro_offset_x),
        (uint16_t)lsm6dsv_saturate_i16((int32_t)raw[1] - gyro_offset_y),
        (uint16_t)lsm6dsv_saturate_i16((int32_t)raw[2] - gyro_offset_z),
        &adjusted.i16bit[0], &adjusted.i16bit[1], &adjusted.i16bit[2]);

    dst = (struct sensor_dat_point_t *)dev->data_buf;
    dst[0].timestamp = dev->new_timestamp;
    dst[0].axis = TripleAxisGyroscope;
    dst[0].x = lsm6dsv_gyro_raw_to_rad_s(dev, adjusted.i16bit[0]);
    dst[0].y = lsm6dsv_gyro_raw_to_rad_s(dev, adjusted.i16bit[1]);
    dst[0].z = lsm6dsv_gyro_raw_to_rad_s(dev, adjusted.i16bit[2]);
    dev->data_len = 1;
    dev->old_timestamp = dst[0].timestamp;

    return IOT_ERR_S_SUCCESS;
}

/* Power / mode / ODR */

static int32_t lsm6dsv_accel_set_power(SensorDevice *dev, uint8_t on)
{
    bool old_powered;
    uint64_t old_timestamp;
    int32_t ret;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    old_powered = lsm6dsv_runtime.accel_powered;
    old_timestamp = dev->old_timestamp;

    ret = lsm6dsv_fifo_pause();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    lsm6dsv_runtime.accel_powered = (on != 0);
    if (!lsm6dsv_runtime.accel_powered) {
        dev->old_timestamp = 0;
    }

    ret = lsm6dsv_apply_shared_odr();
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_fifo_reconfigure();
    }

    /* 打开失败，恢复accel旧状态 */
    if (ret != IOT_ERR_S_SUCCESS) {
        lsm6dsv_runtime.accel_powered = old_powered;
        dev->old_timestamp = old_timestamp;
        (void)lsm6dsv_apply_shared_odr();
        (void)lsm6dsv_fifo_reconfigure();
    }

    return ret;
}

static int32_t lsm6dsv_gyro_set_power(SensorDevice *dev, uint8_t on)
{
    bool old_powered;
    uint64_t old_timestamp;
    int32_t ret;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    old_powered = lsm6dsv_runtime.gyro_powered;
    old_timestamp = dev->old_timestamp;

    ret = lsm6dsv_fifo_pause();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    lsm6dsv_runtime.gyro_powered = (on != 0);
    if (!lsm6dsv_runtime.gyro_powered) {
        dev->old_timestamp = 0;
    }

    ret = lsm6dsv_apply_shared_odr();
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_fifo_reconfigure();
    }

    /* 打开失败，恢复gyro旧状态 */
    if (ret != IOT_ERR_S_SUCCESS) {
        lsm6dsv_runtime.gyro_powered = old_powered;
        dev->old_timestamp = old_timestamp;
        (void)lsm6dsv_apply_shared_odr();
        (void)lsm6dsv_fifo_reconfigure();
    }

    return ret;
}

static int32_t lsm6dsv_set_polling_mode(SensorDevice *sensor)
{
    (void)sensor;

    return lsm6dsv_fifo_reconfigure();
}

static int32_t lsm6dsv_accel_set_fifo_mode(SensorDevice *sensor)
{
    (void)sensor;

    return lsm6dsv_fifo_reconfigure();
}

static int32_t lsm6dsv_accel_set_mode(SensorDevice *sensor)
{
    int ret = 0;

    if (!sensor || !sensor->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (sensor->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = lsm6dsv_set_polling_mode(sensor);
            break;
        case SENSOR_FIFO_MODE:
        case SENSOR_FIFO_POLLING:
        case SENSOR_FIFO_INT_AND_POLLING_MODE:
            ret = lsm6dsv_accel_set_fifo_mode(sensor);
            break;
        case SENSOR_ANYMOTION_INT:
            break;
        default:
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsv accel set mode error\n");
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_gyro_set_fifo_mode(SensorDevice *sensor)
{
    (void)sensor;

    return lsm6dsv_fifo_reconfigure();
}

static int32_t lsm6dsv_gyro_set_mode(SensorDevice *sensor)
{
    int ret = 0;

    if (!sensor || !sensor->info) {
        return IOT_ERR_S_FAILURE;
    }

    switch (sensor->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = lsm6dsv_set_polling_mode(sensor);
            break;
        case SENSOR_FIFO_MODE:
        case SENSOR_FIFO_POLLING:
        case SENSOR_FIFO_INT_AND_POLLING_MODE:
            ret = lsm6dsv_gyro_set_fifo_mode(sensor);
            break;
        case SENSOR_ANYMOTION_INT:
            break;
        default:
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsv gyro set mode error\n");
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_set_shared_odr(SensorDevice *sensor)
{
    lsm6dsv_odr_cfg_t cfg;
    uint32_t old_requested_odr;
    uint32_t old_accel_odr;
    uint32_t old_gyro_odr;
    int32_t ret;

    if ((sensor == NULL) || (sensor->info == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_get_odr_cfg(sensor->info->odr, &cfg);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    old_requested_odr = lsm6dsv_runtime.requested_odr;
    old_accel_odr = lsm6dsv_accel_sensor.info->odr;
    old_gyro_odr = lsm6dsv_gyro_sensor.info->odr;

    ret = lsm6dsv_fifo_pause();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    lsm6dsv_runtime.requested_odr = sensor->info->odr;
    lsm6dsv_accel_sensor.info->odr = sensor->info->odr;
    lsm6dsv_gyro_sensor.info->odr = sensor->info->odr;

    ret = lsm6dsv_apply_shared_odr();
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_fifo_reconfigure();
    }

    if (ret != IOT_ERR_S_SUCCESS) {
        lsm6dsv_runtime.requested_odr = old_requested_odr;
        lsm6dsv_accel_sensor.info->odr = old_accel_odr;
        lsm6dsv_gyro_sensor.info->odr = old_gyro_odr;
        (void)lsm6dsv_apply_shared_odr();
        (void)lsm6dsv_fifo_reconfigure();
        return ret;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
                     "lsm6dsv requested odr=%u, actual=%u.%03uHz\n",
                     (unsigned int)sensor->info->odr,
                     (unsigned int)(cfg.actual_millihz / 1000),
                     (unsigned int)(cfg.actual_millihz % 1000));

    return IOT_ERR_S_SUCCESS;
}


static int32_t lsm6dsv_accel_set_odr(SensorDevice *sensor)
{
    int ret = 0;

    if (!sensor || !sensor->info) {
        return IOT_ERR_S_FAILURE;
    }

    cur_gsensor_odr = sensor->info->odr;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lsm6dsv accel odr = %d\n", sensor->info->odr);

    ret = lsm6dsv_set_shared_odr(sensor);

    return ret;
}

static int32_t lsm6dsv_gyro_set_odr(SensorDevice *sensor)
{
    int ret = 0;

    if (!sensor || !sensor->info) {
        return IOT_ERR_S_FAILURE;
    }

    sensor->info->odr = cur_gsensor_odr;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lsm6dsv gyro odr = %d\n", sensor->info->odr);

    ret = lsm6dsv_set_shared_odr(sensor);

    return ret;
}

static int32_t lsm6dsv_wait_data_ready(bool accel)
{
    lsm6dsv_data_ready_t ready;
    uint32_t timeout = LSM6DSV_DRDY_TIMEOUT_MS;
    int32_t ret;

    while (timeout-- > 0) {
        memset(&ready, 0, sizeof(ready));
        ret = lsm6dsv_flag_data_ready_get(&dev_ctx, &ready);
        if (ret != 0) {
            return IOT_ERR_S_FAILURE;
        }

        if ((accel && (ready.drdy_xl != 0)) ||
            (!accel && (ready.drdy_gy != 0))) {
            return IOT_ERR_S_SUCCESS;
        }

        sensor_delay_ms(1);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsv %s drdy timeout\n", accel ? "acc" : "gyro");
    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dsv_collect_raw_average(bool accel,
                                           uint32_t count,
                                           int32_t average[3])
{
    int64_t sum[3] = {0, 0, 0};
    int16_t raw[3];
    uint32_t i;
    int32_t ret;

    if ((average == NULL) || (count == 0)) {
        return IOT_ERR_S_FAILURE;
    }

    for (i = 0; i < count; i++) {
        ret = lsm6dsv_wait_data_ready(accel);
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
        }

        ret = accel ? lsm6dsv_acceleration_raw_get(&dev_ctx, raw) : lsm6dsv_angular_rate_raw_get(&dev_ctx, raw);
        if (ret != 0) {
            return IOT_ERR_S_FAILURE;
        }

        sum[0] += raw[0];
        sum[1] += raw[1];
        sum[2] += raw[2];
    }

    average[0] = (int32_t)(sum[0] / (int64_t)count);
    average[1] = (int32_t)(sum[1] / (int64_t)count);
    average[2] = (int32_t)(sum[2] / (int64_t)count);
    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_accel_exec_calibration(SensorDevice *dev, void *arg)
{
    Sensor_Calibration_Data calibration = {0};
    int32_t avg[3] = {0};
    int32_t verify[3] = {0};
    int32_t corrected[3];
    int16_t old_offset_x;
    int16_t old_offset_y;
    int16_t old_offset_z;
    int32_t z_target;
    uint32_t x_mg;
    uint32_t y_mg;
    uint32_t z_mg;
    int32_t ret;
    int32_t restore_ret;

    if ((dev == NULL) || (arg == NULL) || (dev->info == NULL) ||
        (dev->info->senstive == 0)) {
        return IOT_ERR_S_FAILURE;
    }

    old_offset_x = accel_offset_x;
    old_offset_y = accel_offset_y;
    old_offset_z = accel_offset_z;

    ret = lsm6dsv_fifo_pause();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /* Run calibration at a deterministic 60 Hz, high-performance mode. */
    ret = lsm6dsv_gy_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF);
    if (ret == 0) {
        ret = lsm6dsv_set_high_accuracy_odr_selector(0);
    }
    if (ret == 0) {
        ret = lsm6dsv_xl_mode_set(&dev_ctx,
                                  LSM6DSV_XL_HIGH_PERFORMANCE_MD);
    }
    if (ret == 0) {
        ret = lsm6dsv_accel_set_range(dev);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_xl_data_rate_set(&dev_ctx,
                                       LSM6DSV_ODR_AT_60Hz);
    }

    if (ret != 0) {
        ret = IOT_ERR_S_FAILURE;
        goto out_restore;
    }

    sensor_delay_ms(LSM6DSV_SELFTEST_SETTLE_MS);
    ret = lsm6dsv_collect_raw_average(true, LSM6DSV_CALIBRATION_COUNT, avg);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    z_target = (avg[2] >= 0) ? (int32_t)dev->info->senstive :
                               -(int32_t)dev->info->senstive;

    if ((avg[0] > INT16_MAX) || (avg[0] < INT16_MIN) ||
        (avg[1] > INT16_MAX) || (avg[1] < INT16_MIN) ||
        ((avg[2] - z_target) > INT16_MAX) ||
        ((avg[2] - z_target) < INT16_MIN)) {
        ret = IOT_ERR_S_FAILURE;
        goto out_restore;
    }

    accel_offset_x = (int16_t)avg[0];
    accel_offset_y = (int16_t)avg[1];
    accel_offset_z = (int16_t)(avg[2] - z_target);

    ret = lsm6dsv_collect_raw_average(true, LSM6DSV_CALIBRATION_VERIFY_COUNT, verify);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    corrected[0] = verify[0] - (int32_t)accel_offset_x;
    corrected[1] = verify[1] - (int32_t)accel_offset_y;
    corrected[2] = verify[2] - (int32_t)accel_offset_z;

    x_mg = (uint32_t)(((corrected[0] < 0) ?
                       -(int64_t)corrected[0] : (int64_t)corrected[0]) *
                      1000LL / (int64_t)dev->info->senstive);
    y_mg = (uint32_t)(((corrected[1] < 0) ?
                       -(int64_t)corrected[1] : (int64_t)corrected[1]) *
                      1000LL / (int64_t)dev->info->senstive);
    z_mg = (uint32_t)(((corrected[2] < 0) ?
                       -(int64_t)corrected[2] : (int64_t)corrected[2]) *
                      1000LL / (int64_t)dev->info->senstive);

    calibration.offset_x = accel_offset_x;
    calibration.offset_y = accel_offset_y;
    calibration.offset_z = accel_offset_z;
    calibration.x = (float)corrected[0] * 9.80665f /
                    (float)dev->info->senstive;
    calibration.y = (float)corrected[1] * 9.80665f /
                    (float)dev->info->senstive;
    calibration.z = (float)corrected[2] * 9.80665f /
                    (float)dev->info->senstive;
    calibration.success_flag = ((x_mg < 250) && (y_mg < 250) &&
                                (z_mg > 955) && (z_mg < 1050)) ? 1 : 0;

    if (calibration.success_flag == 0) {
        accel_offset_x = old_offset_x;
        accel_offset_y = old_offset_y;
        accel_offset_z = old_offset_z;
        calibration.offset_x = old_offset_x;
        calibration.offset_y = old_offset_y;
        calibration.offset_z = old_offset_z;
    }

    memcpy(arg, &calibration, sizeof(calibration));
    ret = IOT_ERR_S_SUCCESS;

out_restore:
    if (ret != IOT_ERR_S_SUCCESS) {
        accel_offset_x = old_offset_x;
        accel_offset_y = old_offset_y;
        accel_offset_z = old_offset_z;
    }

    restore_ret = lsm6dsv_restore_runtime_config();
    if (restore_ret != IOT_ERR_S_SUCCESS) {
        accel_offset_x = old_offset_x;
        accel_offset_y = old_offset_y;
        accel_offset_z = old_offset_z;
        return IOT_ERR_S_FAILURE;
    }

    return ret;
}

static int32_t lsm6dsv_gyro_exec_calibration(SensorDevice *dev, void *arg)
{
    Sensor_Calibration_Data calibration = {0};
    int32_t avg[3] = {0};
    int16_t old_offset_x;
    int16_t old_offset_y;
    int16_t old_offset_z;
    int32_t ret;
    int32_t restore_ret;

    if ((dev == NULL) || (arg == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    old_offset_x = gyro_offset_x;
    old_offset_y = gyro_offset_y;
    old_offset_z = gyro_offset_z;

    ret = lsm6dsv_fifo_pause();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = lsm6dsv_xl_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF);
    if (ret == 0) {
        ret = lsm6dsv_set_high_accuracy_odr_selector(0);
    }
    if (ret == 0) {
        ret = lsm6dsv_gy_mode_set(&dev_ctx, LSM6DSV_GY_HIGH_PERFORMANCE_MD);
    }
    if (ret == 0) {
        ret = lsm6dsv_gyro_set_range(dev);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_gy_data_rate_set(&dev_ctx, LSM6DSV_ODR_AT_60Hz);
    }

    if (ret != 0) {
        ret = IOT_ERR_S_FAILURE;
        goto out_restore;
    }

    sensor_delay_ms(LSM6DSV_SELFTEST_SETTLE_MS);
    ret = lsm6dsv_collect_raw_average(false, LSM6DSV_CALIBRATION_COUNT, avg);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    if ((avg[0] > INT16_MAX) || (avg[0] < INT16_MIN) ||
        (avg[1] > INT16_MAX) || (avg[1] < INT16_MIN) ||
        (avg[2] > INT16_MAX) || (avg[2] < INT16_MIN)) {
        ret = IOT_ERR_S_FAILURE;
        goto out_restore;
    }

    gyro_offset_x = (int16_t)avg[0];
    gyro_offset_y = (int16_t)avg[1];
    gyro_offset_z = (int16_t)avg[2];

    calibration.offset_x = gyro_offset_x;
    calibration.offset_y = gyro_offset_y;
    calibration.offset_z = gyro_offset_z;
    calibration.success_flag = 1;
    memcpy(arg, &calibration, sizeof(calibration));
    ret = IOT_ERR_S_SUCCESS;

out_restore:
    if (ret != IOT_ERR_S_SUCCESS) {
        gyro_offset_x = old_offset_x;
        gyro_offset_y = old_offset_y;
        gyro_offset_z = old_offset_z;
    }

    restore_ret = lsm6dsv_restore_runtime_config();
    if (restore_ret != IOT_ERR_S_SUCCESS) {
        gyro_offset_x = old_offset_x;
        gyro_offset_y = old_offset_y;
        gyro_offset_z = old_offset_z;
        return IOT_ERR_S_FAILURE;
    }

    return ret;
}

static int32_t lsm6dsv_accel_set_calibration_data(SensorDevice *dev,
                                                   void *arg)
{
    Sensor_Calibration_Data *data;

    (void)dev;
    if (arg == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    data = (Sensor_Calibration_Data *)arg;
    accel_offset_x = data->offset_x;
    accel_offset_y = data->offset_y;
    accel_offset_z = data->offset_z;
    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_gyro_set_calibration_data(SensorDevice *dev,
                                                  void *arg)
{
    Sensor_Calibration_Data *data;

    (void)dev;
    if (arg == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    data = (Sensor_Calibration_Data *)arg;
    gyro_offset_x = data->offset_x;
    gyro_offset_y = data->offset_y;
    gyro_offset_z = data->offset_z;
    return IOT_ERR_S_SUCCESS;
}

/* Self-test */

static int32_t lsm6dsv_accel_selftest_average_mg(float average[3])
{
    int16_t raw[3];
    uint32_t i;
    int32_t ret;

    average[0] = 0.0f;
    average[1] = 0.0f;
    average[2] = 0.0f;

    for (i = 0; i < LSM6DSV_SELFTEST_SAMPLE_COUNT; i++) {
        ret = lsm6dsv_wait_data_ready(true);
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
        }
        ret = lsm6dsv_acceleration_raw_get(&dev_ctx, raw);
        if (ret != 0) {
            return IOT_ERR_S_FAILURE;
        }
        average[0] += lsm6dsv_from_fs4_to_mg(raw[0]);
        average[1] += lsm6dsv_from_fs4_to_mg(raw[1]);
        average[2] += lsm6dsv_from_fs4_to_mg(raw[2]);
    }

    average[0] /= (float)LSM6DSV_SELFTEST_SAMPLE_COUNT;
    average[1] /= (float)LSM6DSV_SELFTEST_SAMPLE_COUNT;
    average[2] /= (float)LSM6DSV_SELFTEST_SAMPLE_COUNT;
    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_gyro_selftest_average_mdps(float average[3])
{
    int16_t raw[3];
    uint32_t i;
    int32_t ret;

    average[0] = 0.0f;
    average[1] = 0.0f;
    average[2] = 0.0f;

    for (i = 0; i < LSM6DSV_SELFTEST_SAMPLE_COUNT; i++) {
        ret = lsm6dsv_wait_data_ready(false);
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
        }
        ret = lsm6dsv_angular_rate_raw_get(&dev_ctx, raw);
        if (ret != 0) {
            return IOT_ERR_S_FAILURE;
        }
        average[0] += lsm6dsv_from_fs2000_to_mdps(raw[0]);
        average[1] += lsm6dsv_from_fs2000_to_mdps(raw[1]);
        average[2] += lsm6dsv_from_fs2000_to_mdps(raw[2]);
    }

    average[0] /= (float)LSM6DSV_SELFTEST_SAMPLE_COUNT;
    average[1] /= (float)LSM6DSV_SELFTEST_SAMPLE_COUNT;
    average[2] /= (float)LSM6DSV_SELFTEST_SAMPLE_COUNT;
    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dsv_accel_exec_selftest(SensorDevice *dev, void *arg)
{
    Sensor_Self_Test_Result result = {LSM6DSV_ID, 0};
    float st_off[3];
    float st_on[3];
    float delta;
    int16_t dummy[3];
    uint32_t i;
    int32_t ret = IOT_ERR_S_FAILURE;
    int32_t restore_ret;

    (void)dev;
    if (arg == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (lsm6dsv_fifo_pause() != IOT_ERR_S_SUCCESS) {
        goto out;
    }

    if (lsm6dsv_gy_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF) != 0 ||
        lsm6dsv_set_high_accuracy_odr_selector(0) != IOT_ERR_S_SUCCESS ||
        lsm6dsv_xl_mode_set(&dev_ctx,
                            LSM6DSV_XL_HIGH_PERFORMANCE_MD) != 0 ||
        lsm6dsv_xl_full_scale_set(&dev_ctx, LSM6DSV_4g) != 0 ||
        lsm6dsv_xl_self_test_set(&dev_ctx,
                                 LSM6DSV_XL_ST_DISABLE) != 0 ||
        lsm6dsv_xl_data_rate_set(&dev_ctx,
                                 LSM6DSV_ODR_AT_60Hz) != 0) {
        goto out_restore;
    }

    sensor_delay_ms(LSM6DSV_SELFTEST_SETTLE_MS);
    if (lsm6dsv_wait_data_ready(true) != IOT_ERR_S_SUCCESS ||
        lsm6dsv_acceleration_raw_get(&dev_ctx, dummy) != 0 ||
        lsm6dsv_accel_selftest_average_mg(st_off) != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    if (lsm6dsv_xl_self_test_set(&dev_ctx,
                                 LSM6DSV_XL_ST_NEGATIVE) != 0) {
        goto out_restore;
    }
    sensor_delay_ms(LSM6DSV_SELFTEST_SETTLE_MS);

    if (lsm6dsv_wait_data_ready(true) != IOT_ERR_S_SUCCESS ||
        lsm6dsv_acceleration_raw_get(&dev_ctx, dummy) != 0 ||
        lsm6dsv_accel_selftest_average_mg(st_on) != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    result.success = 1;
    for (i = 0; i < 3; i++) {
        delta = lsm6dsv_absf(st_on[i] - st_off[i]);
        if ((delta < LSM6DSV_ACC_ST_MIN_MG) ||
            (delta > LSM6DSV_ACC_ST_MAX_MG)) {
            result.success = 0;
            break;
        }
    }

    ret = result.success ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;

out_restore:
    (void)lsm6dsv_xl_self_test_set(&dev_ctx, LSM6DSV_XL_ST_DISABLE);
    restore_ret = lsm6dsv_restore_runtime_config();
    if (restore_ret != IOT_ERR_S_SUCCESS) {
        ret = IOT_ERR_S_FAILURE;
    }
out:
    memcpy(arg, &result, sizeof(result));
    return ret;
}

static int32_t lsm6dsv_gyro_exec_selftest(SensorDevice *dev, void *arg)
{
    Sensor_Self_Test_Result result = {LSM6DSV_ID, 0};
    float st_off[3];
    float st_on[3];
    float delta;
    int16_t dummy[3];
    uint32_t i;
    int32_t ret = IOT_ERR_S_FAILURE;
    int32_t restore_ret;

    (void)dev;
    if (arg == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (lsm6dsv_fifo_pause() != IOT_ERR_S_SUCCESS) {
        goto out;
    }

    if (lsm6dsv_xl_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF) != 0 ||
        lsm6dsv_set_high_accuracy_odr_selector(0) != IOT_ERR_S_SUCCESS ||
        lsm6dsv_gy_mode_set(&dev_ctx,
                            LSM6DSV_GY_HIGH_PERFORMANCE_MD) != 0 ||
        lsm6dsv_gy_full_scale_set(&dev_ctx, LSM6DSV_2000dps) != 0 ||
        lsm6dsv_gy_self_test_set(&dev_ctx,
                                 LSM6DSV_GY_ST_DISABLE) != 0 ||
        lsm6dsv_gy_data_rate_set(&dev_ctx,
                                 LSM6DSV_ODR_AT_240Hz) != 0) {
        goto out_restore;
    }

    sensor_delay_ms(LSM6DSV_SELFTEST_SETTLE_MS);
    if (lsm6dsv_wait_data_ready(false) != IOT_ERR_S_SUCCESS ||
        lsm6dsv_angular_rate_raw_get(&dev_ctx, dummy) != 0 ||
        lsm6dsv_gyro_selftest_average_mdps(st_off) != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    if (lsm6dsv_gy_self_test_set(&dev_ctx, LSM6DSV_GY_ST_POSITIVE) != 0) {
        goto out_restore;
    }
    sensor_delay_ms(LSM6DSV_SELFTEST_SETTLE_MS);

    if (lsm6dsv_wait_data_ready(false) != IOT_ERR_S_SUCCESS ||
        lsm6dsv_angular_rate_raw_get(&dev_ctx, dummy) != 0 ||
        lsm6dsv_gyro_selftest_average_mdps(st_on) != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    result.success = 1;
    for (i = 0; i < 3; i++) {
        delta = lsm6dsv_absf(st_on[i] - st_off[i]);
        if ((delta < LSM6DSV_GY_ST_MIN_MDPS) ||
            (delta > LSM6DSV_GY_ST_MAX_MDPS)) {
            result.success = 0;
            break;
        }
    }

    ret = result.success ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;

out_restore:
    (void)lsm6dsv_gy_self_test_set(&dev_ctx,
                                    LSM6DSV_GY_ST_DISABLE);
    restore_ret = lsm6dsv_restore_runtime_config();
    if (restore_ret != IOT_ERR_S_SUCCESS) {
        ret = IOT_ERR_S_FAILURE;
    }
out:
    memcpy(arg, &result, sizeof(result));
    return ret;
}

static int32_t lsm6dsv_apply_base_config(void)
{
    lsm6dsv_pin_int_route_t route;
    lsm6dsv_if_cfg_t if_cfg = {0};
    int32_t ret;

    /* active-high, push-pull interrupt.
     */
    ret = lsm6dsv_read_reg(&dev_ctx, LSM6DSV_IF_CFG, (uint8_t *)&if_cfg, 1);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }
    if_cfg.h_lactive = 0;
    if_cfg.pp_od = 0;
#ifdef CONFIG_GSENSOR_USE_SPI
    if_cfg.i2c_i3c_disable = 1;
#else
    if_cfg.i2c_i3c_disable = 0;
#endif
    ret = lsm6dsv_write_reg(&dev_ctx, LSM6DSV_IF_CFG, (uint8_t *)&if_cfg, 1);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_auto_increment_set(&dev_ctx, PROPERTY_ENABLE);
    if (ret == 0) {
        ret = lsm6dsv_block_data_update_set(&dev_ctx, PROPERTY_ENABLE);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_compress_algo_set(&dev_ctx, LSM6DSV_CMP_DISABLE);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_compress_algo_real_time_set(&dev_ctx, PROPERTY_DISABLE);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_timestamp_batch_set(&dev_ctx, LSM6DSV_TMSTMP_NOT_BATCHED);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_temp_batch_set(&dev_ctx, LSM6DSV_TEMP_NOT_BATCHED);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_virtual_sens_odr_chg_set(&dev_ctx, PROPERTY_DISABLE);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_xl_dual_channel_batch_set(&dev_ctx, PROPERTY_DISABLE);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_gy_eis_batch_set(&dev_ctx, PROPERTY_DISABLE);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_xl_batch_set(&dev_ctx, LSM6DSV_XL_NOT_BATCHED);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_gy_batch_set(&dev_ctx, LSM6DSV_GY_NOT_BATCHED);
    }
    if (ret == 0) {
        ret = lsm6dsv_fifo_mode_set(&dev_ctx, LSM6DSV_BYPASS_MODE);
    }
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    memset(&route, 0, sizeof(route));
    ret = lsm6dsv_pin_int1_route_get(&dev_ctx, &route);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }
    route.fifo_th = 0;
    route.fifo_ovr = 0;
    route.fifo_full = 0;
    ret = lsm6dsv_pin_int1_route_set(&dev_ctx, &route);

    lsm6dsv_fifo_snapshot_reset();
    return (ret == 0) ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;
}

static int32_t lsm6dsv_restore_runtime_config(void)
{
    int32_t ret;

    ret = lsm6dsv_accel_set_range(&lsm6dsv_accel_sensor);
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_gyro_set_range(&lsm6dsv_gyro_sensor);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_apply_shared_odr();
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_fifo_reconfigure();
    }

    return ret;
}

static int32_t lsm6dsv_soft_reset_and_restore(void)
{
    uint8_t whoami = 0;
    int32_t ret;

    lsm6dsv_fifo_snapshot_reset();

    ret = lsm6dsv_sw_por(&dev_ctx);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_device_id_get(&dev_ctx, &whoami);
    if ((ret != 0) || (whoami != LSM6DSV_ID)) {
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_apply_base_config();
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = lsm6dsv_restore_runtime_config();
    }

    return ret;
}

/* IO read entry points */

static int32_t lsm6dsv_accel_io_read_data(SensorDevice *dev)
{
    if ((dev == NULL) || (dev->info == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            return lsm6dsv_accel_poll_read(dev);
        case SENSOR_FIFO_MODE:
        case SENSOR_FIFO_POLLING:
        case SENSOR_FIFO_INT_AND_POLLING_MODE:
            return lsm6dsv_fifo_read_for_sensor(dev, true);
        default:
            return IOT_ERR_S_FAILURE;
    }
}

static int32_t lsm6dsv_gyro_io_read_data(SensorDevice *dev)
{
    if ((dev == NULL) || (dev->info == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            return lsm6dsv_gyro_poll_read(dev);
        case SENSOR_FIFO_MODE:
        case SENSOR_FIFO_POLLING:
        case SENSOR_FIFO_INT_AND_POLLING_MODE:
#ifdef A_G_DATA_ALTERNATING_INPUT
            /* 当加速度计 ACC 开启时，ACC 和 GYRO 共用同一个 FIFO，因此统一由 ACC 这条读取链路去取 FIFO 数据。
             * 取出来以后，加速度和陀螺仪数据会交替存放在dev->data_buf。此时 GYRO 自己不能再单独去读 FIFO，否则可能把下一批 FIFO 数据提前读走。
             */
            if (lsm6dsv_runtime.accel_powered) {
                dev->data_len = 0;
                return IOT_ERR_S_SUCCESS;
            }
#endif
            return lsm6dsv_fifo_read_for_sensor(dev, false);
        default:
            return IOT_ERR_S_FAILURE;
    }
}

/* Control */

static int32_t lsm6dsv_accel_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = lsm6dsv_accel_set_range(dev);
            break;
        case SENSOR_CTRL_SET_ODR:
        case SENSOR_CTRL_SET_ODR_CONFIG:
            ret = lsm6dsv_accel_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = lsm6dsv_accel_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_accel_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_accel_exec_selftest(dev, arg);
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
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
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_accel_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_accel_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SOFT_RESET:
            ret = lsm6dsv_soft_reset_and_restore();
            break;
        case SENSOR_CTRL_SUSPEND:
            break;
        default:
            break;
    }

    return ret;
}

static int32_t lsm6dsv_gyro_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = lsm6dsv_gyro_set_range(dev);
            break;
        case SENSOR_CTRL_SET_ODR:
        case SENSOR_CTRL_SET_ODR_CONFIG:
            ret = lsm6dsv_gyro_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = lsm6dsv_gyro_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_gyro_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_gyro_exec_selftest(dev, arg);
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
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
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_gyro_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = lsm6dsv_gyro_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SOFT_RESET:
            ret = lsm6dsv_soft_reset_and_restore();
            break;
        case SENSOR_CTRL_SUSPEND:
            break;
        default:
            break;
    }

    return ret;
}

/* Init */

static int32_t lsm6dsv_init(SensorDevice *dev)
{
    int ret = 0;
    uint8_t retry = 3;
    uint8_t whoamI = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    dev_ctx.write_reg = lsm6dsv_write;
    dev_ctx.read_reg = lsm6dsv_read;
    dev_ctx.mdelay = lsm6dsv_mdelay;
    dev_ctx.handle = NULL;
    dev_ctx.priv_data = NULL;

    if (lsm6dsv_has_init) {
        return IOT_ERR_S_SUCCESS;
    }

    sensor_delay_ms(LSM6DSV_BOOT_TIME_MS);

    while (retry--) {
        ret = lsm6dsv_device_id_get(&dev_ctx, &whoamI);
        if ((ret == 0) && (whoamI == LSM6DSV_ID)) {
            break;
        }

        sensor_delay_ms(2);
    }

    if ((ret != 0) || (whoamI != LSM6DSV_ID)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dsv init fail, id = %d\n", whoamI);
        return IOT_ERR_S_FAILURE;
    }

    ret = lsm6dsv_sw_por(&dev_ctx);
    if (ret) {
        goto error;
    }

    ret = lsm6dsv_apply_base_config();
    if (ret) {
        goto error;
    }

    ret = lsm6dsv_accel_set_range(&lsm6dsv_accel_sensor);
    if (ret) {
        goto error;
    }

    ret = lsm6dsv_gyro_set_range(&lsm6dsv_gyro_sensor);
    if (ret) {
        goto error;
    }

    ret = lsm6dsv_xl_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF);
    if (ret) {
        goto error;
    }

    ret = lsm6dsv_gy_data_rate_set(&dev_ctx, LSM6DSV_ODR_OFF);
    if (ret) {
        goto error;
    }

    lsm6dsv_has_init = 1;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_WARNING, "lsm6dsv init success, id = %d\n", whoamI);

    return IOT_ERR_S_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

static const SensorOps lsm6dsv_accel_ops = {
    .init = lsm6dsv_init,
    .io_read_data = lsm6dsv_accel_io_read_data,
    .control = lsm6dsv_accel_control,
};

static const SensorOps lsm6dsv_gyro_ops = {
    .init = lsm6dsv_init,
    .io_read_data = lsm6dsv_gyro_io_read_data,
    .control = lsm6dsv_gyro_control,
};

const SensorHardWareInfo lsm6dsv_hw_info = {
    .i2c_dev = AG_SENSOR_I2C_INDEX,
    .slave_addr = LSM6DSV_FORWARD_SLAVE_ADDR,
    .pin_conf_index = 0,
    .gpio_irq_1 = AG_SENSOR_GPIO_INT1,
    .gpio_irq_2 = AG_SENSOR_GPIO_INT2,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = LSM6DSV_FIFO_MAX,
    .chip_id = LSM6DSV_ID,
};

static SensorInfo lsm6dsv_accel_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = GSENSOR_FIFO_WATER_MARK_LEVEL_10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .senstive = 2048,
    .hardware_info = &lsm6dsv_hw_info,
};

static SensorInfo lsm6dsv_gyro_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = GSENSOR_FIFO_WATER_MARK_LEVEL_10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = LSM6DSV_2000dps,
    .hardware_info = &lsm6dsv_hw_info,
};

SensorDevice lsm6dsv_accel_sensor = {
    .ops = &lsm6dsv_accel_ops,
    .name = "lsm6dsv_accel",
    .tag = TAG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lsm6dsv_accel_info,
    .polling_timer = NULL,
    .polling_period = 0,
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_lsm6dsv_hardware_info,
};

SensorDevice lsm6dsv_gyro_sensor = {
    .ops = &lsm6dsv_gyro_ops,
    .name = "lsm6dsv_gyro",
    .tag = TAG_GYRO,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lsm6dsv_gyro_info,
    .polling_timer = NULL,
    .polling_period = 0,
    .polling_timer_callback = NULL,
};

#endif /* USE_GSENSOR_LSM6DSV */
