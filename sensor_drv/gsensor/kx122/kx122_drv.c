#include "kx122_drv.h"
#include "kx122_reg.h"

#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef USE_PPG_ACCEL_KX122

#undef LOG_TAG
#define LOG_TAG "kx122"

#define KX122_BOOT_TIME_MS                 50
#define KX122_DEFAULT_PERIOD_NS            80000000ULL
#define KX122_OPERATING_SETTLE_MS          2
#define KX122_SOFT_RESET_WAIT_MS           2
#define KX122_SOFT_RESET_TIMEOUT_MS        100
#define KX122_CALIBRATION_COUNT            100
#define KX122_SELFTEST_SAMPLE_COUNT        5
#define KX122_SELFTEST_SETTLE_MS           100
#define KX122_SELFTEST_XY_MIN_MG           250
#define KX122_SELFTEST_Z_MIN_MG            200
#define KX122_SELFTEST_MAX_MG              750
#define KX122_FIFO_SAMPLE_BYTES            6
#ifndef KX122_DMA_ALIGNMENT
#define KX122_DMA_ALIGNMENT                __DMA_ALIGNED_LINE_SIZE
#endif
#define KX122_FIFO_RAW_BYTES               \
    (KX122_FIFO_MAX * KX122_FIFO_SAMPLE_BYTES)
#define KX122_FIFO_RAW_BUF_SIZE            \
    (((KX122_FIFO_RAW_BYTES + KX122_DMA_ALIGNMENT - 1) / \
      KX122_DMA_ALIGNMENT) * KX122_DMA_ALIGNMENT)

typedef union {
    int16_t i16bit[3];
    uint8_t u8bit[6];
} kx122_axis3bit16_t;

typedef struct {
    uint32_t requested_odr;
    uint32_t actual_millihz;
    uint64_t period_ns;
    bool accel_powered;
} kx122_runtime_t;

typedef struct {
    bool valid;
    bool consumed;
    uint16_t samples;
    uint8_t raw[KX122_FIFO_RAW_BUF_SIZE]
        __attribute__((aligned(KX122_DMA_ALIGNMENT)));
} kx122_fifo_snapshot_t;

static kx122_runtime_t kx122_runtime = {
    .requested_odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .actual_millihz = 25000,
    .period_ns = 40000000,
    .accel_powered = false,
};
static kx122_fifo_snapshot_t fifo_snapshot;
static bool kx122_sync_enabled;
static bool kx122_sync_faulted;
static kx122_ppg_sync_config_t kx122_sync_config = {
    .active_high = true,
    .pulse_width = KX122_INT2_PULSE_50US,
};

static int16_t accel_offset_x;
static int16_t accel_offset_y;
static int16_t accel_offset_z;

static int32_t kx122_read_reg(uint8_t reg, uint8_t *bufp, uint16_t len)
{
    if ((bufp == NULL) || (len == 0)) {
        return IOT_ERR_S_FAILURE;
    }

    return sensor_i2c_read(kx122_accel_sensor.info->hardware_info->i2c_dev,
                           KX122_FORWARD_SLAVE_ADDR, reg, bufp, len);
}

static int32_t kx122_write_reg(uint8_t reg, const uint8_t *bufp, uint16_t len)
{
    if ((bufp == NULL) || (len == 0)) {
        return IOT_ERR_S_FAILURE;
    }

    return sensor_i2c_write(kx122_accel_sensor.info->hardware_info->i2c_dev,
                            KX122_FORWARD_SLAVE_ADDR, reg,
                            (uint8_t *)bufp, len);
}

static int32_t kx122_read_u8(uint8_t reg, uint8_t *val)
{
    return kx122_read_reg(reg, val, 1);
}

static int32_t kx122_write_u8(uint8_t reg, uint8_t val)
{
    return kx122_write_reg(reg, &val, 1);
}

static int32_t kx122_update_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t old_val;
    int32_t ret;

    ret = kx122_read_u8(reg, &old_val);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    old_val &= (uint8_t)~mask;
    old_val |= (val & mask);

    return kx122_write_u8(reg, old_val);
}

static int16_t kx122_get_le16(const uint8_t *buf)
{
    return (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

static int16_t kx122_saturate_i16(int32_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }

    if (v < INT16_MIN) {
        return INT16_MIN;
    }

    return (int16_t)v;
}

uint16_t get_kx122_accel_sample_range(SensorDevice *dev)
{
    if ((dev == NULL) || (dev->info == NULL)) {
        return KX122_CNTL1_GSEL_4G;
    }

    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            return KX122_CNTL1_GSEL_2G;
        case SAMPLE_RANGE_8G:
            return KX122_CNTL1_GSEL_4G;
        case SAMPLE_RANGE_16G:
            return KX122_CNTL1_GSEL_8G;
        default:
            return KX122_CNTL1_GSEL_4G;
    }
}

static uint16_t kx122_get_sensitivity(const SensorDevice *dev)
{
    if ((dev == NULL) || (dev->info == NULL)) {
        return 8192;
    }

    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            return 16384;
        case SAMPLE_RANGE_8G:
            return 8192;
        case SAMPLE_RANGE_16G:
            return 4096;
        default:
            return 8192;
    }
}

static int32_t kx122_set_standby(void)
{
    uint8_t cntl1;
    uint64_t period_ns;
    int32_t ret;

    ret = kx122_read_u8(KX122_CNTL1, &cntl1);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /* standby */
    if ((cntl1 & KX122_CNTL1_PC1) == 0) {
        return IOT_ERR_S_SUCCESS;
    }

    ret = kx122_write_u8(KX122_CNTL1,
                         cntl1 & (uint8_t)~KX122_CNTL1_PC1);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /* 尚未配置 ODR 时，使用 12.5 Hz 对应的 80 ms 作为默认。 */
    period_ns = kx122_runtime.period_ns;
    if (period_ns == 0) {
        period_ns = KX122_DEFAULT_PERIOD_NS;
    }

    /* 进入 Standby 后等待两个采样周期，再修改配置寄存器。 */
    sensor_delay_ms((uint32_t)((2ULL * period_ns + 999999ULL) /
                               1000000ULL));
    fifo_snapshot.valid = false;
    fifo_snapshot.consumed = true;
    return IOT_ERR_S_SUCCESS;
}

/* 进入 Operating 模式，按照已配置的 ODR 开始加速度采样。 */
static int32_t kx122_set_operating(void)
{
    int32_t ret;

    ret = kx122_update_bits(KX122_CNTL1, KX122_CNTL1_PC1,
                            KX122_CNTL1_PC1);
    if (ret == IOT_ERR_S_SUCCESS) {
        sensor_delay_ms(KX122_OPERATING_SETTLE_MS);
    }

    return ret;
}

/* Configure the KX122 INT2 output for PPG hardware synchronization.
 *
 * The device must already be in standby mode (PC1 = 0).
 * First, disable the INT2 event routing to prevent unintended triggers
 * during configuration. Then configure the interrupt polarity, pulse
 * width, and pulse mode, and enable the Data Ready interrupt source.
 * If synchronization is enabled, route Data Ready exclusively to INT2
 * and enable the physical interrupt output.
 *
 * Once the device enters operating mode, each Data Ready event generates
 * an INT2 pulse that can trigger the MAX86174A through its TRIG input.
 * This function configures only the KX122 synchronization output; it
 * does not configure the PPG device or read accelerometer data.
 */
static int32_t kx122_sync_apply_standby(void)
{
    uint8_t inc5;
    uint8_t inc6;
    int32_t ret;

    /* 必须先进入 Standby。INT2 只路由 Data Ready，不路由 FIFO 水位。
     * 先关闭路由，再配置脉冲、极性和使能，避免配置过程中误触发 PPG。
     *
     * INT2 使用 pulse 模式时始终使能 ACLR2。这样每个 INT2 脉冲的
     * trailing edge 都会自动清除已锁存的中断源，不依赖 MCU 读取
     * INT_REL。
     */
    inc5 = KX122_INC5_IEL2 |
           KX122_INC5_ACLR2 |
           (uint8_t)(kx122_sync_config.pulse_width <<
                     KX122_INC5_PWSEL_SHIFT);

    if (kx122_sync_config.active_high) {
        inc5 |= KX122_INC5_IEA2;
    }

    ret = kx122_write_u8(KX122_INC6, 0);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_write_u8(KX122_INC5, inc5);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_update_bits(KX122_CNTL1, KX122_CNTL1_DRDYE,
                            kx122_sync_enabled ?
                            KX122_CNTL1_DRDYE : 0);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    if (!kx122_sync_enabled) {
        return IOT_ERR_S_SUCCESS;
    }

    inc6 = KX122_INC6_DRDYI2;
    ret = kx122_write_u8(KX122_INC6, inc6);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    return kx122_write_u8(KX122_INC5,
                          inc5 | KX122_INC5_IEN2);
}

/* I2C 失败后无法确认 INT2 的真实状态。
 * 尽力停止采样并关闭同步输出，标记故障，由上层停止 PPG 后主动恢复。
 */
static int32_t kx122_sync_fail_safe(int32_t error)
{
    /* 只有确认进入 Standby 后，才尝试修改同步寄存器。 */
    if (kx122_set_standby() == IOT_ERR_S_SUCCESS) {
        (void)kx122_write_u8(KX122_INC6, 0);
        (void)kx122_update_bits(KX122_INC5, KX122_INC5_IEN2, 0);
    }
    kx122_sync_enabled = false;
    kx122_sync_faulted = true;
    kx122_runtime.accel_powered = false;
    return error;
}

/* 重新配置 INT2：记录原工作状态，进入 Standby，应用同步配置，
 * 成功后仅恢复原来正在工作的设备。失败时执行 fail-safe。
 * 注意：进入 Standby 会清空硬件 FIFO，可能造成采样间断。
 */
static int32_t kx122_sync_reconfigure(void)
{
    uint8_t cntl1;
    bool was_on;
    int32_t ret;

    ret = kx122_read_u8(KX122_CNTL1, &cntl1);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto fail;
    }

    was_on = (cntl1 & KX122_CNTL1_PC1) != 0;
    if (was_on) {
        ret = kx122_set_standby();
        if (ret != IOT_ERR_S_SUCCESS) {
            goto fail;
        }
    }

    ret = kx122_sync_apply_standby();
    if (ret == IOT_ERR_S_SUCCESS && was_on) {
        ret = kx122_set_operating();
    }

    if (ret != IOT_ERR_S_SUCCESS) {
        goto fail;
    }

    return IOT_ERR_S_SUCCESS;

fail:
    return kx122_sync_fail_safe(ret);
}

static int32_t kx122_configure_ppg_sync(
    const kx122_ppg_sync_config_t *config)
{
    kx122_ppg_sync_config_t previous;
    int32_t ret;

    if ((config == NULL) || (config->pulse_width > KX122_INT2_PULSE_MAX) ||
        kx122_sync_enabled ||
        kx122_sync_faulted) {
        return IOT_ERR_S_FAILURE;
    }

    previous = kx122_sync_config;
    kx122_sync_config = *config;
    ret = kx122_sync_reconfigure();
    if (ret != IOT_ERR_S_SUCCESS) {
        kx122_sync_config = previous;
    }

    return ret;
}

static int32_t kx122_set_ppg_sync_enable(bool enable)
{
    int32_t ret;

    if (kx122_sync_faulted) {
        return IOT_ERR_S_FAILURE;
    }

    if (kx122_sync_enabled == enable) {
        return IOT_ERR_S_SUCCESS;
    }

    kx122_sync_enabled = enable;
    ret = kx122_sync_reconfigure();
    return ret;
}

static int32_t kx122_get_ppg_sync_status(
    kx122_ppg_sync_status_t *status)
{
    if (status == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    status->enabled = kx122_sync_enabled;
    status->accel_powered = kx122_runtime.accel_powered;
    status->faulted = kx122_sync_faulted;
    status->actual_millihz = kx122_runtime.actual_millihz;
    status->period_ns = kx122_runtime.period_ns;
    status->config = kx122_sync_config;
    return IOT_ERR_S_SUCCESS;
}

static int32_t kx122_soft_reset(void)
{
    uint8_t val;
    uint32_t timeout = KX122_SOFT_RESET_TIMEOUT_MS;
    int32_t ret;

    ret = kx122_write_u8(KX122_CNTL2, KX122_CNTL2_SRST);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    while (timeout > 0) {
        sensor_delay_ms(KX122_SOFT_RESET_WAIT_MS);
        timeout -= KX122_SOFT_RESET_WAIT_MS;

        ret = kx122_read_u8(KX122_CNTL2, &val);
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
        }

        if ((val & KX122_CNTL2_SRST) == 0) {
            return IOT_ERR_S_SUCCESS;
        }
    }

    return IOT_ERR_S_FAILURE;
}

static uint8_t kx122_odr_to_reg(uint32_t odr,
                                uint32_t *actual_millihz,
                                uint64_t *period_ns)
{
    uint8_t reg;

    switch (odr) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            reg = KX122_ODCNTL_OSA_12P5;
            *actual_millihz = 12500;
            *period_ns = 80000000ULL;
            break;
        case SENSOR_SAMPLING_FREQUENCY_15HZ:
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            reg = KX122_ODCNTL_OSA_25;
            *actual_millihz = 25000;
            *period_ns = 40000000ULL;
            break;
        case SENSOR_SAMPLING_FREQUENCY_35HZ:
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            reg = KX122_ODCNTL_OSA_50;
            *actual_millihz = 50000;
            *period_ns = 20000000ULL;
            break;
        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            reg = KX122_ODCNTL_OSA_100;
            *actual_millihz = 100000;
            *period_ns = 10000000ULL;
            break;
        case SENSOR_SAMPLING_FREQUENCY_200HZ:
            reg = KX122_ODCNTL_OSA_200;
            *actual_millihz = 200000;
            *period_ns = 5000000ULL;
            break;
        default:
            return 0xff;
    }

    return reg;
}

static int32_t kx122_accel_set_range(SensorDevice *dev)
{
    uint8_t was_on = kx122_runtime.accel_powered;
    int32_t ret;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    /* Stop the PPG acquisition and disable sync before reconfiguration. */
    if (kx122_sync_enabled) {
        return IOT_ERR_S_FAILURE;
    }

    if (was_on) {
        ret = kx122_set_standby();
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
        }
    }

    ret = kx122_update_bits(KX122_CNTL1, KX122_CNTL1_GSEL_MASK,
                            (uint8_t)get_kx122_accel_sample_range(dev));

    if ((ret == IOT_ERR_S_SUCCESS) && was_on) {
        ret = kx122_set_operating();
    }

    dev->info->senstive = kx122_get_sensitivity(dev);
    return ret;
}

static int32_t kx122_accel_set_odr(SensorDevice *dev)
{
    uint32_t actual_millihz;
    uint64_t period_ns;
    uint8_t odr_bits;
    uint8_t was_on = kx122_runtime.accel_powered;
    int32_t ret;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    /* Stop the PPG acquisition and disable sync before reconfiguration. */
    if (kx122_sync_enabled) {
        return IOT_ERR_S_FAILURE;
    }

    odr_bits = kx122_odr_to_reg(dev->info->odr, &actual_millihz,
                                &period_ns);
    if (odr_bits == 0xff) {
        return IOT_ERR_S_FAILURE;
    }

    if (was_on) {
        ret = kx122_set_standby();
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
        }
    }

    ret = kx122_update_bits(KX122_ODCNTL, KX122_ODCNTL_OSA_MASK,
                            odr_bits);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    kx122_runtime.requested_odr = dev->info->odr;
    kx122_runtime.actual_millihz = actual_millihz;
    kx122_runtime.period_ns = period_ns;

    if (was_on) {
        ret = kx122_set_operating();
    }

    return ret;
}

static int32_t kx122_accel_set_mode(SensorDevice *dev)
{
    uint16_t wm;
    uint8_t buf_cntl2;
    bool was_on = kx122_runtime.accel_powered;
    int32_t ret;

    if ((dev == NULL) || (dev->info == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    /* INT1 未连接 MCU，不允许选择依赖硬件中断的 FIFO 模式。 */
    if (dev->info->work_mode != SENSOR_FIFO_POLLING &&
        dev->info->work_mode != SENSOR_POLLING_MODE) {
        return IOT_ERR_S_FAILURE;
    }

    if (kx122_sync_enabled || kx122_sync_faulted) {
        return IOT_ERR_S_FAILURE;
    }

    ret = kx122_set_standby();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /* INT1 悬空，关闭物理中断使能和所有事件路由。 */
    ret = kx122_update_bits(KX122_INC1, KX122_INC1_IEN1, 0);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_write_u8(KX122_INC4, 0);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    if (dev->info->work_mode == SENSOR_POLLING_MODE) {
        ret = kx122_write_u8(KX122_BUF_CNTL2, 0);
    } else {
        /* FIFO 软件轮询仍可保留 WM 配置，但读取不等待水位中断。
         * Framework 每次定时读取 BUF_STATUS 中的实际数据量。
         */
        wm = dev->info->fifo_wm;
        if (wm == 0) {
            wm = 1;
        }
        if (wm > KX122_FIFO_MAX) {
            wm = KX122_FIFO_MAX;
        }

        ret = kx122_write_u8(KX122_BUF_CNTL1, (uint8_t)wm);
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
        }

        buf_cntl2 = KX122_BUF_CNTL2_BUFE |
                    KX122_BUF_CNTL2_BRES |
                    KX122_BUF_CNTL2_STREAM |
                    (uint8_t)(((wm >> 8) & 0x03) <<
                              KX122_BUF_CNTL2_SMP_TH_SHIFT);
        ret = kx122_write_u8(KX122_BUF_CNTL2, buf_cntl2);
    }

    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    if (was_on) {
        return kx122_set_operating();
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t kx122_apply_base_config(void)
{
    int32_t ret;

    ret = kx122_set_standby();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_write_u8(KX122_LP_CNTL, KX122_LP_CNTL_AVC_16);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_accel_set_odr(&kx122_accel_sensor);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_accel_set_range(&kx122_accel_sensor);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_accel_set_mode(&kx122_accel_sensor);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_set_standby();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    return kx122_sync_apply_standby();
}

static int32_t kx122_read_raw_xyz(int16_t raw[3])
{
    uint8_t data[6];
    int32_t ret;

    if (raw == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    ret = kx122_read_reg(KX122_XOUT_L, data, sizeof(data));
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    raw[0] = kx122_get_le16(&data[0]);
    raw[1] = kx122_get_le16(&data[2]);
    raw[2] = kx122_get_le16(&data[4]);

    return IOT_ERR_S_SUCCESS;
}

static uint64_t kx122_get_first_timestamp(SensorDevice *dev,
                                          uint16_t sample_count)
{
    uint64_t period;
    uint64_t span;

    if ((dev == NULL) || (sample_count == 0)) {
        return 0;
    }

    update_sensor_dev_interval_time(dev, sample_count);
    period = dev->interval_time;
    if (period == 0) {
        period = kx122_runtime.period_ns;
        dev->interval_time = period;
    }

    if (dev->new_timestamp == 0) {
        if (dev->old_timestamp != 0) {
            return dev->old_timestamp + period;
        }
        return 0;
    }

    span = (uint64_t)(sample_count - 1) * period;
    return (dev->new_timestamp >= span) ? dev->new_timestamp - span : 0;
}

static int32_t kx122_fifo_snapshot_fill(void)
{
    uint8_t status[2];
    uint16_t level;
    uint16_t samples;
    int32_t ret;

    fifo_snapshot.valid = false;
    fifo_snapshot.consumed = true;
    fifo_snapshot.samples = 0;

    ret = kx122_read_reg(KX122_BUF_STATUS_1, status,
                         sizeof(status));
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    /* SMP_LEV is a byte count, not a sample count. */
    level = (uint16_t)status[0] |
            (uint16_t)((status[1] &
                        KX122_BUF_STATUS_2_LEVEL_MASK) << 8);
    samples = level / KX122_FIFO_SAMPLE_BYTES;
    if (samples > KX122_FIFO_MAX) {
        samples = KX122_FIFO_MAX;
    }

    if (samples == 0) {
        return IOT_ERR_S_SUCCESS;
    }

    ret = kx122_read_reg(KX122_BUF_READ, fifo_snapshot.raw,
                         samples * KX122_FIFO_SAMPLE_BYTES);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    fifo_snapshot.valid = true;
    fifo_snapshot.consumed = false;
    fifo_snapshot.samples = samples;
    return IOT_ERR_S_SUCCESS;
}

static int32_t kx122_fifo_extract_accel(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst;
    kx122_axis3bit16_t adjusted;
    uint16_t i;
    uint8_t *entry;
    uint64_t timestamp;
    uint64_t period;
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;

    if ((dev == NULL) || (dev->data_buf == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;

    if (!fifo_snapshot.valid || fifo_snapshot.consumed) {
        return IOT_ERR_S_SUCCESS;
    }

    timestamp = kx122_get_first_timestamp(dev, fifo_snapshot.samples);
    period = (dev->interval_time != 0) ? dev->interval_time :
             kx122_runtime.period_ns;
    dst = (struct sensor_dat_point_t *)dev->data_buf;

    for (i = 0; i < fifo_snapshot.samples; i++) {
        entry = &fifo_snapshot.raw[(uint32_t)i * KX122_FIFO_SAMPLE_BYTES];
        raw_x = kx122_get_le16(&entry[0]);
        raw_y = kx122_get_le16(&entry[2]);
        raw_z = kx122_get_le16(&entry[4]);

        gsensor_adjust_axis_direction(
            TAG_ACCEL,
            (uint16_t)kx122_saturate_i16((int32_t)raw_x - accel_offset_x),
            (uint16_t)kx122_saturate_i16((int32_t)raw_y - accel_offset_y),
            (uint16_t)kx122_saturate_i16((int32_t)raw_z - accel_offset_z),
            &adjusted.i16bit[0], &adjusted.i16bit[1], &adjusted.i16bit[2]);

        dst[i].timestamp = timestamp;
        dst[i].axis = TripleAxisSensorEvent;
        dst[i].x = (float)adjusted.i16bit[0];
        dst[i].y = (float)adjusted.i16bit[1];
        dst[i].z = (float)adjusted.i16bit[2];
        timestamp += period;
    }

    dev->data_len = fifo_snapshot.samples;
    dev->old_timestamp = timestamp - period;
    fifo_snapshot.consumed = true;
    return IOT_ERR_S_SUCCESS;
}

static int32_t kx122_accel_poll_read(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst;
    kx122_axis3bit16_t adjusted;
    int16_t raw[3];
    int32_t ret;

    if ((dev == NULL) || (dev->data_buf == NULL) ||
        !kx122_runtime.accel_powered) {
        return IOT_ERR_S_FAILURE;
    }

    ret = kx122_read_raw_xyz(raw);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    gsensor_adjust_axis_direction(
        TAG_ACCEL,
        (uint16_t)kx122_saturate_i16((int32_t)raw[0] - accel_offset_x),
        (uint16_t)kx122_saturate_i16((int32_t)raw[1] - accel_offset_y),
        (uint16_t)kx122_saturate_i16((int32_t)raw[2] - accel_offset_z),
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

static int32_t kx122_accel_io_read_data(SensorDevice *dev)
{
    if ((dev == NULL) || (dev->info == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;
    if (!kx122_runtime.accel_powered || kx122_sync_faulted) {
        return IOT_ERR_S_FAILURE;
    }

    switch (dev->info->work_mode) {
        case SENSOR_FIFO_POLLING:
            if (kx122_fifo_snapshot_fill() != IOT_ERR_S_SUCCESS) {
                return IOT_ERR_S_FAILURE;
            }
            return kx122_fifo_extract_accel(dev);

        case SENSOR_POLLING_MODE:
            return kx122_accel_poll_read(dev);

        default:
            return IOT_ERR_S_FAILURE;
    }
}

static int32_t kx122_accel_set_power(SensorDevice *dev, uint8_t on)
{
    uint8_t cntl1;
    int32_t ret;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (on) {
        if (kx122_sync_faulted) {
            return IOT_ERR_S_FAILURE;
        }

        ret = kx122_read_u8(KX122_CNTL1, &cntl1);
        if (ret != IOT_ERR_S_SUCCESS) {
            return kx122_sync_fail_safe(ret);
        }

        if ((cntl1 & KX122_CNTL1_PC1) != 0) {
            kx122_runtime.accel_powered = true;
            return IOT_ERR_S_SUCCESS;
        }

        /* 基础配置已由 init/配置接口完成，开机只恢复PC1。
         * 不重复配置 FIFO 和 INT2，避免丢失同步设置。
         */
        ret = kx122_set_operating();
        if (ret == IOT_ERR_S_SUCCESS) {
            kx122_runtime.accel_powered = true;
        }
    } else {
        /* close/power off 时先关闭 INT2 Data Ready 输出，再进入 Standby。 */
        if (kx122_sync_enabled) {
            ret = kx122_set_ppg_sync_enable(false);
            if (ret != IOT_ERR_S_SUCCESS) {
                return ret;
            }
        }

        ret = kx122_set_standby();
        if (ret == IOT_ERR_S_SUCCESS) {
            kx122_runtime.accel_powered = false;
        }
    }

    if ((ret != IOT_ERR_S_SUCCESS) && kx122_sync_enabled) {
        return kx122_sync_fail_safe(ret);
    }

    return ret;
}

static int32_t kx122_restore_runtime_config(void)
{
    int32_t ret;

    ret = kx122_apply_base_config();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    if (kx122_runtime.accel_powered) {
        return kx122_set_operating();
    }

    return kx122_set_standby();
}

static int32_t kx122_collect_raw_average(uint16_t count, int32_t average[3])
{
    int64_t sum[3] = {0};
    int16_t raw[3];
    uint16_t i;
    int32_t ret;

    if ((count == 0) || (average == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    for (i = 0; i < count; i++) {
        sensor_delay_ms(20);
        ret = kx122_read_raw_xyz(raw);
        if (ret != IOT_ERR_S_SUCCESS) {
            return ret;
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

static uint32_t kx122_abs_mg(int32_t raw, uint16_t sensitivity)
{
    int64_t abs_raw;

    abs_raw = raw;
    if (abs_raw < 0) {
        abs_raw = -abs_raw;
    }

    return (uint32_t)(abs_raw * 1000LL / (int64_t)sensitivity);
}

static int32_t kx122_accel_exec_calibration(SensorDevice *dev, void *arg)
{
    Sensor_Calibration_Data calibration = {0};
    int32_t avg[3] = {0};
    int32_t verify[3] = {0};
    int32_t corrected[3];
    int16_t old_offset_x;
    int16_t old_offset_y;
    int16_t old_offset_z;
    int32_t z_target;
    int32_t ret;
    int32_t restore_ret;

    if ((dev == NULL) || (arg == NULL) || (dev->info == NULL) ||
        (dev->info->senstive == 0)) {
        return IOT_ERR_S_FAILURE;
    }

    old_offset_x = accel_offset_x;
    old_offset_y = accel_offset_y;
    old_offset_z = accel_offset_z;

    /* The PPG coordinator must stop acquisition and disable sync first. */
    if (kx122_sync_enabled || kx122_sync_faulted) {
        return IOT_ERR_S_FAILURE;
    }

    ret = kx122_set_standby();
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = kx122_update_bits(KX122_CNTL1,
                            KX122_CNTL1_RES | KX122_CNTL1_GSEL_MASK,
                            KX122_CNTL1_RES |
                            (uint8_t)get_kx122_accel_sample_range(dev));
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_update_bits(KX122_ODCNTL,
                                KX122_ODCNTL_OSA_MASK,
                                KX122_ODCNTL_OSA_50);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_write_u8(KX122_BUF_CNTL2, 0);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_set_operating();
    }
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    sensor_delay_ms(KX122_SELFTEST_SETTLE_MS);
    ret = kx122_collect_raw_average(KX122_CALIBRATION_COUNT, avg);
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

    ret = kx122_collect_raw_average(KX122_SELFTEST_SAMPLE_COUNT, verify);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    corrected[0] = verify[0] - (int32_t)accel_offset_x;
    corrected[1] = verify[1] - (int32_t)accel_offset_y;
    corrected[2] = verify[2] - (int32_t)accel_offset_z;

    calibration.offset_x = accel_offset_x;
    calibration.offset_y = accel_offset_y;
    calibration.offset_z = accel_offset_z;
    calibration.x = (float)corrected[0] * 9.80665f /
                    (float)dev->info->senstive;
    calibration.y = (float)corrected[1] * 9.80665f /
                    (float)dev->info->senstive;
    calibration.z = (float)corrected[2] * 9.80665f /
                    (float)dev->info->senstive;
    calibration.success_flag =
        ((kx122_abs_mg(corrected[0], dev->info->senstive) < 250) &&
         (kx122_abs_mg(corrected[1], dev->info->senstive) < 250) &&
         (kx122_abs_mg(corrected[2], dev->info->senstive) > 955) &&
         (kx122_abs_mg(corrected[2], dev->info->senstive) < 1050)) ? 1 : 0;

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

    restore_ret = kx122_restore_runtime_config();
    if (restore_ret != IOT_ERR_S_SUCCESS) {
        accel_offset_x = old_offset_x;
        accel_offset_y = old_offset_y;
        accel_offset_z = old_offset_z;
        return IOT_ERR_S_FAILURE;
    }

    return ret;
}

static int32_t kx122_accel_set_calibration_data(SensorDevice *dev,
                                                    void *arg)
{
    Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;

    if ((dev == NULL) || (data == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    accel_offset_x = data->offset_x;
    accel_offset_y = data->offset_y;
    accel_offset_z = data->offset_z;
    return IOT_ERR_S_SUCCESS;
}

static int32_t kx122_accel_exec_selftest(SensorDevice *dev, void *arg)
{
    Sensor_Self_Test_Result result = {KX122_WHO_AM_I_ID, 0};
    int32_t base[3] = {0};
    int32_t st[3] = {0};
    int32_t delta;
    uint32_t min_delta;
    uint32_t max_delta;
    int32_t ret = IOT_ERR_S_FAILURE;
    int32_t restore_ret;
    uint8_t i;

    if ((dev == NULL) || (arg == NULL) || (dev->info == NULL) ||
        (dev->info->senstive == 0)) {
        return IOT_ERR_S_FAILURE;
    }

    /* The PPG coordinator must stop acquisition and disable sync first. */
    if (kx122_sync_enabled || kx122_sync_faulted) {
        return IOT_ERR_S_FAILURE;
    }

    ret = kx122_set_standby();
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out;
    }

    ret = kx122_update_bits(KX122_INC1, KX122_INC1_STPOL,
                            KX122_INC1_STPOL);
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_update_bits(KX122_CNTL1,
                                KX122_CNTL1_RES |
                                KX122_CNTL1_GSEL_MASK,
                                KX122_CNTL1_RES |
                                (uint8_t)get_kx122_accel_sample_range(dev));
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_update_bits(KX122_ODCNTL,
                                KX122_ODCNTL_OSA_MASK,
                                KX122_ODCNTL_OSA_50);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_write_u8(KX122_BUF_CNTL2, 0);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_write_u8(KX122_SELF_TEST, KX122_SELF_TEST_OFF);
    }
    if (ret == IOT_ERR_S_SUCCESS) {
        ret = kx122_set_operating();
    }
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    sensor_delay_ms(KX122_SELFTEST_SETTLE_MS);
    ret = kx122_collect_raw_average(KX122_SELFTEST_SAMPLE_COUNT, base);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    ret = kx122_write_u8(KX122_SELF_TEST, KX122_SELF_TEST_ON);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    sensor_delay_ms(KX122_SELFTEST_SETTLE_MS);
    ret = kx122_collect_raw_average(KX122_SELFTEST_SAMPLE_COUNT, st);
    if (ret != IOT_ERR_S_SUCCESS) {
        goto out_restore;
    }

    /* 数据手册 Rev.6.0 第 6 页：正向自测试 X/Y 为 250~750mg，
     * Z 为 200~750mg。使用当前量程灵敏度转换，避免 16bit 溢出。
     */
    max_delta = ((uint32_t)kx122_get_sensitivity(dev) *
                 KX122_SELFTEST_MAX_MG) / 1000;
    result.success = 1;

    for (i = 0; i < 3; i++) {
        delta = st[i] - base[i];
        min_delta = ((uint32_t)kx122_get_sensitivity(dev) *
                     (i == 2 ? KX122_SELFTEST_Z_MIN_MG :
                               KX122_SELFTEST_XY_MIN_MG)) / 1000;
        /* STPOL=1 要求正向响应，不能对负向结果取绝对值后判成功。 */
        if ((delta < 0) || ((uint32_t)delta < min_delta) ||
            ((uint32_t)delta > max_delta)) {
            result.success = 0;
            break;
        }
    }

    ret = result.success ? IOT_ERR_S_SUCCESS : IOT_ERR_S_FAILURE;

out_restore:
    (void)kx122_write_u8(KX122_SELF_TEST, KX122_SELF_TEST_OFF);
    restore_ret = kx122_restore_runtime_config();
    if (restore_ret != IOT_ERR_S_SUCCESS) {
        ret = IOT_ERR_S_FAILURE;
    }
out:
    memcpy(arg, &result, sizeof(result));
    return ret;
}

static int32_t kx122_clear_int_status(void)
{
    uint8_t dummy;

    return kx122_read_u8(KX122_INT_REL, &dummy);
}

static int32_t kx122_accel_control(SensorDevice *dev, int cmd, void *arg)
{
    int32_t ret = IOT_ERR_S_SUCCESS;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (arg == NULL) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            ret = kx122_accel_set_range(dev);
            break;
        case SENSOR_CTRL_SET_ODR:
            /* sensor_open() 中 SET_ODR 是最后一个基础配置。
             * ODR/range/FIFO mode 全部稳定后，再默认将 Data Ready
             * 映射到 INT2，避免后续配置再次进入 Standby 打断同步。
             */
            ret = kx122_accel_set_odr(dev);
            if ((ret == IOT_ERR_S_SUCCESS) &&
                !kx122_sync_enabled) {
                ret = kx122_set_ppg_sync_enable(true);
                if (ret == IOT_ERR_S_SUCCESS) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_WARNING,
                                     "KX122 open: DRDY mapped to INT2\n");
                }
            }
            break;
        case SENSOR_CTRL_SET_MODE:
            ret = kx122_accel_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (arg == NULL) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = kx122_accel_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (arg == NULL) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = kx122_accel_exec_selftest(dev, arg);
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            ret = kx122_clear_int_status();
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            if (arg == NULL) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = kx122_accel_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (arg == NULL) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = kx122_accel_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_PPG_SYNC_CONFIG:
            if (arg == NULL) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = kx122_configure_ppg_sync(
                (const kx122_ppg_sync_config_t *)arg);
            break;
        case SENSOR_CTRL_PPG_SYNC_ENABLE:
            if (arg == NULL) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = kx122_set_ppg_sync_enable(*(const bool *)arg);
            break;
        case SENSOR_CTRL_PPG_SYNC_STATUS:
            ret = kx122_get_ppg_sync_status(
                (kx122_ppg_sync_status_t *)arg);
            break;
        case SENSOR_CTRL_SOFT_RESET:
            if (kx122_sync_enabled) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            {
                bool was_powered = kx122_runtime.accel_powered;

                ret = kx122_soft_reset();
                if (ret == IOT_ERR_S_SUCCESS) {
                    kx122_sync_enabled = false;
                    kx122_sync_faulted = false;
                    kx122_runtime.accel_powered = false;
                    ret = kx122_apply_base_config();
                }
                if ((ret == IOT_ERR_S_SUCCESS) && was_powered) {
                    ret = kx122_set_operating();
                }
                kx122_runtime.accel_powered =
                    (ret == IOT_ERR_S_SUCCESS) && was_powered;
            }
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
        case SENSOR_CTRL_SUSPEND:
        default:
            break;
    }

    return ret;
}

static int32_t kx122_init(SensorDevice *dev)
{
    uint8_t whoami = 0;
    uint8_t retry = 3;
    int32_t ret = IOT_ERR_S_FAILURE;

    if (dev == NULL || dev->info == NULL || kx122_sync_enabled) {
        /* 同步采集中不允许重新初始化，否则会中断 PPG 硬件触发。 */
        return IOT_ERR_S_FAILURE;
    }

    sensor_delay_ms(KX122_BOOT_TIME_MS);

    while (retry--) {
        ret = kx122_read_u8(KX122_WHO_AM_I, &whoami);
        if ((ret == IOT_ERR_S_SUCCESS) && (whoami == KX122_WHO_AM_I_ID)) {
            break;
        }
        sensor_delay_ms(2);
    }

    if ((ret != IOT_ERR_S_SUCCESS) || (whoami != KX122_WHO_AM_I_ID)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "kx122 init fail, id = 0x%x\n", whoami);
        return IOT_ERR_S_FAILURE;
    }

    ret = kx122_soft_reset();
    if (ret != IOT_ERR_S_SUCCESS) {
        return IOT_ERR_S_FAILURE;
    }

    kx122_sync_enabled = false;
    kx122_runtime.accel_powered = false;
    ret = kx122_apply_base_config();
    if (ret != IOT_ERR_S_SUCCESS) {
        return IOT_ERR_S_FAILURE;
    }

    ret = kx122_set_standby();
    if (ret != IOT_ERR_S_SUCCESS) {
        return IOT_ERR_S_FAILURE;
    }

    kx122_sync_faulted = false;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_WARNING,
                     "kx122 init success, id = 0x%x\n", whoami);

    return IOT_ERR_S_SUCCESS;
}

static const SensorOps kx122_accel_ops = {
    .init = kx122_init,
    .io_read_data = kx122_accel_io_read_data,
    .control = kx122_accel_control,
};

const SensorHardWareInfo kx122_hw_info = {
    .i2c_dev = G_SENSOR_I2C_INDEX,
    .slave_addr = KX122_FORWARD_SLAVE_ADDR,
    .pin_conf_index = 0,
    .gpio_irq_1 = KX122_UNUSED_GPIO,
    .gpio_irq_2 = KX122_UNUSED_GPIO,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = KX122_FIFO_MAX,
    .chip_id = KX122_WHO_AM_I_ID,
};

static SensorInfo kx122_accel_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = GSENSOR_FIFO_WATER_MARK_LEVEL_10,
    .work_mode = SENSOR_FIFO_POLLING,
    .sample_range = SAMPLE_RANGE_8G,
    .senstive = 8192,
    .hardware_info = &kx122_hw_info,
};

SensorDevice kx122_accel_sensor = {
    .ops = &kx122_accel_ops,
    .name = "kx122_accel",
    .tag = TAG_PPG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_PPG_ACCEL_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &kx122_accel_info,
    .polling_timer = NULL,
    .polling_period = KX122_DEFAULT_POLLING_PERIOD_MS,
    .polling_timer_callback = NULL,
    .hardware_info = NULL,
};

#endif /* USE_PPG_ACCEL_KX122 */
