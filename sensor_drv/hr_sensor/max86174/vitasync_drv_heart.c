#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "vitasync_drv_heart.h"
#include <string.h>
#include "MAX86174.h"
#include "kx122_drv.h"
#include "sensor_board_api.h"

#if defined(VITASYNC_HEART_CHIP_86181)
#error "vitasync_drv_heart.c is the MAX86174 driver; do not compile it with SM_PLAT_PPG_CHIP_86181=1"
#endif

/* ============================================================================
 * MAX86174 专用：寄存器地址、位域宏、默认值（仅本文件可见）
 * ============================================================================
 */

#ifndef BIT
#define BIT(n)                           (1U << (n))
#endif

/* I2C device identifiers */
#define VITASYNC_HEARTL_I2C_ADDRESS      (0x6AU)
#define VITASYNC_HEARTH_I2C_ADDRESS      (0x6BU)
#define VITASYNC_HEART_ID                (0x40U)
#define VITASYNC_HEART_REG_CHIP_ID       (0xFFU)
#define VITASYNC_HEART_REG_00            (0x00U)

/* System control registers */
#define SMSTEM_SYNC                      (0x11U)
#define ADDR_REG_SYS_CONFIG_2            (0x12U)
#define ADDR_REG_PHOTO_DIODE_BIAS        (0x15U)
#define ADDR_REG_PIN_FUNCTIONAL_CONFIG   (0x16U)

/* FIFO / frame rate */
#define VITASYNC_HEART_FIFO_CONFIG       (0x09U)
#define VITASYNC_HEART_FIFO_FLUSH        BIT(4)
#define VITASYNC_FR_CLOCK_DIVIDER_MSB    (0x1BU)
#define VITASYNC_FR_CLOCK_DIVIDER_LSB    (0x1CU)
#define VITASYNC_HEART_FIFO_CONFIG_1     (0x08U)
#define VITASYNC_HEART_FIFO_DATA_REG     (0x07U)
#define UINT8_MODULO                     (256U)

/* Frame clock */
#define VITASYNC_PRIMARY_OSCILLATOR_FREQ  32768U

/* MEAS register map (stride = 8 bytes) */
#define MEAS1_SELECT                     (0x20U)
#define MEAS1_CONFIGURATION              (0x21U)
#define MEAS1_CONFIGURATION2             (0x22U)
#define MEAS1_CONFIGURATION3             (0x23U)
#define LEDA_CURRENT                     (0x25U)
#define MEAS2_SELECT                     (0x28U)
#define MEAS2_CURRENT                    (0x2DU)
#define MEAS3_SELECT                     (0x30U)
#define MEAS3_CURRENT                    (0x35U)
#define MEAS_CFG_ADDR(base, ox, ix)      ((uint8_t)((base) + 8U*(ox) + (ix)))

/* MEAS CONFIGURATION1 bit fields */
#define MEAS_PDSEL_MASK                  (0xC0U)
#define MEAS_TINT_MASK                   (0x38U)
#define MEAS_AVER_MASK                   (0x07U)
#define MEAS_PDSEL_SHIFT                 (6U)
#define MEAS_PDSEL(v)                    ((uint8_t)(((v) << MEAS_PDSEL_SHIFT) & MEAS_PDSEL_MASK))
#define MEAS_AVER(v)                     ((uint8_t)((v) & MEAS_AVER_MASK))
#define MEAS_PDSEL_VALUE                 (2U)
#define MEAS_AVER_VALUE                  (1U)

/* MEASx SELECT/CONFIG defaults */
#define MEAS_SELECT_DEFAULT_DRVB_DRVA_LED3  (0x0AU)
#define MEAS_CONFIG2_DEFAULT                (0x3FU)
#define MEAS_CONFIG3_DEFAULT                (0xF8U)
#define MEAS2_DRVA_SEL_LED1                 (0x00U)
#define MEAS3_DRVA_SEL_LED2                 (0x01U)

/* Interrupt control */
#define INTERRUPT_ENABLE                 (0x58U)
#define INTERRUPT_ENABLE_DISABLE_BIT7    (0U)

/* SMSTEM_SYNC helpers */
#define SMSTEM_SYNC_BIT_START            (1U)
#define SMSTEM_SYNC_CMD_TRIGGER          (1U)
#define SMSTEM_SYNC_CMD_START            (BIT(SMSTEM_SYNC_BIT_START))
#define SMSTEM_SYNC_CMD_START_CFG        (SMSTEM_SYNC_CMD_START)

/* PD / channel enable */
#define VITASYNC_PD_STATUS_REG           SMSTEM_SYNC
#define VITASYNC_PD_STATUS_MASK          (0x0CU)
#define VITASYNC_CH_EN_REG               ADDR_REG_SYS_CONFIG_2
#define VITASYNC_NUM_MEAS_CHANNELS       (6U)

/* 86174 系统配置 0x12 寄存器映射（只在本文件使用） */
typedef union
{
    struct
    {
        uint8_t MEAS1_EN : 1;
        uint8_t MEAS2_EN : 1;
        uint8_t MEAS3_EN : 1;
        uint8_t MEAS4_EN : 1;
        uint8_t MEAS5_EN : 1;
        uint8_t MEAS6_EN : 1;
        uint8_t rsv     : 2;
    } bits;
    uint8_t byte;
} vitasync_heart_system_config_t;

/* 86174 内部函数前向声明（仅在本文件内调用） */
static int vitasync_heart_check_interface(void);
static void vitasync_heart_intb_config(void);
static void vitasync_heart_setpa(void);
static void vitasync_heart_set_dark_noise_test(void);
static void vitasync_heart_set_white_card_test(uint8_t green_value, uint8_t red_value, uint8_t ir_value);
static void vitasync_heart_set_crosstalk_test(void);

/* 86174 需要对外的函数（声明仍保留，调用方通过 .h 中的公共 API 间接使用） */
uint32_t vitasync_heart_readreg(uint8_t reg, uint8_t len);
void     vitasync_heart_writereg(uint8_t *val);
void     vitasync_heart_flush_fifo(void);
void     vitasync_heart_setfs(uint16_t fps);
void     vitasync_heart_write_init_regs(uint8_t green_value, uint8_t red_value, uint8_t ir_value);
void     vitasync_heart_start(void);
void     vitasync_heart_stop(void);
void     vitasync_heart_set_fifo_afull(uint8_t val);
uint8_t  vitasync_heart_get_num_photodiodes(void);
uint8_t  vitasync_heart_get_num_channels(void);
void     vitasync_heart_read_reg_block(uint8_t *buf, uint8_t startReg, uint8_t len);
void     vitasync_heart_set_led_enable(uint8_t meas_1, uint8_t meas_2, uint8_t meas_3,
                                       uint8_t meas_4, uint8_t meas_5, uint8_t meas_6);
uint32_t vitasync_heart_get_samplerate(void);
static bool g_vitasync_heart_usespi;
static uint8_t g_vitasync_heart_slaveaddress;
static vitasync_heart_mode_set_t g_heart_mode = HEART_MODE_NORMAL;
static vitasync_heart_led_level_t g_heart_led_level = {
    HEART_LED_DEFAULT_GREEN,
    HEART_LED_DEFAULT_RED,
    HEART_LED_DEFAULT_IR
};

/* 86174 FIFO tag → service logical channel 映射表。
 * 放文件作用域，避免某些 IntelliSense 解析器在函数内 designated-initializer
 * 之后把后续局部变量标记为"未定义"。 */
static const int8_t s_tag_to_ch_86174[16] = {
    [0x0] = 0,   /* M1 PPG1 -> Green-PD1 */
    [0x1] = 2,   /* M2 PPG1 -> Red-PD1   */
    [0x2] = 4,   /* M3 PPG1 -> IR-PD1    */
    [0x3] = -1,
    [0x4] = -1,
    [0x5] = -1,
    [0x6] = 1,   /* M1 PPG2 -> Green-PD2 */
    [0x7] = 3,   /* M2 PPG2 -> Red-PD2   */
    [0x8] = 5,   /* M3 PPG2 -> IR-PD2    */
    [0x9] = -1,
    [0xA] = -1,
    [0xB] = -1,
    [0xC] = -1,  /* DARK    */
    [0xD] = -1,  /* ALC OVF */
    [0xE] = -1,  /* EXP OVF */
    [0xF] = -1,  /* marker / invalid */
};

static void hal_i2c_simple_recv(int i2c_dev, uint8_t slave_addr, uint8_t *reg, uint8_t rg_len, uint8_t *rx_buf, size_t rx_len)
{
    max86174_i2c_read(slave_addr, *reg, rx_buf, rx_len);
}

static void hal_i2c_simple_send(int i2c_dev, uint8_t slave_addr, uint8_t *tx_buf, size_t tx_len)
{
    max86174_i2c_write(slave_addr, *tx_buf, tx_buf + 1, tx_len - 1);
}

vitasync_heart_led_level_t vitasync_heart_led_level_get(void)
{
    return g_heart_led_level;
}

void vitasync_heart_led_level_set(vitasync_heart_led_level_t level)
{
    g_heart_led_level.green_led_strength = level.green_led_strength;
    g_heart_led_level.red_led_strength   = level.red_led_strength;
    g_heart_led_level.ir_led_strength    = level.ir_led_strength;
}

void vitasync_heart_set_mode(vitasync_heart_mode_set_t mode)
{
    g_heart_mode = mode;
}

vitasync_heart_mode_set_t vitasync_heart_get_mode(void)
{
    return g_heart_mode;
}
#if 0
static const struct HAL_IOMUX_PIN_FUNCTION_MAP vitasync_heart_vldo_io_pin[1] =
{
    {HAL_IOMUX_PIN_P3_0, HAL_IOMUX_FUNC_AS_GPIO, HAL_IOMUX_PIN_VOLTAGE_VIO, HAL_IOMUX_PIN_NOPULL},
};

uint32_t vitasync_heart_vldo_pin_init(void)
{
    int32_t ret = 0;
    //io init, ldo init in mcu.
    ret = hal_iomux_init(vitasync_heart_vldo_io_pin, ARRAY_SIZE(vitasync_heart_vldo_io_pin));

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] gh_rest_init failed! Ret=%d\n", __func__, ret);
        return ret;
    } else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s] gh_rest_init OK!", __func__);
    }

    return 0;
}


uint32_t vitasync_heart_vldo_pin_ctrl(uint8_t level)
{
    if (level == true) {
        hal_gpio_pin_set_dir(vitasync_heart_vldo_io_pin[0].pin, HAL_GPIO_DIR_OUT, 1);
    } else if(level == false) {
        hal_gpio_pin_set_dir(vitasync_heart_vldo_io_pin[0].pin, HAL_GPIO_DIR_OUT, 0);
    } else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] Wrong Input!\n", __func__);
    }

    return 0;
}
#endif

/*
    @brief Detect MAX86174 sensor model and automatically configure I2C slave address
*/
static int vitasync_heart_check_interface(void)
{
    uint8_t tx_buf[2];
    uint8_t rx_buf[3];
    memset(rx_buf, 0, sizeof(rx_buf));
    g_vitasync_heart_usespi = false;
    tx_buf[0] = VITASYNC_HEART_REG_CHIP_ID;
    hal_i2c_simple_recv(HEART_I2C_ID,VITASYNC_HEARTL_I2C_ADDRESS,tx_buf,1,rx_buf,1);
    g_vitasync_heart_slaveaddress = rx_buf[0]==VITASYNC_HEART_ID ? VITASYNC_HEARTL_I2C_ADDRESS : VITASYNC_HEARTH_I2C_ADDRESS;
    if (g_vitasync_heart_slaveaddress != VITASYNC_HEARTL_I2C_ADDRESS) {
        hal_i2c_simple_recv(HEART_I2C_ID,g_vitasync_heart_slaveaddress,tx_buf,1,rx_buf,1);
        if (rx_buf[0] != VITASYNC_HEART_ID) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "max86174 read chip id : 0x%x, fail.\n", rx_buf[0]);
            return -1;
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "max86174 slave addr:0x%x, read chip id:0x%x, succses!\n", g_vitasync_heart_slaveaddress, rx_buf[0]);
    return 0;
}

int vitasync_check_chip_id(void)
{
    return vitasync_heart_check_interface();
}

/*
    @brief Flush the FIFO
*/
void vitasync_heart_flush_fifo(void)
{
    uint8_t tx_buf[2];
    uint8_t val;

    tx_buf[0] = 0x09;
    val = (uint8_t)vitasync_heart_readreg(tx_buf[0], 1);
    tx_buf[1] = val|VITASYNC_HEART_FIFO_FLUSH;
    vitasync_heart_writereg(tx_buf);
}

void vitasync_heart_writereg(uint8_t *val)
{
    uint8_t tx_buf[3];
    tx_buf[0] = val[0];
    tx_buf[1] = val[1];
    hal_i2c_simple_send(HEART_I2C_ID,g_vitasync_heart_slaveaddress,tx_buf,2);
}


uint32_t vitasync_heart_readreg(uint8_t reg, uint8_t len)    // len<=4
{
    uint32_t readVal=0;
    uint8_t tx_buf[2];
    uint8_t rx_buf[6];
    uint8_t ix;
    memset(rx_buf, 0, sizeof(rx_buf));
    tx_buf[0] = reg;
    hal_i2c_simple_recv(HEART_I2C_ID,g_vitasync_heart_slaveaddress, tx_buf, 1, rx_buf, len);
    for (ix=0; ix<len; ix++)
        readVal|=(rx_buf[ix]<<(8*(len-1)-(ix*8)));
    return readVal;
}


/*
    @brief meas1 is green, meas2 is red, meas3 is ir
*/
vitasync_heart_system_config_t g_vitasync_heart_mesa_en;
void vitasync_heart_set_led_enable(uint8_t meas_1, uint8_t meas_2, uint8_t meas_3, uint8_t meas_4, uint8_t meas_5, uint8_t meas_6)
{
    uint8_t tx_buf[2];
    g_vitasync_heart_mesa_en.bits.MEAS1_EN = meas_1;
    g_vitasync_heart_mesa_en.bits.MEAS2_EN = meas_2;
    g_vitasync_heart_mesa_en.bits.MEAS3_EN = meas_3;
    g_vitasync_heart_mesa_en.bits.MEAS4_EN = meas_4;
    g_vitasync_heart_mesa_en.bits.MEAS5_EN = meas_5;
    g_vitasync_heart_mesa_en.bits.MEAS6_EN = meas_6;
    tx_buf[0] = ADDR_REG_SYS_CONFIG_2;
    tx_buf[1] = g_vitasync_heart_mesa_en.byte;
    vitasync_heart_writereg(tx_buf);
}

/*
    @brief tMEASx = [ tinit + MEASx_TINT × (2 × MEASx_AVER + 1) + 2 × MEASx_AVER × MEASx_PD_SETLNG ] × MEASx_EN  470us
    tinit=3*1/32768  MEASx_TINT=117.1 MEASx_AVER=1  MEASx_PD_SETLNG 0x2(16.1) MEASx_EN   1
    Frame Rate= 32768 / 256 ≈ 128fps
*/
void vitasync_heart_setfs(uint16_t fps)
{
    uint8_t tx_buf[2];
    uint16_t gOS63FsDiv = VITASYNC_PRIMARY_OSCILLATOR_FREQ/fps;
    tx_buf[0] = VITASYNC_FR_CLOCK_DIVIDER_MSB;
    tx_buf[1] = (gOS63FsDiv>>8)&0xff;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = VITASYNC_FR_CLOCK_DIVIDER_LSB;
    tx_buf[1] = gOS63FsDiv&0xff;
    vitasync_heart_writereg(tx_buf);
}


float convert_20bit_adc_value(int32_t raw_20bit_value)
{
    float pd_current;
    uint8_t adc_range = 32;

    raw_20bit_value &= (int32_t)ADC20_MASK;

    if ((raw_20bit_value & (int32_t)ADC20_SIGN_BIT) == 0) {
        pd_current = (float)(adc_range * raw_20bit_value) / (float)ADC20_SCALE;
    } else {
        pd_current = (float)(adc_range * (raw_20bit_value - (int32_t)ADC20_FULL_SCALE)) / (float)ADC20_SCALE;
    }

    return pd_current;
}

static void vitasync_heart_setpa(void)
{
    uint8_t tx_buf[2];
    uint8_t ix, ox, val;

    /* set all MEASn_PDSEL for PPG1=PD1 and PPG2=PD2 */
    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION, ox, ix);
            val = (uint8_t)vitasync_heart_readreg(tx_buf[0], 1);

            tx_buf[1] = (val & MEAS_TINT_MASK)
                      | MEAS_PDSEL(MEAS_PDSEL_VALUE)
                      | MEAS_AVER(MEAS_AVER_VALUE);

            vitasync_heart_writereg(tx_buf);
        }
    }

    /* Reconfigure all MEASn Selects: default MEASn_DRVB = MEASn_DRVA = LED3_DRV */
    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_SELECT, ox, ix);
            tx_buf[1] = MEAS_SELECT_DEFAULT_DRVB_DRVA_LED3;
            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION2, ox, ix);
            tx_buf[1] = MEAS_CONFIG2_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION3, ox, ix);
            tx_buf[1] = MEAS_CONFIG3_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    /* LED current */
    tx_buf[0] = LEDA_CURRENT;
    tx_buf[1] = HEART_LED_DEFAULT_GREEN;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS2_CURRENT;
    tx_buf[1] = HEART_LED_DEFAULT_RED;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS3_CURRENT;
    tx_buf[1] = HEART_LED_DEFAULT_IR;
    vitasync_heart_writereg(tx_buf);

    /* MEAS2 DRVA -> LED1 (red) */
    tx_buf[0] = MEAS2_SELECT;
    tx_buf[1] = MEAS2_DRVA_SEL_LED1;
    vitasync_heart_writereg(tx_buf);

    /* MEAS3 DRVA -> LED2 (IR) */
    tx_buf[0] = MEAS3_SELECT;
    tx_buf[1] = MEAS3_DRVA_SEL_LED2;
    vitasync_heart_writereg(tx_buf);
}


static void vitasync_heart_set_dark_noise_test(void)
{
    uint8_t tx_buf[2];
    uint8_t ix, ox, val;

    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION, ox, ix);
            val = (uint8_t)vitasync_heart_readreg(tx_buf[0], 1);

            tx_buf[1] = (val & MEAS_TINT_MASK)
                      | MEAS_PDSEL(MEAS_PDSEL_VALUE)
                      | MEAS_AVER(0U);

            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_SELECT, ox, ix);
            tx_buf[1] = MEAS_SELECT_DEFAULT_DRVB_DRVA_LED3;
            vitasync_heart_writereg(tx_buf);
        }
    }

    /* range 128mA */
    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION2, ox, ix);
            tx_buf[1] = MEAS_CONFIG2_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION3, ox, ix);
            tx_buf[1] = MEAS_CONFIG3_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    /* LED current = 0 */
    tx_buf[0] = LEDA_CURRENT;
    tx_buf[1] = HEART_LED_DARK_GREEN;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS2_CURRENT;
    tx_buf[1] = HEART_LED_DARK_RED;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS3_CURRENT;
    tx_buf[1] = HEART_LED_DARK_IR;
    vitasync_heart_writereg(tx_buf);

    /* DRVA */
    tx_buf[0] = MEAS2_SELECT;
    tx_buf[1] = MEAS2_DRVA_SEL_LED1;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS3_SELECT;
    tx_buf[1] = MEAS3_DRVA_SEL_LED2;
    vitasync_heart_writereg(tx_buf);
}


static void vitasync_heart_set_white_card_test(uint8_t green_value, uint8_t red_value, uint8_t ir_value)
{
    uint8_t tx_buf[2];
    uint8_t ix, ox, val;

    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION, ox, ix);
            val = (uint8_t)vitasync_heart_readreg(tx_buf[0], 1);

            tx_buf[1] = (val & MEAS_TINT_MASK)
                      | MEAS_PDSEL(MEAS_PDSEL_VALUE)
                      | MEAS_AVER(0U);

            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_SELECT, ox, ix);
            tx_buf[1] = MEAS_SELECT_DEFAULT_DRVB_DRVA_LED3;
            vitasync_heart_writereg(tx_buf);
        }
    }

    /* range 128mA */
    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION2, ox, ix);
            tx_buf[1] = MEAS_CONFIG2_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION3, ox, ix);
            tx_buf[1] = MEAS_CONFIG3_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    tx_buf[0] = LEDA_CURRENT;
    tx_buf[1] = green_value;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS2_CURRENT;
    tx_buf[1] = red_value;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS3_CURRENT;
    tx_buf[1] = ir_value;
    vitasync_heart_writereg(tx_buf);

    /* DRVA */
    tx_buf[0] = MEAS2_SELECT;
    tx_buf[1] = MEAS2_DRVA_SEL_LED1;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS3_SELECT;
    tx_buf[1] = MEAS3_DRVA_SEL_LED2;
    vitasync_heart_writereg(tx_buf);
}

static void vitasync_heart_set_crosstalk_test(void)
{
    uint8_t tx_buf[2];
    uint8_t ix, ox, val;

    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION, ox, ix);
            val = (uint8_t)vitasync_heart_readreg(tx_buf[0], 1);

            tx_buf[1] = (val & MEAS_TINT_MASK)
                      | MEAS_PDSEL(MEAS_PDSEL_VALUE)
                      | MEAS_AVER(0U);

            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 6; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_SELECT, ox, ix);
            tx_buf[1] = MEAS_SELECT_DEFAULT_DRVB_DRVA_LED3;
            vitasync_heart_writereg(tx_buf);
        }
    }

    /* range 128mA */
    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION2, ox, ix);
            tx_buf[1] = MEAS_CONFIG2_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    for (ox = 0; ox < 3; ox++)
    {
        for (ix = 0; ix < 1; ix++)
        {
            tx_buf[0] = MEAS_CFG_ADDR(MEAS1_CONFIGURATION3, ox, ix);
            tx_buf[1] = MEAS_CONFIG3_DEFAULT;
            vitasync_heart_writereg(tx_buf);
        }
    }

    /* Crosstalk：LED Crosstalk */
    tx_buf[0] = LEDA_CURRENT;
    tx_buf[1] = HEART_LED_CROSSTALK_GREEN;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS2_CURRENT;
    tx_buf[1] = HEART_LED_CROSSTALK_RED;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS3_CURRENT;
    tx_buf[1] = HEART_LED_CROSSTALK_IR;
    vitasync_heart_writereg(tx_buf);

    /* DRVA */
    tx_buf[0] = MEAS2_SELECT;
    tx_buf[1] = MEAS2_DRVA_SEL_LED1;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = MEAS3_SELECT;
    tx_buf[1] = MEAS3_DRVA_SEL_LED2;
    vitasync_heart_writereg(tx_buf);
}



void vitasync_heart_write_init_regs(uint8_t green_value,uint8_t red_value,uint8_t ir_value)
{
    switch (g_heart_mode) {
        case HEART_MODE_NORMAL:
            vitasync_heart_setpa();
            break;
        case HEART_MODE_DARK_NOISE:
            vitasync_heart_set_dark_noise_test();
            break;

        case HEART_MODE_WHITE_CARD:
            vitasync_heart_set_white_card_test(green_value,red_value,ir_value);
            break;

        case HEART_MODE_CROSSTALK:
            vitasync_heart_set_crosstalk_test();
            break;

        default:
            g_heart_mode = HEART_MODE_NORMAL;
            vitasync_heart_setpa();
            break;
    }
/*
 * 单meas slot一次硬件测量时间475us, 使能meas1-3. 475 * 3 = 1425us.
 * fps 25, div = (32768 / 25 = 1310), 帧周期 = 1310 / 32768 = 399780us = 39.9ms.
 * 采样数据 (meas1-3)*(PD1+2)*(32768/1310) = 3*2*(32768/1310) = 150个点/s.
 */
    vitasync_heart_setfs(25);    //25hz
}

void vitasync_heart_init(void)
{
    uint8_t tx_buf[2];

//    vitasync_heart_check_interface();

    tx_buf[0] = SMSTEM_SYNC;
    tx_buf[1] = SMSTEM_SYNC_CMD_TRIGGER;
    vitasync_heart_writereg(tx_buf);

    while (vitasync_heart_readreg(tx_buf[0], 1));

    vitasync_heart_readreg(VITASYNC_HEART_REG_00, 2);

    tx_buf[0] = SMSTEM_SYNC;
    tx_buf[1] = SMSTEM_SYNC_CMD_START_CFG;
    vitasync_heart_writereg(tx_buf);

    tx_buf[0] = INTERRUPT_ENABLE;
    tx_buf[1] = INTERRUPT_ENABLE_DISABLE_BIT7;
    vitasync_heart_writereg(tx_buf);

    vitasync_heart_write_init_regs(g_heart_led_level.green_led_strength,
                                   g_heart_led_level.red_led_strength,
                                   g_heart_led_level.ir_led_strength);
}


int vitasync_heart_gsensor_open(void)
{
    int ret = -1;
#if 0
    /* Configure I2C bus for the heart sensor */
    struct HAL_I2C_CONFIG_T config = {
        .mode      = HAL_I2C_API_MODE_SIMPLE,
        .use_dma   = VITASYNC_HEART_I2C_USE_DMA,
        .use_sync  = VITASYNC_HEART_I2C_USE_SYNC,
        .speed     = VITASYNC_HEART_I2C_SPEED_HZ,
        .as_master = VITASYNC_HEART_I2C_AS_MASTER,
    };

    ret = hal_i2c_open(HEART_I2C_ID, &config);
#endif
    SensorDevice *dev = get_sensor_device(TAG_PPG_ACCEL);
    if (dev) {
        bool sync_enable = true;
        ret = sensor_control(dev, SENSOR_CTRL_PPG_SYNC_ENABLE, &sync_enable);
    }

    return ret;
}

int vitasync_heart_gsensor_close(void)
{
    int ret = -1;
    SensorDevice *dev = get_sensor_device(TAG_PPG_ACCEL);
    if (dev) {
        bool sync_enable = false;
        ret = sensor_control(dev, SENSOR_CTRL_PPG_SYNC_ENABLE, &sync_enable);
    }

    return ret;
}

int vitasync_heart_gsensor_read(float (*imuCountArr)[VITASYNC_SENSOR_CH])
{
    int ret = 0;
    SensorDevice *dev = get_sensor_device(TAG_PPG_ACCEL);
    if (dev) {
        sensor_take_mutex(&dev->mutex);
        dev->new_timestamp = sensor_get_ms();
        ret = dev->ops->io_read_data(dev);
        if (!ret && dev->data_len) {
            for (int i = 0; i < dev->data_len; i++) {
                struct sensor_dat_point_t *data = (struct sensor_dat_point_t *)dev->data_buf;
                imuCountArr[i][0] = data->x;
                imuCountArr[i][1] = data->y;
                imuCountArr[i][2] = data->z;
                data++;
            }
            ret = dev->data_len;
        }
        else {
            ret = 0;
        }
        sensor_release_mutex(&dev->mutex);
    }

    return ret;
}

void vitasync_heart_start(void)
{
    uint8_t tx_buf[2];
    uint8_t val;

    tx_buf[0] = SMSTEM_SYNC;
    val = (uint8_t)vitasync_heart_readreg(tx_buf[0], 1);

    /* Clear bit1 */
    tx_buf[1] = (uint8_t)(val & (uint8_t)~SMSTEM_SYNC_CMD_START);
    vitasync_heart_writereg(tx_buf);
}

void vitasync_heart_stop(void)
{
    uint8_t tx_buf[2];
    uint8_t val;

    tx_buf[0] = SMSTEM_SYNC;
    val = (uint8_t)vitasync_heart_readreg(tx_buf[0], 1);

    /* Set bit1 */
    tx_buf[1] = (uint8_t)(val | SMSTEM_SYNC_CMD_START);
    vitasync_heart_writereg(tx_buf);
}


uint8_t vitasync_heart_get_num_photodiodes(void)
{
    uint8_t reg;

    reg = (uint8_t)vitasync_heart_readreg(VITASYNC_PD_STATUS_REG, 1);

    /* The user should not power down both PDs.
     * If the PD status bits are non-zero, assume only one photodiode is enabled;
     * otherwise assume both photodiodes are enabled.
     */
    return (reg & VITASYNC_PD_STATUS_MASK) ? 1U : 2U;
}


uint8_t vitasync_heart_get_num_channels(void)
{
    uint32_t val;
    uint8_t ix, num = 0;

    val = vitasync_heart_readreg(VITASYNC_CH_EN_REG, 1);

    /* Count how many MEAS channels (MEAS1..MEAS6) are enabled */
    for (ix = 0; ix < VITASYNC_NUM_MEAS_CHANNELS; ix++)
    {
        num += (uint8_t)((val >> ix) & 1U);
    }

    return num;
}

void vitasync_heart_set_fifo_afull(uint8_t val)
{
    uint8_t tx_buf[2];

    tx_buf[0] = VITASYNC_HEART_FIFO_CONFIG_1;

    /* In your original code: threshold = 256 - val (8-bit wrap-around) */
    tx_buf[1] = (uint8_t)(UINT8_MODULO - (uint16_t)val);

    vitasync_heart_writereg(tx_buf);
}

void vitasync_heart_read_data(uint8_t *buf, uint16_t len)
{
    uint8_t reg = VITASYNC_HEART_FIFO_DATA_REG;

    /* Read FIFO data stream starting from FIFO Data Register (0x07) */
    hal_i2c_simple_recv(HEART_I2C_ID,
                        g_vitasync_heart_slaveaddress,
                        &reg, 1,
                        buf, len);
}

static void vitasync_heart_intb_config(void)
{
    uint8_t tx_buf[2];

    tx_buf[0] = ADDR_REG_PIN_FUNCTIONAL_CONFIG;
    tx_buf[1] = (0x01 << 1) | 0x0;
    vitasync_heart_writereg(tx_buf);

    //high active
    tx_buf[0] = OUTPUT_PIN_CONFIGURATION_REGISTER;
    tx_buf[1] = (0x01 << INTB_OCFG_SHIFT);
    vitasync_heart_writereg(tx_buf);
}

static void vitasync_output_pin_config(void)
{
    uint8_t val[2];
    uint8_t pin = (uint8_t)vitasync_heart_readreg(OUTPUT_PIN_CONFIGURATION_REGISTER, 1);
    pin &= (~(1 << TRIGLED4_SEL_SHIFT));
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "max86174 reg:0x%x pin config:0x%x\n", OUTPUT_PIN_CONFIGURATION_REGISTER, pin);
    val[0] = OUTPUT_PIN_CONFIGURATION_REGISTER;
    val[1] = pin;
    vitasync_heart_writereg(val);
}

static void vitasync_system_config_1_config(void)
{
    uint8_t val[2];
    uint8_t config = (uint8_t)vitasync_heart_readreg(SYSTEM_CONFIGURATION_1_REGISTER, 1);
    config |= SYNC_MODE_MASK;
    config &= (0x1 << SYNC_MODE_SHIFT);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "max86174 reg:0x%x system config 1 config:0x%x\n", SYSTEM_CONFIGURATION_1_REGISTER, config);
    val[0] = SYSTEM_CONFIGURATION_1_REGISTER;
    val[1] = config;
    vitasync_heart_writereg(val);
}

static void vitasync_pin_func_config(uint8_t active_high)
{
    uint8_t val[2];
    uint8_t config = (uint8_t)vitasync_heart_readreg(PIN_FUNCTIONAL_CONFIGURATION_REGISTER, 1);
    config |= TRIG_ICFG_MASK;
    config &= (active_high << TRIG_ICFG_SHIFT);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "max86174 reg:0x%x pin func config:0x%x\n", PIN_FUNCTIONAL_CONFIGURATION_REGISTER, config);
    val[0] = PIN_FUNCTIONAL_CONFIGURATION_REGISTER;
    val[1] = config;
    vitasync_heart_writereg(val);
}

int vitasync_heart_init_from_datasheet(vitasync_heart_config_led_t *measx_cfg)
{
#if 0
    vitasync_heart_vldo_pin_init();
    osal_delay(1);
    vitasync_heart_vldo_pin_ctrl(true);
#endif
    uint32_t ret = 0;
//  gsensor open when hr request, first open hr, second open gsensor, hr no measure when no trig.
//    ret = vitasync_heart_gsensor_open();
    if (ret != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "vitasync_heart_gsensor_open open fail");
        return ret;
    }
    uint8_t tx_buf[2];
//    vitasync_heart_check_interface();
    tx_buf[0] = 0x11;
    tx_buf[1] = 1;
    vitasync_heart_writereg(tx_buf);
    while (vitasync_heart_readreg(tx_buf[0], 1));//复位
    
    vitasync_heart_readreg(0x00, 1);
    vitasync_heart_readreg(0x01, 1);

    vitasync_heart_intb_config();
#if VITASYNC_TRIG_MODE
    //trig config
    //0x17, bit0, TRIGLED4_SEL = 0, C2 作为 TRIG 输入.
    vitasync_output_pin_config();
    //0x11, bit5-4, SYNC_MODE = 1, 外部脉冲启动一帧测量.
    vitasync_system_config_1_config();
    //0x16, bit0, TRIG_ICFG, 选择上升沿或下降沿, 必须与 KX122 INT2 的极性一致. 若 KX122 输出 高有效脉冲, 通常设为上升沿触发.
    SensorDevice *dev = get_sensor_device(TAG_PPG_ACCEL);
    if (dev) {
        kx122_ppg_sync_status_t kx122;
        sensor_control(dev, SENSOR_CTRL_PPG_SYNC_STATUS, &kx122);
        vitasync_pin_func_config((uint8_t)(kx122.config.active_high));
    }

    tx_buf[0] = 0x58;
    tx_buf[1] = 0x20;
    vitasync_heart_writereg(tx_buf); // FIFO_READY
#else
    tx_buf[0] = 0x08;
    tx_buf[1] = AFE_FIFO_SIZE-NUM_SAMPLES_PER_INT;
    vitasync_heart_writereg(tx_buf);    // FIFO_A_FULL; assert A_FULL on NUM_SAMPLES_PER_INT samples

    tx_buf[0] = 0x58;
    tx_buf[1] = 0x80;
    vitasync_heart_writereg(tx_buf); // A_FULL_EN1; enable interrupt pin on A_FULL assertion
#endif
    tx_buf[0] = 0x11;
    tx_buf[1] = vitasync_heart_readreg(tx_buf[0], 1);
    tx_buf[1] &= 0x7f;
    tx_buf[1] |= 0x02;
    vitasync_heart_writereg(tx_buf);

    // ensure to enable the MCU's interrupt pin before enabling measurements

    vitasync_heart_set_led_enable( measx_cfg->meas1_enable,
                measx_cfg->meas2_enable,
                measx_cfg->meas3_enable,
                measx_cfg->meas4_enable,
                measx_cfg->meas5_enable,
                measx_cfg->meas6_enable);
    vitasync_heart_write_init_regs(g_heart_led_level.green_led_strength,g_heart_led_level.red_led_strength,g_heart_led_level.ir_led_strength);
    vitasync_heart_start();
    vitasync_heart_flush_fifo();

    return 0;
}

uint32_t vitasync_heart_get_samplerate(void)
{
    uint32_t divider = vitasync_heart_readreg(0x1b, 2)&0x3fff;
    return divider;
}

void vitasync_heart_read_reg_block(uint8_t *buf, uint8_t startReg, uint8_t len)
{
    uint8_t tx_buf[2];
    uint8_t rx_buf[2+len];

    tx_buf[0] = startReg;
    tx_buf[1] = 0x80;
    hal_i2c_simple_recv(HEART_I2C_ID, g_vitasync_heart_slaveaddress, tx_buf, 1, rx_buf, len);
    memcpy(buf, rx_buf, len);
}

/* ===================================================================
 * Chip-agnostic helpers (MAX86174 implementation)
 *
 * service 层用这两个函数把芯片差异屏蔽掉。
 * =================================================================== */

/*
 * MAX86174 FIFO_DATA_COUNT 是 9-bit：
 *   0x05 bit7      = COUNT[8]   (MSB)
 *   0x05 bits[6:0] = OVF_COUNTER (7-bit, saturates at 0x7F)
 *   0x06           = COUNT[7:0]
 *
 * OVF_COUNTER 在 FIFO 被读出一笔样本（读指针前进）时由硬件自动清零，
 * 所以这里只做观测日志，不需要主动 flush。datasheet 也建议
 * "should be read immediately before reading the FIFO"。
 *
 * 顺手读 0x00/0x01 清状态位（与原服务层逻辑保持一致）。
 */
uint16_t vitasync_heart_get_fifo_count(void)
{
    (void)vitasync_heart_readreg(0x00, 1);
    (void)vitasync_heart_readreg(0x01, 1);
    uint8_t cnt_h = (uint8_t)vitasync_heart_readreg(0x05, 1);
    uint8_t cnt_l = (uint8_t)vitasync_heart_readreg(0x06, 1);

    uint8_t  ovf   = cnt_h & 0x7F;
    uint16_t count = ((cnt_h & 0x80) ? 0x100u : 0u) | cnt_l;

    if (ovf > 0) {
        /* count 在 FIFO_RO=0（默认）下一定 = 256：满了之后新样本被丢，
         * 老样本保留；OVF 记录被丢的个数。不需要 flush，下一次读 FIFO
         * 时硬件会自动清 OVF。 */
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "MAX86174 FIFO OVF: %u samples lost (count=%u)",
              ovf, count);
    }

    return count;
}

/*
 * 86174 FIFO 样本解析：3 字节 = 4-bit tag + 20-bit signed ADC。
 *
 * Tag 表（datasheet Table 6）：
 *   0..5  = MEAS1..6 PPG1
 *   6..B  = MEAS1..6 PPG2
 *   C     = DARK
 *   D     = ALC OVF
 *   E     = EXP OVF
 *
 * 当前 PCB 约定：MEAS1=Green, MEAS2=Red, MEAS3=IR；
 * 通道索引：0=Green-PD1, 1=Green-PD2, 2=Red-PD1, 3=Red-PD2, 4=IR-PD1, 5=IR-PD2
 */
int vitasync_heart_parse_sample(const uint8_t *raw, int8_t *out_ch, int32_t *out_data)
{
    if (raw == NULL || out_ch == NULL || out_data == NULL) {
        return -1;
    }

    uint8_t  tag       = (raw[0] >> 4) & 0x0F;
    uint32_t data_raw  = ((uint32_t)(raw[0] & 0x0F) << 16)
                       | ((uint32_t)raw[1] << 8)
                       |  (uint32_t)raw[2];

    /* 20-bit sign extend */
    if (data_raw & 0x00080000) {
        data_raw |= 0xFFF00000;
    }

    int8_t ch = s_tag_to_ch_86174[tag];
    if (ch < 0) {
        /* 限流：第 1 次 + 每累计 256 次打一行，避免 600Hz 的洪水日志 */
        static uint32_t s_tag_err_cnt = 0;
        s_tag_err_cnt++;
        if (s_tag_err_cnt == 1u || (s_tag_err_cnt & 0xFFu) == 0u) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] tag err cnt=%u tag=0x%x data=%d",
                  __func__, (unsigned)s_tag_err_cnt, tag, (int)data_raw);
        }
        return -1;
    }

    *out_ch   = ch;
    *out_data = (int32_t)data_raw;
    return 0;
}

int vitasync_drv_heart_close(void)
{
    uint32_t ret = 0;
//  gsensor close when hr release, first close hr, second close gsensor.
//    vitasync_heart_gsensor_close();
    vitasync_heart_stop();
    vitasync_heart_flush_fifo();
#if 0
    ret = hal_i2c_close(HEART_I2C_ID);
#endif
    return ret;
}

void vitasync_heart_set_led_pa_all(uint8_t pa)
{
    (void)pa;
    return;
}