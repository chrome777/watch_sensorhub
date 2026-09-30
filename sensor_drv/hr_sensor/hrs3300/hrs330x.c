#include <stdio.h>
#include <stdbool.h>

/*//////////////////////////// */
#include "hrs330x.h"

#ifdef USE_HR_SENSOR_HRS3300

/* #include "hrs3300_reg_init.h" */
/*//////////////////////////// */
/*#define GSENSER_DATA */

/* hrs3300 customer config */
const uint8_t hrs3300_bp_timeout_grade = 0;     /* max 15 */
const uint8_t hrs3300_agc_init_stage = 0x04;    /* init AGC state */
const uint8_t hrs3300_bp_power_grade = 0;
const uint8_t hrs3300_accurate_first_shot = 0;
const uint8_t hrs3300_up_factor = 3;
const uint8_t hrs3300_up_shift = 2;
const uint16_t hrs3300_AMP_LTH = 120;
const uint16_t hrs3300_hr_AMP_LTH = 150;
const uint16_t hrs3300_hr_PVAR_LTH = 10;
/* hrs3300 customer config end */

/*20161117 added by ericy for "low power in no_touch state" */
static bool hrs3300_power_up_flg = 0;
uint8_t reg_0x7f;
uint8_t reg_0x80;
uint8_t reg_0x81;
uint8_t reg_0x82;

const uint8_t init_register_array[][2] = {
    /*{0x01, 0xd0}, //11010000  bit[7]=1,HRS enable;bit[6:4]=101,wait time=50ms,bit[3]=0,LED DRIVE=22 mA */
    /*{0x01, 0xf0}, //11010000  bit[7]=1,HRS enable;bit[6:4]=101,wait time=50ms,bit[3]=0,LED DRIVE=22 mA v13.05 */
    { 0x0c, 0x4e }, /*00001110  bit[6]=0,LED DRIVE=22mA;bit[5]=0,sleep mode;p_pulse=1110,duty=50% */
    { 0x16, 0x78 }, /*01111000  bits[7:4]=0111,HRS 15bits */
    { 0x17, 0x0d }, /*00001101  bits[7:5]=011,HRS gain 16*;bit[1]=0,HRS data=AD0 */
    { 0x02, 0x00 },
    { 0x03, 0x00 },
    { 0x04, 0x00 },
    { 0x05, 0x00 },
    { 0x06, 0x00 },
    { 0x07, 0x00 },
    { 0x0b, 0x00 },
    { 0x0c, 0x6e },
};

#define INIT_ARRAY_SIZE (sizeof(init_register_array) / sizeof(init_register_array[0]))

bool Hrs3300_write_reg(uint8_t addr, uint8_t data)
{
    return hrs330x_i2c_write_reg(addr, data);
}

uint8_t Hrs3300_read_reg(uint8_t addr)
{
    uint8_t data_buf;

    hrs330x_i2c_read_reg(addr, &data_buf);

    return data_buf;
}

/* get ppg data */
uint16_t Hrs330x_read_hrs(void)
{
    uint8_t databuf[3] = { 0 };
    uint16_t data = 0;

    hrs330x_i2c_read_reg(0x09, &databuf[0]);    /* addr09, bit */
    hrs330x_i2c_read_reg(0x0a, &databuf[1]);    /* addr0a, bit */
    hrs330x_i2c_read_reg(0x0f, &databuf[2]);    /* addr0f, bit */

    data = ((databuf[0] << 8) | ((databuf[1] & 0x0F) << 4) | (databuf[2] & 0x0F));

    return data;
}

uint16_t Hrs330x_read_als(void)
{
    uint8_t databuf[3] = { 0 };
    uint16_t data = 0;

    hrs330x_i2c_read_reg(0x08, &databuf[0]);    /* addr09, bit [10:3] */
    hrs330x_i2c_read_reg(0x0d, &databuf[1]);    /* addr0a, bit [17:11] */
    hrs330x_i2c_read_reg(0x0e, &databuf[2]);    /* addr0f, bit [2:0] */

    data = ((databuf[0] << 3) | ((databuf[1] & 0x3F) << 11) | (databuf[2] & 0x07));

    if (data > 32767) {
        data = 32767;   /* prevent overflow of other function */
    }

    return data;
}

/* get chip id */
uint8_t HRS330X_hrs_pid(void)
{
    uint8_t pid = 0;

    hrs330x_i2c_read_reg(0x00, &pid);

    return pid;
}

/* chip init */
bool Hrs330x_chip_init(void)
{
    uint16_t i = 0;

    for (i = 0; i < INIT_ARRAY_SIZE; i++) {
        if (hrs330x_i2c_write_reg(init_register_array[i][0],
                                  init_register_array[i][1]) != 0) {
            return false;
        }
    }

    /*20161117 added by ericy for "low power in no_touch state" */
    if (0 == hrs3300_power_up_flg) {
        hrs330x_i2c_read_reg(0x7f, &reg_0x7f);
        hrs330x_i2c_read_reg(0x80, &reg_0x80);
        hrs330x_i2c_read_reg(0x81, &reg_0x81);
        hrs330x_i2c_read_reg(0x82, &reg_0x82);
        hrs3300_power_up_flg = 1;
        printf("%s: %#02x-%#02x-%#02x-%#02x", __FUNCTION__, reg_0x7f, reg_0x80, reg_0x81, reg_0x82);
    }

    return true;
}

/* enable chip, before measure */
void Hrs3300_chip_enable(void)
{
    hrs330x_i2c_write_reg(0x16, 0x78);
    hrs330x_i2c_write_reg(0x01, 0xd0);
    hrs330x_i2c_write_reg(0x0c, 0x2e);

    return;
}

/* disable chip, sensor enter sleep */
void Hrs3300_chip_disable(void)
{
    hrs330x_i2c_write_reg(0x01, 0x08);
    hrs330x_i2c_write_reg(0x0c, 0x4e);

    return;
}

#endif
