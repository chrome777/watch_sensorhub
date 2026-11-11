
#include <stdlib.h>
/* include Factroy test.h */
#include "pah_815x_factory_test_v1.h"
#include "pah_815x_verify_reg_v1.h"
#include "pah_815x_comm.h"

#define GPIO_INPUT_PIN_INT1 13  /**< Pin number for INT1. */
#define GPIO_INPUT_PIN_INT2 14  /**< Pin number for INT2. */

#define UINT32_FROM_UINT8(data0, data1, data2, data3)   ((uint32_t)((data0 << 0) | (data1 << 8) | (data2 << 16) | (data3 << 24)))

static bool pah_815x_factory_test_led_light_leakage(uint32_t *touch, uint16_t *adc_value_out);
static bool pah_815x_factory_test_Check_Brightness_with_cover(uint32_t *touch, uint16_t *adc_value_out, uint8_t expo_ch_a, uint8_t expo_ch_b, uint8_t expo_ch_c, uint8_t expo_ch_d);
static bool pah_815x_factory_test_Check_Brightness_FPC_Only(uint32_t *touch, uint16_t *adc_value_out);
static bool pah_815x_factory_test_INT(uint16_t *int1_l, uint16_t *int1_h, uint16_t *int2_l, uint16_t *int2_h);

static void pah_815x_startup(void)
{
    pah_815x_comm_write(0x7f, 0x04);    /*bank4 */
    pah_815x_comm_write(0x69, 0x00);    /*0x69:PD_Mode_EnH */
    pah_815x_delay_ms(10);
}

static void pah_815x_reset(void)
{
    pah_815x_comm_write(0x7f, 0x04);  /*bank4 */
/*    pah_815x_comm_write(0x69, 0x00);  //0x69:PD_Mode_EnH */
/*    pah_815x_comm_write(0x64, 0x00);  //0x64:sw_rest */
/*    pah_815x_delay_ms(10); */
}

void pah_815x_read_id(uint8_t *id)
{
    pah_815x_reset();
    pah_815x_startup();
    pah_815x_comm_write(0x7f, 0x02);    /*bank2 */
    pah_815x_comm_read(0x00, id);       /*Product_ID_LB: deault:0x31 */
    uint8_t version = 0;
    pah_815x_comm_read(0x02, &version);
    /*LOG_PRINT("version  0x%x\n",version); */
}

static void pah_815x_powerdown(void)
{
    pah_815x_comm_write(0x7f, 0x04);    /*bank4 */
    pah_815x_comm_write(0x69, 0x01);    /*0x69:PD_Mode_EnH */
    pah_815x_delay_ms(10);
}

/* */
static void pah_815x_device_init(void)  /*REVISE */
{
    pah_815x_comm_write(0x7f, 0x04);    /*bank4 */
    pah_815x_comm_write(0x34, 0x01);    /* */
    pah_815x_powerdown();
}

/* */
static void pah_815x_update_flag(void)
{
    pah_815x_comm_write(0x7f, 0x02);    /*bank2 */
    pah_815x_comm_write(0x7d, 0x01);    /* */
    pah_815x_delay_ms(10);
}

static void pah_815x_start_tg(void)
{
    pah_815x_delay_ms(10);
    pah_815x_comm_write(0x7f, 0x02);    /*bank2 */
    pah_815x_comm_write(0x7c, 0x01);    /*TG enable */
    pah_815x_delay_ms(10);
}

static void pah_815x_expo_update(uint8_t expo_ch_a, uint8_t expo_ch_b, uint8_t expo_ch_c, uint8_t expo_ch_d)
{
    pah_815x_comm_write(0x7f, 0x02);        /*bank2 */
    pah_815x_comm_write(0x31, expo_ch_a);   /*ch_a */
    pah_815x_comm_write(0x1A, expo_ch_b);   /*ch_b */
    pah_815x_comm_write(0x1D, expo_ch_c);   /*ch_c */
    pah_815x_comm_write(0x20, expo_ch_d);   /*ch_a */
}

static void pah_815x_write_reg_array(uint8_t reg_array[][2], uint16_t length)
{
    uint16_t i;

    for (i = 0; i < length; i++) {
        pah_815x_comm_write(reg_array[i][0], reg_array[i][1]);
    }
}

static void pah_815x_get_channel_num(uint8_t reg_array[][2], uint16_t length, uint8_t *channel_en_num, uint8_t *channel_en_bit)
{
    uint16_t i;
    int8_t bank_num = -1;

    for (i = 0; i < length; i++) {
        if ((reg_array[i][0] == 0x7F) && (bank_num != reg_array[i][1])) {
            bank_num = reg_array[i][1];
        }
        if (bank_num == 1) {
            if ((reg_array[i][0] == 0x11) && ((reg_array[i][1] & 0x01) != 0)) {
                *channel_en_bit += 8;
                *channel_en_num += 1;
            }
        }
        else if (bank_num == 2) {
            if ((reg_array[i][0] == 0x51) && ((reg_array[i][1] & 0x01) != 0)) {
                *channel_en_bit += 1;
                *channel_en_num += 1;
            }
            else if ((reg_array[i][0] == 0x5C) && ((reg_array[i][1] & 0x01) != 0)) {
                *channel_en_bit += 2;
                *channel_en_num += 1;
            }
            else if ((reg_array[i][0] == 0x67) && ((reg_array[i][1] & 0x01) != 0)) {
                *channel_en_bit += 4;
                *channel_en_num += 1;
            }
        }
    }
}

static bool pah_815x_factory_test_INT(uint16_t *int1_l, uint16_t *int1_h, uint16_t *int2_l, uint16_t *int2_h)
{
    bool verify_result = true;

    pah_815x_startup();
    pah_815x_write_reg_array(pah_815x_verify_int_test_1_array, sizeof(pah_815x_verify_int_test_1_array) / 2);
    pah_815x_delay_ms(200);
    /**int_l = Get_Voltage(PAH8SERIES_INT_AD,100); */
#if 0
    *int1_l = nrf_gpio_pin_read(GPIO_INPUT_PIN_INT1);
    *int2_h = nrf_gpio_pin_read(GPIO_INPUT_PIN_INT2);

    pah_815x_write_reg_array(pah_815x_verify_int_test_2_array, sizeof(pah_815x_verify_int_test_2_array) / 2);
    pah_815x_delay_ms(200);
    /**int_h = Get_Voltage(PAH8SERIES_INT_AD,100); */
    *int1_h = nrf_gpio_pin_read(GPIO_INPUT_PIN_INT1);
    *int2_l = nrf_gpio_pin_read(GPIO_INPUT_PIN_INT2);
#endif
    LOG_PRINT("INT1-Low  %d\n", *int1_l);
    LOG_PRINT("INT1-High %d\n", *int1_h);
    LOG_PRINT("INT2-Low  %d\n", *int2_l);
    LOG_PRINT("INT2-High %d\n", *int2_h);

    if ((*int1_l == 0) && (*int1_h == 1) && (*int2_l == 0) && (*int2_h == 1)) {
        verify_result = true;
    }
    else {
        verify_result = false;
    }
    pah_815x_comm_write(0x7f, 0x04);    /*bank4 */
    pah_815x_comm_write(0x12, 0x01);    /* */
    pah_815x_comm_write(0x13, 0x02);    /* */

    pah_815x_powerdown();
    return verify_result;
}

static bool pah_815x_factory_test_Check_Brightness_FPC_Only(uint32_t *touch, uint16_t *adc_data)
{
    uint8_t channel_en_bit = 0;
    uint8_t channel_en_num = 0;
    uint8_t i = 0;
    uint8_t j = 0;
    uint16_t adc_value = 0;
    uint16_t adc_value_off = 0;
    uint16_t adc_buf[8] = { 0 };
    uint32_t touch_value = 0;
    uint8_t check_bit = 0;
    bool verify_result = true;

    /*=================================pah815x_verify_init=============================// */
    pah_815x_startup();
    pah_815x_device_init();

    pah_815x_startup();
    pah_815x_get_channel_num(pah_815x_verify_led_brightness_array, sizeof(pah_815x_verify_led_brightness_array) / 2, &channel_en_num, &channel_en_bit);
    pah_815x_write_reg_array(pah_815x_verify_led_brightness_array, sizeof(pah_815x_verify_led_brightness_array) / 2);

    pah_815x_update_flag();

    pah_815x_start_tg();
    pah_815x_delay_ms(120);
    /*============================================================================// */
    pah_815x_comm_write(0x7f, 0x02);  /*bank2 */
    pah_815x_comm_burstread(0x04, (uint8_t *)&touch_value, 2);
    pah_815x_comm_burstread(0x07, (uint8_t *)&adc_buf[0], 2);
    pah_815x_comm_burstread(0x0B, (uint8_t *)&adc_buf[1], 2);
    pah_815x_comm_burstread(0x0F, (uint8_t *)&adc_buf[2], 2);
    pah_815x_comm_burstread(0x09, (uint8_t *)&adc_buf[4], 2);
    pah_815x_comm_burstread(0x0D, (uint8_t *)&adc_buf[5], 2);
    pah_815x_comm_burstread(0x11, (uint8_t *)&adc_buf[6], 2);
    for (i = 0; i < channel_en_num; i++) {
        check_bit = 0;
        do{
            if (PAH_CHECK_BIT(channel_en_bit, j) == 1) {
                adc_value = adc_buf[j];
                adc_data[j] = adc_value;
                adc_value_off = adc_buf[j + 4];
                adc_data[j + 4] = adc_value_off;
                if (Brightness_FPC_Only_Spec[j][0]) {
                    LOG_PRINT("CH %d ,(min ,value,max,off_value,off_value_max))= ( %d ,%d , %d, %d, %d) \n", j, Brightness_FPC_Only_Spec[j][1], adc_value, Brightness_FPC_Only_Spec[j][2], adc_value_off, Brightness_FPC_Only_Spec[j][3]);
                    if ((adc_value > Brightness_FPC_Only_Spec[j][2]) || (adc_value < Brightness_FPC_Only_Spec[j][1]) || (adc_value_off > Brightness_FPC_Only_Spec[j][3])) {
                        verify_result = false;
                    }
                }
                check_bit = 1;
            }
            j++;
        }while (!check_bit);
    }
    *touch = touch_value;

    pah_815x_powerdown();
    return verify_result;
}

static bool pah_815x_factory_test_led_light_leakage(uint32_t *touch, uint16_t *adc_data)
{
    uint8_t channel_en_bit = 0;
    uint8_t channel_en_num = 0;
    uint8_t i = 0;
    uint8_t j = 0;
    uint16_t adc_value = 0;
    uint16_t adc_value_off = 0;
    uint16_t adc_buf[8] = { 0 };
    uint16_t adc_buf_tmp[8] = { 0 };
    uint16_t adc_buf_sum[8] = { 0 };
    uint32_t touch_value = 0;
    uint32_t touch_value_tmp = 0;
    uint32_t touch_value_sum = 0;
    uint8_t check_bit = 0;
    bool verify_result = true;

    uint8_t test_time = 5;

    /*=================================pah_815x_verify_init=============================// */
    pah_815x_startup();
    pah_815x_device_init();

    pah_815x_startup();
    pah_815x_get_channel_num(pah_815x_verify_light_leakage_array, sizeof(pah_815x_verify_light_leakage_array) / 2, &channel_en_num, &channel_en_bit);

    pah_815x_write_reg_array(pah_815x_verify_light_leakage_array, sizeof(pah_815x_verify_light_leakage_array) / 2);

    pah_815x_update_flag();

    pah_815x_start_tg();

    pah_815x_delay_ms(120);
    /*============================================================================// */
    for (i = 0; i < test_time; i++) {
        pah_815x_comm_write(0x7f, 0x02);  /*bank2 */
        pah_815x_comm_burstread(0x04, (uint8_t *)&touch_value_tmp, 2);
        pah_815x_comm_burstread(0x07, (uint8_t *)&adc_buf_tmp[0], 2);
        pah_815x_comm_burstread(0x0B, (uint8_t *)&adc_buf_tmp[1], 2);
        pah_815x_comm_burstread(0x0F, (uint8_t *)&adc_buf_tmp[2], 2);
        pah_815x_comm_burstread(0x09, (uint8_t *)&adc_buf_tmp[4], 2);
        pah_815x_comm_burstread(0x0D, (uint8_t *)&adc_buf_tmp[5], 2);
        pah_815x_comm_burstread(0x11, (uint8_t *)&adc_buf_tmp[6], 2);

        touch_value_sum = touch_value_sum + touch_value_tmp;
        adc_buf_sum[0] = adc_buf_sum[0] + adc_buf_tmp[0];
        adc_buf_sum[1] = adc_buf_sum[1] + adc_buf_tmp[1];
        adc_buf_sum[2] = adc_buf_sum[2] + adc_buf_tmp[2];
        adc_buf_sum[4] = adc_buf_sum[4] + adc_buf_tmp[4];
        adc_buf_sum[5] = adc_buf_sum[5] + adc_buf_tmp[5];
        adc_buf_sum[6] = adc_buf_sum[6] + adc_buf_tmp[6];

        pah_815x_delay_ms(60);
    }

    touch_value = touch_value_sum / test_time;
    adc_buf[0] = adc_buf_sum[0] / test_time;
    adc_buf[1] = adc_buf_sum[1] / test_time;
    adc_buf[2] = adc_buf_sum[2] / test_time;
    adc_buf[4] = adc_buf_sum[4] / test_time;
    adc_buf[5] = adc_buf_sum[5] / test_time;
    adc_buf[6] = adc_buf_sum[6] / test_time;

    pah_815x_comm_write(0x7f, 0x02);  /*bank2 */
    for (i = 0; i < channel_en_num; i++) {
        check_bit = 0;
        do{
            if (PAH_CHECK_BIT(channel_en_bit, j) == 1) {
                if (adc_buf[j] > adc_buf[j + 4]) {
                    adc_value = adc_buf[j] - adc_buf[j + 4];
                }
                else {
                    adc_value = 0;
                }
                adc_value_off = adc_buf[j + 4];
                adc_data[j + 4] = adc_value_off;
                if (Light_Leak_Spec[j][0]) {
                    DEBUG_PRINT("CH %d ,(min ,value,max,off_value,off_value_max)= ( %d ,%d , %d ,%d ,%d ) \n", j, Light_Leak_Spec[j][1], adc_value, Light_Leak_Spec[j][2], adc_value_off, Light_Leak_Spec[j][3]);
                    if ((adc_value > Light_Leak_Spec[j][2]) || (adc_value < Light_Leak_Spec[j][1]) || (adc_value_off > Light_Leak_Spec[j][3])) {
                        verify_result = false;
                    }
                }
                check_bit = 1;
            }
            j++;
        }while (!check_bit);
    }
    *touch = touch_value;
    DEBUG_PRINT("CH T ,(min ,value,max)= ( %d ,%d , %d) \n", Light_Leak_Spec[4][1], *touch, Light_Leak_Spec[4][2]);
    if ((*touch > Light_Leak_Spec[4][2]) || (*touch < Light_Leak_Spec[4][1])) {
        verify_result = false;
    }
    pah_815x_powerdown();
    return verify_result;
}

static bool pah_815x_factory_test_Check_Brightness_with_cover(uint32_t *touch, uint16_t *adc_data, uint8_t expo_ch_a, uint8_t expo_ch_b, uint8_t expo_ch_c, uint8_t expo_ch_d)
{
    uint8_t channel_en_bit = 0;
    uint8_t channel_en_num = 0;
    uint8_t i = 0;
    uint8_t j = 0;
    uint16_t adc_value = 0;
    uint16_t adc_value_off = 0;
    uint16_t adc_buf[8] = { 0 };
    uint32_t touch_value = 0;
    uint8_t check_bit = 0;
    bool verify_result = true;

    /*=================================pah_815x_verify_init=============================// */
    pah_815x_startup();
    pah_815x_device_init();

    pah_815x_startup();
    pah_815x_get_channel_num(pah_815x_verify_led_brightness_array, sizeof(pah_815x_verify_led_brightness_array) / 2, &channel_en_num, &channel_en_bit);

    pah_815x_write_reg_array(pah_815x_verify_led_brightness_array, sizeof(pah_815x_verify_led_brightness_array) / 2);

    pah_815x_expo_update(expo_ch_a, expo_ch_b, expo_ch_c, expo_ch_d);

    pah_815x_update_flag();

    pah_815x_start_tg();

    pah_815x_delay_ms(120);
    /*============================================================================// */

    pah_815x_comm_write(0x7f, 0x02);  /*bank2 */
    /*pah_815x_comm_write(0x29, 0x03);  //bank2 */
    pah_815x_comm_burstread(0x04, (uint8_t *)&touch_value, 2);
    pah_815x_comm_burstread(0x07, (uint8_t *)&adc_buf[0], 2);
    pah_815x_comm_burstread(0x0B, (uint8_t *)&adc_buf[1], 2);
    pah_815x_comm_burstread(0x0F, (uint8_t *)&adc_buf[2], 2);
    pah_815x_comm_burstread(0x13, (uint8_t *)&adc_buf[3], 2);
    pah_815x_comm_burstread(0x09, (uint8_t *)&adc_buf[4], 2);
    pah_815x_comm_burstread(0x0D, (uint8_t *)&adc_buf[5], 2);
    pah_815x_comm_burstread(0x11, (uint8_t *)&adc_buf[6], 2);
    pah_815x_comm_burstread(0x15, (uint8_t *)&adc_buf[7], 2);
    /*LOG_PRINT("channel_en_num=%d,channel_en_bit=0x%x\n",channel_en_num,channel_en_bit); */

    pah_815x_comm_write(0x7f, 0x02);  /*bank2 */
    for (i = 0; i < channel_en_num; i++) {
        check_bit = 0;
        do{
            if (PAH_CHECK_BIT(channel_en_bit, j) == 1) {
                adc_value = adc_buf[j];
                adc_data[j] = adc_value;
                adc_value_off = adc_buf[j + 4];
                adc_data[j + 4] = adc_value_off;
                if (Brightness_with_cover_Spec[j][0]) {
                    LOG_PRINT("CH %d ,(min ,value,max,off_value,off_value_max)= ( %d ,%d , %d ,%d , %d) \n", j, Brightness_with_cover_Spec[j][1], adc_value, Brightness_with_cover_Spec[j][2], adc_value_off, Brightness_with_cover_Spec[j][3]);
                    if ((adc_value > Brightness_with_cover_Spec[j][2]) || (adc_value < Brightness_with_cover_Spec[j][1]) || (adc_value_off > Brightness_with_cover_Spec[j][3])) {
                        verify_result = false;
                    }
                }
                check_bit = 1;
            }
            j++;
        }while (!check_bit);
    }
    *touch = touch_value;
    LOG_PRINT("CH T ,(min ,value,max)= ( %d ,%d , %d) \n", Brightness_with_cover_Spec[4][1], *touch, Brightness_with_cover_Spec[4][2]);
    if ((*touch > Brightness_with_cover_Spec[4][2]) || (*touch < Brightness_with_cover_Spec[4][1])) {
        verify_result = false;
    }
    pah_815x_powerdown();
    return verify_result;
}

static bool pah815x_factory_test_touch_calibration_with_cover(uint32_t *touch, uint16_t *adc_data, uint8_t expo_ch_a, uint8_t expo_ch_b, uint8_t expo_ch_c, uint8_t expo_ch_d)
{
    (void)touch;
    (void)adc_data;
    (void)expo_ch_a;
    (void)expo_ch_b;
    (void)expo_ch_c;
    (void)expo_ch_d;

    uint8_t channel_en_bit = 0;
    uint8_t channel_en_num = 0;
    uint32_t touch_value = 0;
    uint8_t updata = 0;
    uint8_t LEDDAC0 = 0;
    float DAC0_tmp = 0;
    bool verify_result = true;
    /*=================================pah815x_verify_init=============================// */
    pah_815x_startup();
    pah_815x_device_init();

    pah_815x_startup();
    pah_815x_get_channel_num(pah_815x_verify_led_brightness_array, sizeof(pah_815x_verify_led_brightness_array) / 2, &channel_en_num, &channel_en_bit);

    pah_815x_write_reg_array(pah_815x_verify_led_brightness_array, sizeof(pah_815x_verify_led_brightness_array) / 2);

    /*pah_815x_expo_update(expo_ch_a,expo_ch_b,expo_ch_c,expo_ch_d); */

    pah_815x_update_flag();

    pah_815x_start_tg();

    pah_815x_delay_ms(120);
    /*============================================================================// */

    pah_815x_comm_write(0x7f, 0x02);  /*bank2 */
    /*pah_815x_comm_write(0x29, 0x03); */
    pah_815x_comm_burstread(0x04, (uint8_t *)&touch_value, 3);

    pah_815x_comm_write(0x7f, 0x02);
    pah_815x_comm_read(0x6E, &LEDDAC0);

    LOG_PRINT("0 touch value = %d, LEDDAC0 = %d\n", touch_value, LEDDAC0);
    if (2250 > touch_value || touch_value > 2750) {
        if (touch_value > 2750) {
            DAC0_tmp = ((float)LEDDAC0 / ((float)touch_value / 2500));
        }
        if (2250 > touch_value) {
            DAC0_tmp = ((float)LEDDAC0 * (2500 / (float)touch_value));
        }
        updata = 1;
    }
    do{
        if (updata) {

            if (DAC0_tmp > 127) {
                DAC0_tmp = 127;
                updata = 0;
            }
            if (DAC0_tmp < 1) {
                DAC0_tmp = 1;
                updata = 0;
            }

            pah_815x_comm_write(0x7f, 0x02);
            pah_815x_comm_write(0x6E, (uint8_t)DAC0_tmp);
            pah_815x_update_flag();
            pah_815x_delay_ms(120);
            pah_815x_comm_write(0x7f, 0x02);  /*bank2 */
            pah_815x_comm_burstread(0x04, (uint8_t *)&touch_value, 3);
            pah_815x_comm_write(0x7f, 0x02);
            pah_815x_comm_read(0x6E, &LEDDAC0);
            if (updata == 0) {
                break;
            }
        }
        if (2250 > touch_value) {
            DAC0_tmp += 2;
            updata = 1;
        }
        if (2750 < touch_value) {
            DAC0_tmp -= 2;
            updata = 1;
        }
    }while (2250 > touch_value || touch_value > 2750);
    if (DAC0_tmp == 127 && 2250 > touch_value) {
        verify_result = false;
    }
    if (DAC0_tmp == 0 && 2750 < touch_value) {
        verify_result = false;
    }
    LOG_PRINT("Calibration touch value = %d, DAC Code = %d\n", touch_value, LEDDAC0);
    pah_815x_powerdown();
    return verify_result;
}

static bool pah_815x_factory_power_noise(void)
{
    bool verify_result = true;

    /*=================================pah815x_verify_init=============================// */
    pah_815x_startup();
    pah_815x_device_init();

    pah_815x_startup();
    pah_815x_write_reg_array(pah_815x_verify_power_noise_array, sizeof(pah_815x_verify_power_noise_array) / 2);
    pah_815x_update_flag();
    pah_815x_start_tg();

    return verify_result;
}

int demo_factory_mode(pah_815x_factory_test_e test_mode, uint8_t expo_ch_a, uint8_t expo_ch_b, uint8_t expo_ch_c, uint8_t expo_ch_d)
{
    uint32_t touch;
    uint16_t int1_low = 0, int1_high = 0, int2_low = 0, int2_high = 0;
    uint16_t adc_data[8] = { 0 };
    bool verify_result = true;

    switch (test_mode) {
        case Check_Brightness_FPC_Only:
            LOG_PRINT("//----Check_Brightness_FPC_Only--// \n");
            verify_result = pah_815x_factory_test_Check_Brightness_FPC_Only(&touch, adc_data);
            if (verify_result) {
                LOG_PRINT("TEST Pass \n");
            }
            else {
                LOG_PRINT("TEST Fail \n");
            }
            break;
        case INT_TEST:
            LOG_PRINT("//----INT_TEST----// \n");
            verify_result = pah_815x_factory_test_INT(&int1_low, &int1_high, &int2_low, &int2_high);
            if (verify_result) {
                LOG_PRINT("TEST Pass \n");
            }
            else {
                LOG_PRINT("TEST Fail \n");
            }
            break;
        case Check_Brightness_with_mechanical_cover:
            LOG_PRINT("//----Check_Brightness_with_mechanical_cover----// \n");
            verify_result = pah_815x_factory_test_Check_Brightness_with_cover(&touch, adc_data, expo_ch_a, expo_ch_b, expo_ch_c, expo_ch_d);
            if (verify_result) {
                LOG_PRINT("TEST Pass \n");
            }
            else {
                LOG_PRINT("TEST Fail \n");
            }
            break;
        case Light_Leak_Test:
            DEBUG_PRINT("//----Light_Leak_Test----// \n");
            verify_result = pah_815x_factory_test_led_light_leakage(&touch, adc_data);
            if (verify_result) {
                DEBUG_PRINT("TEST Pass \n");
            }
            else {
                DEBUG_PRINT("TEST Fail \n\n");
            }
            break;
        case Power_Noise_Test:
            LOG_PRINT("//----Power_Noise_Test----// \n");
            verify_result = pah_815x_factory_power_noise();

            break;
        case Factory_Test_Stop:
            LOG_PRINT("//----Factory_Test_Stop----// \n");
            pah_815x_reset();

            break;
        case Check_factory_test_touch_calibration_with_cover:

            verify_result = pah815x_factory_test_touch_calibration_with_cover(&touch, adc_data, 0, 0, 0, 0);
            break;
        default:
            LOG_PRINT("Not implemented yet \n");
    }

    pah_815x_delay_ms(150);

    return verify_result;
}
