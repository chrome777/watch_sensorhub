/* c */
#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#include "pah_815x_comm.h"

#include "pah_815x_cap_factory_test.h"
#include "pah_815x_cap_test_reg.h"

#define POLLING_PERIOD_MS_CAP_CAL 500

__attribute__ ((unused)) static void pah_815x_startup(void)
{
    pah_815x_comm_write(0x7f, 0x04);    /*bank4 */
    pah_815x_comm_write(0x69, 0x00);    /*0x69:PD_Mode_EnH */
    pah_815x_delay_ms(10);
}

static void pah_815x_reset(void)
{
    pah_815x_comm_write(0x7f, 0x04);    /*bank4 */
    pah_815x_comm_write(0x69, 0x00);    /*0x69:PD_Mode_EnH */
    pah_815x_comm_write(0x64, 0x00);    /*0x64:sw_rest */
    pah_815x_delay_ms(10);
}

static void pah_815x_powerdown(void)
{
    pah_815x_comm_write(0x7f, 0x04);    /*bank4 */
    pah_815x_comm_write(0x69, 0x01);    /*0x69:PD_Mode_EnH */
    pah_815x_delay_ms(10);
}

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

static float pxi_modf(float x, float *intpart)
{
    int int_part = (int)x;

    if (intpart) {
        *intpart = (float)int_part;
    }
    return x - int_part;
}

static bool pah_set_reg_array(const uint8_t reg_array[][2], uint32_t length)
{
    uint32_t i = 0;

    for (i = 0; i < length; ++i) {
        pah_815x_comm_write(reg_array[i][0], reg_array[i][1]);
    }
    return true;
}

void run_frame()
{
    uint8_t pending_flag = 0;

    pah_815x_comm_write(0x7f, 0x07);
    pah_815x_comm_write(0x07, 0x01);
    pah_815x_delay_ms(10);
    int j = 0;
    for (j = 0; j < 200; j++) {
        pah_815x_delay_ms(1);
        pah_815x_comm_read(0x11, &pending_flag);

        if (pending_flag == 0x20) {
            break;
        }
    }
    pah_815x_comm_write(0x10, 0x20);
    pah_815x_comm_write(0x10, 0x00);
    pah_815x_comm_write(0x07, 0x00);
}

void readCordicData(uint16_t *data)
{
    int DriveNum = DRIVENUM;
    uint16_t data_tmp = 0;

    pah_815x_comm_write(0x7f, 0x02);
    pah_815x_comm_write(0x2f, 0x04);
    pah_815x_comm_write(0x3c, 0x07);
    for (int i = 0; i <= DriveNum; i++) {
        pah_815x_comm_burstread(0x34, (uint8_t *)&data_tmp, 2);
        data[i] = data_tmp;
        /*DEBUG_PRINT("   %d   ",(int16_t)data[i]); */
    }
    /*DEBUG_PRINT("\n"); */

    pah_815x_comm_write(0x3c, 0x0f);
}

float CalSNR(uint16_t *SNRData, int index)
{
    float SNR = 0.0f;
    float Average = 0.0f;
    uint32_t total = 0;

    for (int i = index + (SKIPNUM * DRIVENUM); i < SNR_FRAME_COUNT * DRIVENUM; i += DRIVENUM) {
        total += SNRData[i];
    }
    Average = (float)total / (float)(SNR_FRAME_COUNT - SKIPNUM);

    total = 0;
    for (int i = index + (SKIPNUM * DRIVENUM); i < SNR_FRAME_COUNT * DRIVENUM; i += DRIVENUM) {
        total += (Average - SNRData[i]) * (Average - SNRData[i]);
    }
    float STD = sqrt((float)total / (float)(SNR_FRAME_COUNT - SKIPNUM)) + 0.001;

    SNR = 20 * log10(Average / STD);

    DEBUG_PRINT("index = %d ,Cordic= %d.%02d  ", index, (int)Average, (int)(pxi_modf(Average, NULL) * 100));
    DEBUG_PRINT("std= %d.%02d  ", (int)STD, (int)(pxi_modf(STD, NULL) * 100));
    DEBUG_PRINT("SNR= %d.%02d\n", (int)SNR, (int)(pxi_modf(SNR, NULL) * 100));

    return SNR;
}

void Full_Channel_SNR_Test(void)
{
    DEBUG_PRINT("=========Full_Channel_SNR_Test =========\n");
    uint16_t SNRData[SNR_FRAME_COUNT * (DRIVENUM + 1)];
    float SNRResult[DRIVENUM];
    /*pah_815x_reset(); */
    pah_set_reg_array(PAH_815X_global_reset, ARRAY_SIZE(PAH_815X_global_reset));
    pah_815x_delay_ms(30);
    pah_set_reg_array(PAH_815X_MT_SNR_initial, ARRAY_SIZE(PAH_815X_MT_SNR_initial));

    for (int i = 0; i <= SNR_FRAME_COUNT * DRIVENUM; i += DRIVENUM) {
        run_frame();
        readCordicData(&SNRData[i]);
    }
    for (int i = 0; i < DRIVENUM; i++) {
        SNRResult[i] = CalSNR(SNRData, i);
    }
    for (int i = 0; i < DRIVENUM; i++) {
        if (SNRResult[i] <= SNR_Criteria) {
            DEBUG_PRINT("SNR Test Fail, SNR[%d]=%d.%02d <= %d.%02d\n", i, (int)SNRResult[i], (int)(pxi_modf(SNRResult[i], NULL) * 100), (int)SNR_Criteria, (int)(pxi_modf(SNR_Criteria, NULL) * 100));
            return;
        }
    }
    DEBUG_PRINT("SNR Test Pass\n");
}

uint8_t TouchStatus[LLOB_TOUCH_FrameCnt];
uint8_t NoTouchStatus[LLOB_NOTOUCH_FramCnt];

int16_t read_cap_delta_value(void)
{
    uint8_t data = 0;
    uint8_t fc_num = 0;
    int16_t cap_data[3];

    pah_815x_comm_write(0x7f, 0x08);
    pah_815x_comm_read(0x03, &data);
    fc_num = (data >> 4) & 0xF;
    pah_815x_comm_write(0x7f, 0x02);
    pah_815x_comm_write(0x2f, 0x04);
    pah_815x_comm_write(0x3c, 0x07);
    pah_815x_comm_burstread(0x34, (uint8_t *)cap_data, 6);
    DEBUG_PRINT(" fc_num =%d ,cap_sref =%d, cap_sense =%d,cap_delta= %d  \n", fc_num, cap_data[0], cap_data[1], cap_data[2]);
    pah_815x_comm_write(0x3c, 0x0f);

    return cap_data[2];
}

uint8_t Read_Touch_Status(void)
{
    uint8_t touch_status = 0;

    pah_815x_comm_write(0x7f, 0x02);
    pah_815x_comm_read(0x3a, &touch_status);
    touch_status >>= 6;
    touch_status &= 0x01;

    return touch_status;
}

void LLOBNoTouchTest(void)
{
    DEBUG_PRINT("\n=========LLOBNoTouchTest =========\n");
    memset(NoTouchStatus, 0, sizeof(NoTouchStatus));
    pah_set_reg_array(PAH_815X_global_reset, ARRAY_SIZE(PAH_815X_global_reset));
    pah_815x_delay_ms(30);
    pah_set_reg_array(PAH_815X_MT_LLOB_initial, ARRAY_SIZE(PAH_815X_MT_LLOB_initial));

    for (int i = 0; i < LLOB_NOTOUCH_FramCnt; i++) {
        run_frame();

        NoTouchStatus[i] = Read_Touch_Status();
    }
    read_cap_delta_value();
    if (NoTouchStatus[LLOB_NOTOUCH_FramCnt - 1] != 0) {
        DEBUG_PRINT("LLOB NoTouch Test Fail\n");
    }
    else {
        DEBUG_PRINT("LLOB NoTouch Test Pass\n");
    }
}

void LLOBTouchTest(void)
{
    DEBUG_PRINT("\n=========LLOBTouchTest =========\n");
    memset(TouchStatus, 0, sizeof(TouchStatus));
    pah_set_reg_array(PAH_815X_global_reset, ARRAY_SIZE(PAH_815X_global_reset));
    pah_815x_delay_ms(30);
    pah_set_reg_array(PAH_815X_MT_LLOB_initial, ARRAY_SIZE(PAH_815X_MT_LLOB_initial));

    for (int i = 0; i < LLOB_TOUCH_FrameCnt; i++) {
        run_frame();
        TouchStatus[i] = Read_Touch_Status();
    }
    read_cap_delta_value();
    if (TouchStatus[LLOB_TOUCH_FrameCnt - 1] != 1) {
        DEBUG_PRINT("LLOB Touch Test Fail\n");
    }
    else {
        DEBUG_PRINT("LLOB Touch Test Pass\n");
    }
}

#define CAP_DATA_SIZE 11
static int16_t cordic_comp_avg = 0;
static int16_t cordic_ref_avg = 0;
static int16_t cap_delta_avg = 0;

static void process_cap_fifo_data_read()
{

    uint16_t data_num = 0;
    uint16_t data_num_read = 0;
    uint16_t sample_num = 0;
    int16_t cordic_ref[20];
    int16_t cordic_comp[20];
    int16_t cap_delta[20];

    int32_t cap_delta_sum = 0;
    int32_t cap_ref_sum = 0;
    int32_t cap_comp_sum = 0;

    uint8_t buffer[256] __attribute__ ((aligned(32)));

    pah_815x_comm_write(0x7f, 0x02);
    pah_815x_comm_burstread(0x37, (uint8_t *)&data_num, 2);

    sample_num = data_num / CAP_DATA_SIZE;
    data_num_read = sample_num * CAP_DATA_SIZE;

    DEBUG_PRINT("(data_num =%d ,sample_num=%d ,data_num_read=%d\n", data_num, sample_num, data_num_read);
    if (data_num_read > 0) {
        pah_815x_comm_write(0x7f, 0x02);
        pah_815x_comm_write(0x40, 0x03);
        pah_815x_comm_write(0x3C, 0x0B);
        pah_815x_comm_burstread(0x35, buffer, data_num_read);

        pah_815x_comm_write(0x3C, 0x0F);
        pah_815x_comm_write(0x40, 0x04);
    }

    for (uint16_t i = 0; i < sample_num; ++i) {
        cordic_ref[i] = buffer[3 + CAP_DATA_SIZE * i] + (buffer[4 + CAP_DATA_SIZE * i] << 8);
        cordic_comp[i] = buffer[1 + CAP_DATA_SIZE * i] + (buffer[2 + CAP_DATA_SIZE * i] << 8);
        cap_delta[i] = buffer[9 + CAP_DATA_SIZE * i] + (buffer[10 + CAP_DATA_SIZE * i] << 8);
        cap_delta_sum += cap_delta[i];
        cap_ref_sum += cordic_ref[i];
        cap_comp_sum += cordic_comp[i];
        DEBUG_PRINT("(i,cordic_ref,cordic_comp,cap_delta) = (%2d, %d, %d, %d)\n", i, cordic_ref[i], cordic_comp[i], cap_delta[i]);
    }
    cordic_comp_avg = (int32_t)(cap_comp_sum / sample_num);
    DEBUG_PRINT("cordic_comp(sum,count,avg) = (%d, %d, %d)\n", cap_comp_sum, sample_num, (int)cordic_comp_avg);

    cordic_ref_avg = (int32_t)(cap_ref_sum / sample_num);
    DEBUG_PRINT("cordic_comp(sum,count,avg) = (%d, %d, %d)\n", cap_ref_sum, sample_num, (int)cordic_ref_avg);

    cap_delta_avg = (int32_t)(cap_delta_sum / sample_num);
    DEBUG_PRINT("cap_delta(sum,count,avg) = (%d, %d, %d)\n", cap_delta_sum, sample_num, (int)cap_delta_avg);
}

static bool cap_calibration_polling(void)
{
    uint8_t process_ready = 0;
    uint64_t now_timestamp = sensor_get_ms();
    uint64_t next_polling_timestamp = now_timestamp + POLLING_PERIOD_MS_CAP_CAL;

    do{
        uint64_t now_timestamp = sensor_get_ms();

        if (next_polling_timestamp < now_timestamp) {
            process_cap_fifo_data_read();
            process_ready = 1;
            return true;
        }
        /*return false; */
    }while (process_ready == 0);
    return true;
}

bool cap_sensor_read_task(void)
{
    bool cap_work_status = false;

    cap_work_status = cap_calibration_polling();

    return cap_work_status;
}

void cap_calibrate_flow(int16_t *cordic_ref, int16_t *cordic_comp, int16_t *cap_delta)
{
    pah_815x_reset();
    pah_set_reg_array(PAH_815X_REG_CAP_CAL_initial, ARRAY_SIZE(PAH_815X_REG_CAP_CAL_initial));
    pah_815x_update_flag();
    pah_815x_start_tg();
    bool work_status = false;
    do{
        work_status = cap_sensor_read_task();
    }while (work_status == false);
    *cordic_comp = cordic_comp_avg;
    *cordic_ref = cordic_ref_avg;
    *cap_delta = cap_delta_avg;
    pah_815x_powerdown();
}
