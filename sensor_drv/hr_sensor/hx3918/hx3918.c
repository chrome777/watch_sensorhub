#include "hx3918_main.h"
#ifdef USE_HR_SENSOR_HX3918

#include "sensor_heartrate_api.h"
#include "sensor_board_api.h"
#include "hr_sensor_list.h"

#include "hx3918.h"

#if !defined(__XQ_NO_HEARTBLOOD__)

#ifdef SAR_ALG_LIB
#include "hx3918_prox.h"
#endif

#ifdef HRS_ALG_LIB
#include "hx3918_hrs_agc.h"
#include "hx3918_tyhx_hrs_alg.h"
#endif

#ifdef SPO2_ALG_LIB
#include "hx3918_spo2_agc.h"
#include "hx3918_tyhx_spo2_alg.h"
#endif

#ifdef HRV_ALG_LIB
#include "hx3918_hrv_agc.h"
#include "hx3918_tyhx_hrv_alg.h"
#endif

#ifdef CHECK_TOUCH_LIB
#include "hx3918_check_touch.h"
#endif
#include "hx3918_factory_test.h"


#ifdef SPO2_VECTOR
#include "spo2_vec.h"
uint32_t spo2_send_cnt = 0;
int32_t  red_buf_vec[8];
int32_t  ir_buf_vec[8];
int32_t  green_buf_vec[8];
#endif

#ifdef HR_VECTOR
#include "hr_vec.h"
uint32_t hrs_send_cnt = 0;
int32_t  PPG_buf_vec[8];
#endif

#ifdef HRV_TESTVEC
#include "hrv_testvec.h"
#endif


tyhx_hrsresult_t hrsresult = {0}; //_flag_
#ifdef BP_CUSTDOWN_ALG_LIB
bp_results_t bp_alg_results = {0};
#endif


#ifdef GSENSER_DATA
volatile int16_t gsen_fifo_x[64] = {0};  //ppg time 330ms..330/40 = 8.25
volatile int16_t gsen_fifo_y[64] = {0};
volatile int16_t gsen_fifo_z[64] = {0};
#endif

WORK_MODE_T work_mode_flag = HRV_MODE; //_flag_

uint8_t s_ppg_state = 0;

uint8_t alg_ram[11 * 1024] __attribute__((aligned(4)));
ppg_sensor_data_t ppg_s_dat;
uint8_t read_fifo_first_flg = 0;
hrs_sports_mode_t hrs_mode = NORMAL_MODE;

uint8_t low_vbat_flag = 0;

#if defined(__XQ_C405H_HXTX_S8__)
int32_t sar_wear_thres = 1200;      // 可设定为正常的1/3, 必须小于32767
int32_t sar_unwear_thres = 1000;    // 可设定为 sar_wear_thres *0.8
#else
int32_t sar_wear_thres = 4000;      // 可设定为正常的1/3, 必须小于32767
int32_t sar_unwear_thres = 3200;    // 可设定为 sar_wear_thres *0.8
#endif

const uint8_t  gsen_lv_val = 0;
const uint16_t static_thre_val = 150;

const uint8_t red_led_max_init = 200;
const uint8_t ir_led_max_init  = 200;
const uint8_t green_led_max_init = 150;

//SPO2 agc
const uint8_t hx3918_spo2_agc_green_idac = GREEN_AGC_OFFSET;
const uint8_t hx3918_spo2_agc_red_idac = RED_AGC_OFFSET;
const uint8_t hx3918_spo2_agc_ir_idac = IR_AGC_OFFSET;
//hrs agc
const uint8_t hx3918_hrs_agc_idac = HR_GREEN_AGC_OFFSET;
//hrv agc
const uint8_t hx3918_hrv_agc_idac = HR_GREEN_AGC_OFFSET;

//HRS_INFRARED_THRES
const int32_t hrs_ir_unwear_thres = 3000;
const int32_t hrs_ir_wear_thres = 3500;

//HRV_INFRARED_THRES
const int32_t hrv_ir_unwear_thres = 3000;
const int32_t hrv_ir_wear_thres = 3500;

//SPO2_INFRARED_THRES
const uint8_t spo2_check_unwear_oft = 4;
//const int32_t spo2_ir_wear_thres = 20000;
const int32_t  spo2_ir_unwear_thres =250000;
const int32_t  spo2_ir_wear_thres = 10000;

//CHECK_WEAR_MODE_THRES
const int32_t check_mode_unwear_thre = 3000;
const int32_t check_mode_wear_thre = 3500;
//const int32_t  check_mode_sar_thre = 6000;

//////// spo2 para and switches
const uint8_t  COUNT_BLOCK_NUM = 50;              //delay the block of some single good signal after a series of bad signal
const uint8_t  SPO2_LOW_XCORR_THRE = 30;          //(64*xcorr)'s square below this threshold, means error signal
const uint8_t  SPO2_CALI = 1;                     //spo2_result cali mode
const uint8_t  XCORR_MODE = 1;                    //xcorr mode switch
const uint8_t  QUICK_RESULT = 1;                  //come out the spo2 result quickly ;0 is normal,1 is quick
const uint16_t MEAN_NUM = 32;                     //the length of smooth-average ;the value of MEAN_NUM can be given only 256 and 512
const uint8_t  G_SENSOR = 0;                      //if =1, open the gsensor mode
const uint8_t  SPO2_GSEN_POW_THRE = 150;          //gsen pow judge move, range:0-200;
#if 1//defined(__XQ_365_HX3918_PARA_CUSTOM__)
const uint32_t SPO2_BASE_LINE_INIT = 165000;
#else
const uint32_t SPO2_BASE_LINE_INIT = 135000;      //spo2 baseline init, = 103000 + ratio(a variable quantity,depends on different cases)*SPO2_SLOPE
#endif
const int32_t  SOP2_DEGLITCH_THRE = 5000;//100000;       //remove signal glitch over this threshold
const int32_t  SPO2_REMOVE_JUMP_THRE = 5000;//100000;    //remove signal jump over this threshold
const uint32_t SPO2_SLOPE = 50000;                //increase this slope, spo2 reduce more
const uint16_t SPO2_LOW_CLIP_END_TIME = 1500;     //low clip mode before this data_cnt, normal clip mode after this
const uint16_t SPO2_LOW_CLIP_DN = 150;            //spo2 reduce 0.15/s at most in low clip mode
const uint16_t SPO2_NORMAL_CLIP_DN = 500;         //spo2 reduce 0.5/s at most in normal clip mode
const uint8_t  SPO2_LOW_SNR_THRE = 40;            //snr below this threshold, means error signal
const uint16_t IR_AC_TOUCH_THRE = 200;            //AC_min*0.3
const uint16_t IR_FFT_POW_THRE = 200;             //fft_pow_min
#if defined(__XQ_365_HX3918_PARA_CUSTOM__)
const uint8_t  SLOPE_PARA_MAX = 33;
#else
const uint8_t  SLOPE_PARA_MAX = 37;//30;
#endif
const uint8_t  SLOPE_PARA_MIN = 3;

static void *hx3918_ppg_Timer=NULL;
static void *hx3918_agc_Timer=NULL;

static uint8_t hx3918_ppg_320ms_timer_running_flag = 0;
static uint8_t hx3918_agc_40ms_timer_running_flag = 0;


#ifdef GSENSER_DATA
static void hx3918_get_gsensor_data(int count)
{
    uint16_t cnt;
    uint16_t fill_flag;
    uint16_t gsensor_data_count;
    uint16_t gsensor_data_buf[63] = {0};
    int max_cnt = sizeof(gsensor_data_buf) / sizeof(gsensor_data_buf[0]);
    int i = 0;

    max_cnt = max_cnt / 3;

    gsensor_data_count = (uint16_t)get_gsensor_data_count_from_hr_ring_buf();
    if (gsensor_data_count <= 2) {
        printf("gsensor ring buf cnt[%d] is less than or equal to 2!\n", gsensor_data_count);
        return;
    }

    if (gsensor_data_count / 3 >= count) {
        cnt = count;
        fill_flag = 0;
    }
    else {
        cnt = gsensor_data_count / 3;
        fill_flag = 1;
    }

    if (cnt > max_cnt) {
        cnt = max_cnt;
        printf("gsensor ring buf cnt[%d] is out of range!\n", cnt);
    }

    get_gsensor_data_from_hr_ring_buf(cnt * 3, (char *)gsensor_data_buf);

    for (i = 0; i < cnt; i++) {
        gsen_fifo_x[i] = gsensor_data_buf[i * 3 + 0];
        gsen_fifo_y[i] = gsensor_data_buf[i * 3 + 1];
        gsen_fifo_z[i] = gsensor_data_buf[i * 3 + 2];
    }

    if (fill_flag == 1) {
        for (i = cnt; i < count; i++) {
            gsen_fifo_x[i] = gsen_fifo_x[cnt - 1];
            gsen_fifo_y[i] = gsen_fifo_y[cnt - 1];
            gsen_fifo_z[i] = gsen_fifo_z[cnt - 1];
        }
    }
}
#endif

void hx3918_delay(uint32_t ms)
{
    sensor_delay_ms(ms);
}

#ifdef TIMMER_MODE
extern void hx3918_ppg_TimerCallback(void);
extern void hx3918_agc_TimerCallback(void);


static void set_ppg_320ms_timer_running(const uint8_t flag)
{
    hx3918_ppg_320ms_timer_running_flag = flag;
}

static void set_agc_40ms_timer_running(const uint8_t flag)
{
    hx3918_agc_40ms_timer_running_flag = flag;
}

uint8_t get_ppg_320ms_timer_running(void)
{
    return hx3918_ppg_320ms_timer_running_flag;
}

uint8_t get_agc_40ms_timer_running(void)
{
    return hx3918_agc_40ms_timer_running_flag;
}


void hx3918_taskTimerDelete(void)
{
    if(hx3918_ppg_Timer != NULL)
    {
        sensor_delete_timer(hx3918_ppg_Timer);
        hx3918_ppg_Timer = NULL;
    }

    if(hx3918_agc_Timer != NULL)
    {
        sensor_delete_timer(hx3918_agc_Timer);
        hx3918_agc_Timer = NULL;
    }
}

void hx3918_ppg_timer_handle(void *param)
{
    (void)param;
    SensorDevice *sensor;
#if 0
    switch (work_mode_flag) {
        case HRS_MODE:
            sensor = get_sensor_device(TAG_HEART);
            break;
        case SPO2_MODE:
            sensor = get_sensor_device(TAG_SPO2);
            break;
        case WEAR_MODE:
#ifdef CHECK_TOUCH_LIB
            sensor = get_sensor_device(TAG_OFFBODY);
#endif
            break;
        default:
            break;
    }
#else
    sensor = get_current_hr_sensor_device();
#endif
    sensor_irq_cb_set_flag(sensor);
}

/*320ms void hx3918_ppg_Int_handle(void)*/
void hx3918_ppg_timer_cfg(bool en)
{
    if (hx3918_ppg_Timer == NULL) {
        sensor_create_timer(&hx3918_ppg_Timer);
        if (!hx3918_ppg_Timer) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "ppg_320ms_timer create fail!");
            return;
        }
    }
    TYHX_LOG(" %s %s\n", USE_PPG_TASK_TIMER?"TASK_MODE":"TIMMER_MODE", en?"on":"off");

    if (en) {
        #ifdef GSENSER_DATA
        set_start_gsensor_data_to_hr_sensor_flag(1);
        #endif

        if (!get_ppg_320ms_timer_running()) {
            /* start the timer*/
            sensor_start_timer(hx3918_ppg_Timer, (void *)hx3918_ppg_timer_handle, NULL, 320, 320);
            set_ppg_320ms_timer_running(1);
        }
    }
    else
    {
        #ifdef GSENSER_DATA
        set_start_gsensor_data_to_hr_sensor_flag(0);
        #endif

        if (get_ppg_320ms_timer_running()) {
            sensor_stop_timer(hx3918_ppg_Timer);
            set_ppg_320ms_timer_running(0);
        }
    }
}


void hc3918_agc_timeout_handler(void *param)
{
    (void)param;
    sensorhub_msg_t ev = { 0 };
    int status;

    ev.type = MSG_AGC_TIMER_HANDLE;

    if (hx3918_agc_task_id > 0) {
        status = sasos_msg_send((sasos_msg_t *)&ev, hx3918_agc_task_id);
        if (status < 1) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "sensor hub on task send event failed!,status = %d", status);
        }
    }
}

/* 40ms void agc_timeout_handler(void * p_context) */
void hx3918_agc_timer_cfg(bool en)
{
    if (hx3918_agc_Timer == NULL) {
        sensor_create_timer(&hx3918_agc_Timer);
        if (!hx3918_agc_Timer) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "agc_40ms_timer create fail!");
            return;
        }
    }
    TYHX_LOG(" %s %s\n", USE_AGC_TASK_TIMER?"TASK_MODE":"TIMMER_MODE", en?"on":"off");

    if(en)
    {
        /* start the timer*/
        if (!get_agc_40ms_timer_running()) {
            sensor_start_timer(hx3918_agc_Timer, (void *)hc3918_agc_timeout_handler, NULL, 40, 40);
            set_agc_40ms_timer_running(1);
        }
    }
    else
    {
        if (get_agc_40ms_timer_running()) {
            sensor_stop_timer(hx3918_agc_Timer);
            set_agc_40ms_timer_running(0);
        }
    }
}
#else
void hx3918_gpioint_cfg(bool en)
{
    if(en)
    {
        sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, true);
        //hx3918_gpioint_enable();
    }
    else
    {
        sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, false);
        //hx3918_gpioint_disable();
    }
}
#endif

int hx3918_write_reg(uint8_t addr, uint8_t data)
{
    int ret = sensor_i2c_write(HR_SENSOR_I2C_INDEX, HX3918_SLAVE_ADDR, addr, &data, 1);
    if (ret < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hx3918 i2c write error!");
    }
    return true;
}

uint8_t hx3918_read_reg(uint8_t addr, uint8_t *data)
{
    int ret = sensor_i2c_read(HR_SENSOR_I2C_INDEX, HX3918_SLAVE_ADDR, (uint16_t)addr, data, 1);
    if (ret < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hx3918 i2c read error!");
        return 0;
    }
    else {
        return (*data);
    }
}

int hx3918_read_regs(uint8_t addr, uint8_t *buf, uint8_t length)
{
    int ret = sensor_i2c_read(HR_SENSOR_I2C_INDEX, HX3918_SLAVE_ADDR, (uint16_t)addr, buf, length);
    if (ret < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hx3918 i2c brust read error!");
        return false;
    }
    else {
        return true;
    }
}

uint8_t tyhx_hrs_pid(void)
{
    uint8_t chip_id = 0xff;

    hx3918_write_reg(0x01, 0x00);
    hx3918_delay(5);
    hx3918_read_reg(0x00, &chip_id);

    return chip_id;
}

bool hx3918_chip_check(void)
{
    uint8_t i = 0;
    uint8_t chip_id = 0;

    for(i=0; i<5; i++)
    {
        chip_id = tyhx_hrs_pid();
        if (HX3918_CHIP_ID == chip_id)
        {
            TYHX_LOG("chip id = 0x%02x  check ok \n", chip_id);
            return true;
        }
    }

    TYHX_LOG("hx3918_chip_check %d fail\r\n", chip_id);
    return false;
}


uint8_t hx3918_read_fifo_size(void)
{
    uint8_t fifo_num_temp = 0;
    hx3918_read_reg(0x40, &fifo_num_temp);
    fifo_num_temp &= 0x7f;  // ericy 230529

    return fifo_num_temp;
}

uint16_t hx3918_read_fifo_data(int32_t *buf, uint8_t phase_num, uint8_t sig)
{
    uint8_t  data_flg_start = 0;
    uint8_t  data_flg_end = 0;
    uint8_t  databuf[3] = {0};
    uint32_t ii = 0;
    uint8_t data_len = 0;
    uint16_t fifo_data_length = 0;
    uint16_t fifo_read_length = 0;
    uint16_t fifo_read_bytes = 0;
    uint16_t fifo_out_length = 0;
    uint16_t fifo_out_count = 0;
    uint8_t fifo_data_buf[round_up(200, __DMA_ALIGNED_LINE_SIZE)] __attribute__ ((aligned(32))) = {0};

    hx3918_read_reg(0x40, &data_len); // ericy 230529
    fifo_data_length = data_len;
    //DEBUG_PRINTF("data_len=%d,  phase_num=%d, read_fifo_first_flg=%d\n", \
    //          data_len, phase_num, read_fifo_first_flg);
    if(fifo_data_length<(2*phase_num))
    {
        return 0;
    }

    fifo_read_length = ((fifo_data_length-phase_num)/phase_num)*phase_num;
    fifo_read_bytes  = fifo_read_length*3;
    if(1 == read_fifo_first_flg)
    {
        hx3918_read_regs(0x41, databuf, 3); // ericy 230529
        read_fifo_first_flg = 0;
    }

    hx3918_read_regs(0x41, fifo_data_buf, fifo_read_bytes); // ericy 230529
    //for(ii=0; ii<fifo_read_bytes; ii++)
    //{
        //DEBUG_PRINTF("[%d] %d/%d, %d\n", __LINE__, (ii+1), fifo_read_bytes, fifo_data_buf[ii]);
    //}

    for(ii=0; ii<fifo_read_length; ii++)
    {
        if(0 == sig)
        {
            buf[ii] = (int32_t)(fifo_data_buf[ii*3]|(fifo_data_buf[ii*3+1]<<8)|((fifo_data_buf[ii*3+2]&0x1f)<<16));
        }
        else
        {
            if((fifo_data_buf[ii*3+2]&0x10) != 0)
            {
                buf[ii] = (int32_t)(fifo_data_buf[ii*3]|(fifo_data_buf[ii*3+1]<<8)|((fifo_data_buf[ii*3+2]&0x0f)<<16))-1048576;
            }
            else
            {
                buf[ii] = (int32_t)(fifo_data_buf[ii*3]|(fifo_data_buf[ii*3+1]<<8)|((fifo_data_buf[ii*3+2]&0x1f)<<16));
            }
        }
        //DEBUG_PRINTF("[%d] %d/%d, %d %d\n", __LINE__, (ii+1), fifo_read_length, buf[ii], ((fifo_data_buf[ii*3+2]>>5)&0x03));
    }

    data_flg_start = (fifo_data_buf[2]>>5)&0x03;
    data_flg_end = (fifo_data_buf[fifo_read_bytes-1]>>5)&0x03;
    fifo_out_length = fifo_read_length;

    if(data_flg_start>0)
    {
        fifo_out_length = fifo_read_length - phase_num + data_flg_start;
        for(ii=0; ii<fifo_out_length; ii++)
        {
            buf[ii] = buf[ii+phase_num-data_flg_start];
        }
        for(ii=fifo_out_length; ii<fifo_read_length; ii++)
        {
            buf[ii] = 0;
        }
    }

    if(data_flg_end<phase_num-1)
    {
        for(ii=fifo_out_length; ii<(fifo_out_length + phase_num - data_flg_end - 1); ii++)
            hx3918_read_regs(0x41, databuf, 3); // ericy 230529
        buf[ii] = (int32_t)(databuf[0]|(databuf[1]<<8)|((databuf[2]&0x1f)<<16));
    }
    //for(ii=0; ii<fifo_out_length; ii++)
    //{
    //  DEBUG_PRINTF("%d/%d, %d\n", ii+1, fifo_out_length, buf[ii]);
    //}
    fifo_out_length = fifo_out_length + phase_num - data_flg_end - 1;
    fifo_out_count  = fifo_out_length / phase_num;
    if(64 == data_len)
    {
        uint8_t reg_0x3d = 0;
        hx3918_read_reg(0x3d, &reg_0x3d); // ericy 230529
        hx3918_write_reg(0x3d, 0x00); // ericy 230529
        hx3918_delay(5);
        hx3918_write_reg(0x3d, reg_0x3d); // ericy 230529
        read_fifo_first_flg = 1;
    }
    return fifo_out_count;
}


void read_data_packet(int32_t *ps_data)  // 3918
{
    uint8_t databuf1[6] = {0};
    uint8_t databuf2[6] = {0};

    hx3918_read_regs(0x02, databuf1, 6);
    hx3918_read_regs(0x08, databuf2, 6);

    ps_data[0] = ((databuf1[0]) | (databuf1[1] << 8) | (databuf1[2] << 16));
    ps_data[1] = ((databuf1[3]) | (databuf1[4] << 8) | (databuf1[5] << 16));
    ps_data[2] = ((databuf2[0]) | (databuf2[1] << 8) | (databuf2[2] << 16));
    ps_data[3] = ((databuf2[3]) | (databuf2[4] << 8) | (databuf2[5] << 16));
    DEBUG_PRINTF(" %d %d %d %d \r\n",  ps_data[0], ps_data[1], ps_data[2], ps_data[3]);
}


void hx3918_vin_check(uint16_t led_vin)
{
    low_vbat_flag = 0;
    if(led_vin < 3700)
    {
        low_vbat_flag = 1;
    }
}


void hx3918_ppg_on(void)
{
    hx3918_write_reg(0x01, 0x00);
    hx3918_delay(5);
}

void hx3918_ppg_off(void)
{
    #ifdef SAR_ALG_LIB
    if (get_hr_sar_switch()) {
        hx3918_write_reg(0x6a,0x00); // 增加sar 寄存器作为sar 是否开启判断
    }
    #endif

    hx3918_write_reg(0x2a, 0x00);
    hx3918_write_reg(0x2b, 0x00);
    hx3918_write_reg(0x16, 0x00);
    hx3918_write_reg(0x01, 0x01);
}


void hx3918_data_reset(void)
{
    #if defined(TIMMER_MODE)
    hx3918_ppg_timer_cfg(false);
    hx3918_agc_timer_cfg(false);
    #elif defined(INT_MODE)
    hx3918_gpioint_cfg(false);
    #endif

    #if defined(HRS_ALG_LIB)
    hx3918_hrs_data_reset();
    #endif

    #if defined(SPO2_ALG_LIB)
    hx3918_spo2_data_reset();
    #endif

    #if defined(HRV_ALG_LIB)
    hx3918_hrv_data_reset();
    #endif

    TYHX_LOG("Complete hx3918 data reset!\n");
}


void Efuse_Mode_Check(void)
{
    uint8_t REG_45_E, REG_46_E, REG_47_E, REG_48_E;
    uint8_t chip_vision_check = 0;

    hx3918_read_reg(0x47, &chip_vision_check);
    if((chip_vision_check >> 6) > 0)
    {
        TYHX_LOG("chip_vision_check = %d, return!\n", chip_vision_check);
        return;
    }

    hx3918_write_reg(0x4b, 0x10);
    hx3918_write_reg(0x4d, 0x18);
    hx3918_write_reg(0x4e, 0x40);
    hx3918_write_reg(0x4C, 0x04);
    hx3918_write_reg(0x4C, 0x00);

    hx3918_read_reg(0x45, &REG_45_E);
    hx3918_read_reg(0x46, &REG_46_E);
    hx3918_read_reg(0x47, &REG_47_E);
    hx3918_read_reg(0x48, &REG_48_E);

    hx3918_write_reg(0X4B, 0x20);
    hx3918_write_reg(0x45, REG_45_E);
    hx3918_write_reg(0x46, REG_46_E);
    hx3918_write_reg(0x47, REG_47_E);
    hx3918_write_reg(0x48, REG_48_E);
    hx3918_write_reg(0X4B, 0x00);

    hx3918_write_reg(0x4d, 0x20);
    hx3918_write_reg(0x4e, 0x00);
    hx3918_write_reg(0x4C, 0x00);

    TYHX_LOG("Complete !\n");
}


bool hx3918_init(WORK_MODE_T mode)
{
    work_mode_flag = mode;
    hx3918_data_reset();
    hx3918_vin_check(3800);
    hx3918_ppg_on();
    //Efuse_Mode_Check(); //ic出场已经做好Efuse,不用调用

    switch (work_mode_flag)
    {
        case HRS_MODE: //心率测试模式
        case RRI_MODE:
            #if 1 //ndef SAR_ALG_LIB
            if (get_hr_living_switch()) {
                tyhx_hrs_set_living(2, 7, 15);  // qu=15  std=30
            } else {
                tyhx_hrs_set_living(0, 0, 0);   // qu=15  std=30
            }
            #endif
            if(SENSOR_OP_FAILED == hx3918_hrs_enable())
            {
                return false;
            }
            break;

        case LIVING_MODE:
            #ifdef CHECK_LIVING_LIB
            if(SENSOR_OP_FAILED == hx3918_hrs_enable())
            {
                return false;
            }
            #endif
            break;

        case SPO2_MODE: //血氧测试模式
            #ifdef SPO2_DATA_CALI
            hx3918_spo2_data_cali_init();
            #endif

            #ifdef SPO2_ALG_LIB
            tyhx_spo2_para_usuallyadjust(SPO2_LOW_XCORR_THRE, SPO2_LOW_SNR_THRE, COUNT_BLOCK_NUM, \
                                            SPO2_BASE_LINE_INIT, SPO2_SLOPE, SPO2_GSEN_POW_THRE);

            tyhx_spo2_para_barelychange(MEAN_NUM, SOP2_DEGLITCH_THRE, SPO2_REMOVE_JUMP_THRE, \
                                        SPO2_LOW_CLIP_END_TIME, SPO2_LOW_CLIP_DN, SPO2_NORMAL_CLIP_DN, \
                                        IR_AC_TOUCH_THRE, IR_FFT_POW_THRE, SPO2_CALI, SLOPE_PARA_MAX, \
                                        SLOPE_PARA_MIN);
            if(SENSOR_OP_FAILED == hx3918_spo2_enable())
            {
                return false;
            }
            #endif
            break;

        case HRV_MODE: //压力检测模式
            #ifdef HRV_ALG_LIB
            if(SENSOR_OP_FAILED == hx3918_hrv_enable())
            {
                return false;
            }
            break;
            #endif

        case WEAR_MODE: //独立佩戴检测模式
            #ifdef CHECK_TOUCH_LIB
            if(SENSOR_OP_FAILED == hx3918_check_touch_enable())
            {
                return false;
            }
            #endif
            break;

        case FT_LEAK_LIGHT_MODE: //产测漏光测试模式
            if (!hx3918_chip_check())
            {
                AGC_LOG("hx3918 check id failed!\r\n");
                return false;
            }
            hx3918_factroy_test(LEAK_LIGHT_TEST);
            break;

        case FT_GRAY_CARD_MODE:
            hx3918_factroy_test(GRAY_CARD_TEST);
            break;

        case FT_INT_TEST_MODE:
            hx3918_factroy_test(FT_INT_TEST);
            #if defined(INT_MODE)
            hx3918_gpioint_cfg(true);
            #endif
            break;

        case LAB_TEST_MODE:
            #ifdef LAB_TEST
            if(SENSOR_OP_FAILED == hx3918_lab_test_enable())
            {
                return false;
            }
            #endif
            break;

        default:
            break;
    }

    return true;
}


void hx3918_agc_Int_handle(void)
{
    switch (work_mode_flag)
    {
        case HRS_MODE:
        case RRI_MODE:
        {
            #ifdef HRS_ALG_LIB
            HRS_CAL_SET_T cal;
            cal = PPG_hrs_agc();
            if(cal.work)
            {
                AGC_LOG("AGC: led_drv=%d,ledDac=%d,ambDac=%d,ledstep=%d,rf=%d\r\n", \
                cal.led_cur, cal.led_idac, cal.amb_idac,cal.led_step,cal.ontime);
            }
            #endif
            break;
        }
        case LIVING_MODE:
        {
            #ifdef HRS_ALG_LIB
            HRS_CAL_SET_T cal;
            cal = PPG_hrs_agc();
            if(cal.work)
            {
                TYHX_LOG("AGC: led_drv=%d,ledDac=%d,ambDac=%d,ledstep=%d,rf=%d\r\n", \
                cal.led_cur, cal.led_idac, cal.amb_idac,cal.led_step,cal.ontime);
            }
            #endif
            break;
        }
        case HRV_MODE:
        {
            #ifdef HRV_ALG_LIB
            HRV_CAL_SET_T cal;
            cal = PPG_hrv_agc();
            if(cal.work)
            {
                AGC_LOG("AGC: led_drv=%d,ledDac=%d,ambDac=%d,ledstep=%d,rf=%d\r\n", \
                cal.led_cur, cal.led_idac, cal.amb_idac,cal.led_step,cal.ontime);
            }
            #endif
            break;
        }
        case SPO2_MODE:
        {
            #ifdef SPO2_ALG_LIB
            SPO2_CAL_SET_T cal;
            cal = PPG_spo2_agc();
            if(cal.work)
            {
                AGC_LOG("INT_AGC: Rled_drv=%d,Irled_drv=%d,RledDac=%d,IrledDac=%d,ambDac=%d,Rledstep=%d,Irledstep=%d,Rrf=%d,Irrf=%d,\r\n",\
                cal.red_cur, cal.ir_cur,cal.red_idac,cal.ir_idac,cal.amb_idac,cal.red_led_step,cal.red_led_step,cal.ontime,cal.state);
            }
            #endif
            break;
        }
        case LAB_TEST_MODE:
            #ifdef LAB_TEST
            hx3918_lab_test_Int_handle();
            #endif
        default:
            break;
    }
}

void agc_timeout_handler(void * p_context)
{
    #ifdef TIMMER_MODE
    TYHX_LOG(" work_mode_flag=%d\n", work_mode_flag);
    switch (work_mode_flag)
    {
        case HRS_MODE:
        case RRI_MODE:
        {
            #ifdef HRS_ALG_LIB
            HRS_CAL_SET_T cal;
            cal = PPG_hrs_agc();
            if(cal.work)
            {
                AGC_LOG("AGC: led_drv=%d,ledDac=%d,ambDac=%d,ledstep=%d,rf=%d\n", \
                        cal.led_cur, cal.led_idac, cal.amb_idac, cal.led_step, cal.ontime);
            }
            #endif
            break;
        }
        case LIVING_MODE:
        {
            #ifdef HRS_ALG_LIB
            HRS_CAL_SET_T cal;
            cal = PPG_hrs_agc();
            if(cal.work)
            {
                AGC_LOG("AGC: led_drv=%d,ledDac=%d,ambDac=%d,ledstep=%d,rf=%d\n", \
                cal.led_cur, cal.led_idac, cal.amb_idac, cal.led_step, cal.ontime);
            }
            #endif
            break;
        }
        case HRV_MODE:
        {
            #ifdef HRV_ALG_LIB
            HRV_CAL_SET_T cal;
            cal = PPG_hrv_agc();
            if(cal.work)
            {
                AGC_LOG("AGC: led_drv=%d,ledDac=%d,ambDac=%d,ledstep=%d,rf=%d\n", \
                cal.led_cur, cal.led_idac, cal.amb_idac, cal.led_step, cal.ontime);
            }
            #endif
            break;
        }
        case SPO2_MODE:
        {
            #ifdef SPO2_ALG_LIB
            SPO2_CAL_SET_T cal;
            cal = PPG_spo2_agc();
            if(cal.work)
            {
                AGC_LOG("AGC: Rled_drv=%d,Irled_drv=%d,RledDac=%d,IrledDac=%d,ambDac=%d,Rledstep=%d,Irledstep=%d,Rrf=%d,Irrf=%d,\n", \
                cal.red_cur,cal.ir_cur,cal.red_idac,cal.ir_idac,cal.amb_idac,cal.red_led_step,cal.red_led_step,cal.ontime,cal.state);
            }
            #endif
            break;
        }
        case LAB_TEST_MODE:
        {
            #ifdef LAB_TEST
            hx3918_lab_test_Int_handle();
            #endif
        }
        default:
            break;
    }
    #endif
}


#ifdef HRS_ALG_LIB
void hx3918_hrs_ppg_read_data(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;

    uint8_t       ii = 0;
    hrs_results_t alg_results = {MSG_HRS_ALG_NOT_OPEN,0,0,0,0};
    hx3918_hrs_wear_msg_code_t hrs_wear_status = MSG_HRS_INIT;
    int32_t *PPG_buf = &(ppg_s_dat.green_data[0]);
    int32_t *ir_buf = &(ppg_s_dat.ir_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    int16_t gsen_fifo_x_send[32] = {0};
    int16_t gsen_fifo_y_send[32] = {0};
    int16_t gsen_fifo_z_send[32] = {0};
    HRS_CAL_SET_T cal_value = get_hrs_agc_status();

    #ifdef HR_VECTOR
    for(ii=0; ii<8; ii++)
    {
        PPG_buf_vec[ii] = hrm_input_data[hrs_send_cnt+ii];
        gsen_fifo_x[ii] = gsen_input_data_x[hrs_send_cnt+ii];
        gsen_fifo_y[ii] = gsen_input_data_y[hrs_send_cnt+ii];
        gsen_fifo_z[ii] = gsen_input_data_z[hrs_send_cnt+ii];
    }
    hrs_send_cnt = hrs_send_cnt+8;
    *count = 8;
    tyhx_hrs_alg_send_data(PPG_buf_vec, *count, 0, gsen_fifo_x, gsen_fifo_y, gsen_fifo_z);

    #else
    if(0 == hx3918_hrs_read(&ppg_s_dat))
    {
        return;
    }

    #ifndef GSEN_40MS_TIMMER
    // readFifoByHrsModule();
    #endif

    DEBUG_PRINTF(" count = %d\n", *count);
    data->ppg_data = &ppg_s_dat;

    #ifdef GSENSER_DATA
    hx3918_get_gsensor_data(*count);

    for(ii=0; ii<*count; ii++)
    {
        gsen_fifo_x_send[ii] = gsen_fifo_x[ii];//gsen_fifo_x[32-*count+ii];
        gsen_fifo_y_send[ii] = gsen_fifo_y[ii];//gsen_fifo_y[32-*count+ii];
        gsen_fifo_z_send[ii] = gsen_fifo_z[ii];//gsen_fifo_z[32-*count+ii];

        data->gsen_fifo_x_send[ii] = gsen_fifo_x_send[ii];
        data->gsen_fifo_y_send[ii] = gsen_fifo_y_send[ii];
        data->gsen_fifo_z_send[ii] = gsen_fifo_z_send[ii];

        DEBUG_PRINTF("HX_data: %d/%d  %d %d %d %d %d %d\n", ii, *count, PPG_buf[ii], ir_buf[ii], \
                    gsen_fifo_x[ii], gsen_fifo_y[ii], gsen_fifo_z[ii], ppg_s_dat.green_cur);
    }
    #endif
    #endif /* HR_VECTOR end*/
}

void hx3918_hrs_ppg_glao_process(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;
    if (data->ppg_data == NULL) {
        TYHX_ERR("read fail!\n");
        return;
    }

    hrs_results_t alg_results = {MSG_HRS_ALG_NOT_OPEN,0,0,0,0};
    hx3918_hrs_wear_msg_code_t hrs_wear_status = MSG_HRS_INIT;

    int32_t *PPG_buf = &(data->ppg_data->green_data[0]);
    int32_t *ir_buf = &(data->ppg_data->ir_data[0]);
    uint8_t *count = &(data->ppg_data->count);
    int16_t *gsen_fifo_x_send = data->gsen_fifo_x_send;
    int16_t *gsen_fifo_y_send = data->gsen_fifo_y_send;
    int16_t *gsen_fifo_z_send = data->gsen_fifo_z_send;

    HRS_CAL_SET_T cal_value = get_hrs_agc_status();
    hrs_wear_status = hx3918_hrs_get_wear_status();
    hrsresult.wearstatus = hrs_wear_status;

    if((MSG_HRS_WEAR == hrs_wear_status) && (1 == s_ppg_state))
    {
        tyhx_hrs_alg_send_data(PPG_buf, *count, gsen_fifo_x_send, gsen_fifo_y_send, gsen_fifo_z_send, cal_value.led_idac);
    }

    if (1 == s_ppg_state)
    {
        alg_results = tyhx_hrs_alg_get_results();
    }
    hrsresult.lastesthrs = alg_results.hr_result;
    hrsresult.lastesthrv = alg_results.rri_std;

    if (get_hr_living_switch() && (MSG_HRS_WEAR == hrs_wear_status))
    {
        if ((alg_results.living_status != 1) && (alg_results.data_cnt >= 300))
        {
            hrsresult.wearstatus = MSG_HRS_NO_WEAR;
        }
    }

    DEBUG_PRINTF("hrsresult.wearstatus=%d, data_cnt:%d, HR=%d, HRV=%d.\n", hrs_wear_status, alg_results.data_cnt, alg_results.hr_result, alg_results.stress);

    #ifdef BP_CUSTDOWN_ALG_LIB
    bp_alg_results = tyhx_alg_get_bp_results();
    TYHX_LOG("bp up_value: %d, down_value: %d\n", bp_alg_results.sbp, bp_alg_results.dbp);
    #endif

    set_hr_result(hrsresult.lastesthrs);
    set_touch_result(hrsresult.wearstatus);
    set_hrv_stress_result(alg_results.stress);
#ifdef BP_CUSTDOWN_ALG_LIB
    if (get_current_hr_sensor_device()->tag == TAG_BP) {
        hr_sensor_result[2] = (uint8_t)bp_alg_results.dbp;
        hr_sensor_result[3] = (uint8_t)bp_alg_results.sbp;
    }
#endif
}

#if 0
void hx3918_hrs_ppg_Int_handle(void)
{
    uint8_t       ii = 0;
    hrs_results_t alg_results = {MSG_HRS_ALG_NOT_OPEN,0,0,0,0};
    hx3918_hrs_wear_msg_code_t hrs_wear_status = MSG_HRS_INIT;
    int32_t *PPG_buf = &(ppg_s_dat.green_data[0]);
    int32_t *ir_buf = &(ppg_s_dat.ir_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    int16_t gsen_fifo_x_send[32] = {0};
    int16_t gsen_fifo_y_send[32] = {0};
    int16_t gsen_fifo_z_send[32] = {0};
    HRS_CAL_SET_T cal_value = get_hrs_agc_status();

    #ifdef HR_VECTOR
    for(ii=0; ii<8; ii++)
    {
        PPG_buf_vec[ii] = hrm_input_data[hrs_send_cnt+ii];
        gsen_fifo_x[ii] = gsen_input_data_x[hrs_send_cnt+ii];
        gsen_fifo_y[ii] = gsen_input_data_y[hrs_send_cnt+ii];
        gsen_fifo_z[ii] = gsen_input_data_z[hrs_send_cnt+ii];
    }
    hrs_send_cnt = hrs_send_cnt+8;
    *count = 8;
    tyhx_hrs_alg_send_data(PPG_buf_vec, *count, 0, gsen_fifo_x, gsen_fifo_y, gsen_fifo_z);

    #else
    if(0 == hx3918_hrs_read(&ppg_s_dat))
    {
        return;
    }

    #ifndef GSEN_40MS_TIMMER
    // readFifoByHrsModule();
    #endif

    DEBUG_PRINTF(" count = %d\n", *count);

    #ifdef GSENSER_DATA
    hx3918_get_gsensor_data(*count);

    for(ii=0; ii<*count; ii++)
    {
        gsen_fifo_x_send[ii] = gsen_fifo_x[ii];//gsen_fifo_x[32-*count+ii];
        gsen_fifo_y_send[ii] = gsen_fifo_y[ii];//gsen_fifo_y[32-*count+ii];
        gsen_fifo_z_send[ii] = gsen_fifo_z[ii];//gsen_fifo_z[32-*count+ii];
        DEBUG_PRINTF("HX_data: %d/%d  %d %d %d %d %d %d\n", ii, *count, PPG_buf[ii], ir_buf[ii], \
                    gsen_fifo_x[ii], gsen_fifo_y[ii], gsen_fifo_z[ii], ppg_s_dat.green_cur);
    }
    #endif
    hrs_wear_status = hx3918_hrs_get_wear_status();
    hrsresult.wearstatus = hrs_wear_status;

    if((MSG_HRS_WEAR == hrs_wear_status) && (1 == s_ppg_state))
    {
        tyhx_hrs_alg_send_data(PPG_buf, *count, gsen_fifo_x_send, gsen_fifo_y_send, gsen_fifo_z_send, cal_value.led_idac);
    }
    #endif /* HR_VECTOR end*/

    if (1 == s_ppg_state)
    {
        alg_results = tyhx_hrs_alg_get_results();
    }
    hrsresult.lastesthrs = alg_results.hr_result;
    hrsresult.lastesthrv = alg_results.rri_std;

    if (get_hr_living_switch() && (MSG_HRS_WEAR == hrs_wear_status))
    {
        if ((alg_results.living_status != 1) && (alg_results.data_cnt >= 300))
        {
            hrsresult.wearstatus = MSG_HRS_NO_WEAR;
        }
    }

    DEBUG_PRINTF("hrsresult.wearstatus=%d, HR=%d, HRV=%d\n", hrs_wear_status, alg_results.hr_result, alg_results.stress);
    hx3918_set_offwrist_status((uint8_t)hrsresult.wearstatus);

    #ifdef BP_CUSTDOWN_ALG_LIB
    bp_alg_results = tyhx_alg_get_bp_results();
    TYHX_LOG("bp up_value: %d, down_value: %d\n", bp_alg_results.sbp, bp_alg_results.dbp);
    #endif

    xq_hr_sensor_result[0] = (uint32_t)hrsresult.lastesthrs;
    xq_hr_sensor_result[1] = (uint32_t)hrsresult.lastesthrv;
    #ifdef BP_CUSTDOWN_ALG_LIB
    xq_hr_sensor_result[2] = (uint32_t)bp_alg_results.dbp;
    xq_hr_sensor_result[3] = (uint32_t)bp_alg_results.sbp;
    #endif
    xq_hr_sensor_result[4] = (uint32_t)hrsresult.wearstatus;

    //TYHX_LOG("living=%d",hrsresult.hr_living);
    #ifdef HRS_BLE_APP
    {
        rawdata_vector_t rawdata;
        for(ii=0; ii<*count; ii++)
        {
            rawdata.vector_flag = HRS_VECTOR_FLAG;
            rawdata.data_cnt = alg_results.data_cnt-*count+ii;
            rawdata.hr_result = alg_results.hr_result;
            rawdata.red_raw_data = PPG_buf[ii];
            rawdata.ir_raw_data = ir_buf[ii];
            rawdata.gsensor_x = gsen_fifo_x[ii];
            rawdata.gsensor_y = gsen_fifo_y[ii];
            rawdata.gsensor_z = gsen_fifo_z[ii];
            rawdata.red_cur = ppg_s_dat.green_cur;
            rawdata.ir_cur = alg_results.hrs_alg_status;

            ble_rawdata_vector_push(rawdata);
        }
    }
    ble_rawdata_send_handler();
    #endif
}
#endif
#endif

void hx3918_rri_ppg_read_data(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;
    uint8_t       ii = 0;
    int32_t *PPG_buf = &(ppg_s_dat.green_data[0]);
    int32_t *ir_buf = &(ppg_s_dat.ir_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    int16_t gsen_fifo_x_send[32] = {0};
    int16_t gsen_fifo_y_send[32] = {0};
    int16_t gsen_fifo_z_send[32] = {0};

    #ifdef HR_VECTOR
    for(ii=0; ii<8; ii++)
    {
        PPG_buf_vec[ii] = hrm_input_data[hrs_send_cnt+ii];
        gsen_fifo_x[ii] = gsen_input_data_x[hrs_send_cnt+ii];
        gsen_fifo_y[ii] = gsen_input_data_y[hrs_send_cnt+ii];
        gsen_fifo_z[ii] = gsen_input_data_z[hrs_send_cnt+ii];
    }
    hrs_send_cnt = hrs_send_cnt+8;
    *count = 8;
    tyhx_hrs_alg_send_data(PPG_buf_vec, *count, 0, gsen_fifo_x, gsen_fifo_y, gsen_fifo_z);

    #else
    if(0 == hx3918_hrs_read(&ppg_s_dat))
    {
        return;
    }

    DEBUG_PRINTF(" count = %d\n", *count);
    data->ppg_data = &ppg_s_dat;

    for(ii=0; ii<*count; ii++)
    {
        #ifdef GSENSER_DATA
        gsen_fifo_x_send[ii] = gsen_fifo_x[ii];//gsen_fifo_x[32-*count+ii];
        gsen_fifo_y_send[ii] = gsen_fifo_y[ii];//gsen_fifo_y[32-*count+ii];
        gsen_fifo_z_send[ii] = gsen_fifo_z[ii];//gsen_fifo_z[32-*count+ii];

        data->gsen_fifo_x_send[ii] = gsen_fifo_x_send[ii];
        data->gsen_fifo_y_send[ii] = gsen_fifo_y_send[ii];
        data->gsen_fifo_z_send[ii] = gsen_fifo_z_send[ii];

        DEBUG_PRINTF("HX_data: %d/%d  %d %d %d %d %d %d\n", ii, *count, PPG_buf[ii], ir_buf[ii], \
                    gsen_fifo_x[ii], gsen_fifo_y[ii], gsen_fifo_z[ii], ppg_s_dat.green_cur);
        #else
        DEBUG_PRINTF("HX_data: %d/%d  %d %d %d \n", ii, *count, PPG_buf[ii], ir_buf[ii], ppg_s_dat.green_cur);
        #endif
    }
    #endif /* HR_VECTOR end*/
}

void hx3918_rri_ppg_glao_process(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;
    if (data->ppg_data == NULL) {
        TYHX_ERR("read fail!\n");
        return;
    }

    uint8_t       ii = 0;
    hrs_results_t alg_results = {MSG_HRS_ALG_NOT_OPEN,0,0,0,0};
    hx3918_hrs_wear_msg_code_t hrs_wear_status = MSG_HRS_INIT;

    int32_t *PPG_buf = &(data->ppg_data->green_data[0]);
    int32_t *ir_buf = &(data->ppg_data->ir_data[0]);
    uint8_t *count = &(data->ppg_data->count);
    HRS_CAL_SET_T cal_value = get_hrs_agc_status();
    uint32_t hx3918_rri_alg_results = 0;

    hrs_wear_status = hx3918_hrs_get_wear_status();
    hrsresult.wearstatus = hrs_wear_status;

    if (MSG_HRS_WEAR == hrs_wear_status)
    {
        tyhx_hrs_alg_send_data(PPG_buf, *count, data->gsen_fifo_x_send, data->gsen_fifo_y_send, data->gsen_fifo_z_send, cal_value.led_idac);
    }

    alg_results = tyhx_hrs_alg_get_results();
    hx3918_rri_alg_results = alg_results.rri;

    if (get_hr_living_switch() && (MSG_HRS_WEAR == hrs_wear_status))
    {
        if ((alg_results.living_status != 1) && (alg_results.data_cnt >= 300))
        {
            hrsresult.wearstatus = MSG_HRS_NO_WEAR;
        }
    }

    printf("hrsresult.wearstatus=%d  RRI=%d\n", hrs_wear_status, hx3918_rri_alg_results);

    set_rri_result(hx3918_rri_alg_results);
    set_touch_result(hrs_wear_status);
}

#if 0
void hx3918_rri_ppg_Int_handle(void)
{
    uint8_t       ii = 0;
    hrs_results_t alg_results = {MSG_HRS_ALG_NOT_OPEN,0,0,0,0};
    hx3918_hrs_wear_msg_code_t hrs_wear_status = MSG_HRS_INIT;
    int32_t *PPG_buf = &(ppg_s_dat.green_data[0]);
    int32_t *ir_buf = &(ppg_s_dat.ir_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    int16_t gsen_fifo_x_send[32] = {0};
    int16_t gsen_fifo_y_send[32] = {0};
    int16_t gsen_fifo_z_send[32] = {0};
    HRS_CAL_SET_T cal_value = get_hrs_agc_status();
    uint32_t hx3918_rri_alg_results = 0;

    #ifdef HR_VECTOR
    for(ii=0; ii<8; ii++)
    {
        PPG_buf_vec[ii] = hrm_input_data[hrs_send_cnt+ii];
        gsen_fifo_x[ii] = gsen_input_data_x[hrs_send_cnt+ii];
        gsen_fifo_y[ii] = gsen_input_data_y[hrs_send_cnt+ii];
        gsen_fifo_z[ii] = gsen_input_data_z[hrs_send_cnt+ii];
    }
    hrs_send_cnt = hrs_send_cnt+8;
    *count = 8;
    tyhx_hrs_alg_send_data(PPG_buf_vec, *count, 0, gsen_fifo_x, gsen_fifo_y, gsen_fifo_z);

    #else
    if(0 == hx3918_hrs_read(&ppg_s_dat))
    {
        return;
    }

    DEBUG_PRINTF(" count = %d\n", *count);
    for(ii=0; ii<*count; ii++)
    {
        #ifdef GSENSER_DATA
        gsen_fifo_x_send[ii] = gsen_fifo_x[ii];//gsen_fifo_x[32-*count+ii];
        gsen_fifo_y_send[ii] = gsen_fifo_y[ii];//gsen_fifo_y[32-*count+ii];
        gsen_fifo_z_send[ii] = gsen_fifo_z[ii];//gsen_fifo_z[32-*count+ii];
        DEBUG_PRINTF("HX_data: %d/%d  %d %d %d %d %d %d\n", ii, *count, PPG_buf[ii], ir_buf[ii], \
                    gsen_fifo_x[ii], gsen_fifo_y[ii], gsen_fifo_z[ii], ppg_s_dat.green_cur);
        #else
        DEBUG_PRINTF("HX_data: %d/%d  %d %d %d \n", ii, *count, PPG_buf[ii], ir_buf[ii], ppg_s_dat.green_cur);
        #endif
    }
    hrs_wear_status = hx3918_hrs_get_wear_status();
    hrsresult.wearstatus = hrs_wear_status;

    if (MSG_HRS_WEAR == hrs_wear_status)
    {
        tyhx_hrs_alg_send_data(PPG_buf, *count, gsen_fifo_x_send, gsen_fifo_y_send, gsen_fifo_z_send, cal_value.led_idac);
    }
    #endif /* HR_VECTOR end*/

    alg_results = tyhx_hrs_alg_get_results();
    hx3918_rri_alg_results = alg_results.rri;

    if (get_hr_living_switch() && (MSG_HRS_WEAR == hrs_wear_status))
    {
        if ((alg_results.living_status != 1) && (alg_results.data_cnt >= 300))
        {
            hrsresult.wearstatus = MSG_HRS_NO_WEAR;
        }
    }
    hx3918_set_offwrist_status((uint8_t)hrsresult.wearstatus);

    printf("hrsresult.wearstatus=%d  RRI=%d\n", hrs_wear_status, hx3918_rri_alg_results);
    xq_hr_sensor_result[1] = hx3918_rri_alg_results;
    xq_hr_sensor_result[4] = (uint32_t)hrsresult.wearstatus;

    //TYHX_LOG("living=%d",hrsresult.hr_living);
}
#endif

#ifdef SPO2_ALG_LIB
void hx3918_spo2_ppg_read_data(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;

    uint8_t        ii = 0;
    SPO2_CAL_SET_T cal = get_spo2_agc_status();
    int32_t *green_buf = &(ppg_s_dat.green_data[0]);
    int32_t *red_buf = &(ppg_s_dat.red_data[0]);
    int32_t *ir_buf = &(ppg_s_dat.ir_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    int16_t gsen_fifo_x_send[32] = {0};
    int16_t gsen_fifo_y_send[32] = {0};
    int16_t gsen_fifo_z_send[32] = {0};

    #ifdef SPO2_VECTOR
    for(ii=0; ii<8; ii++)
    {
        red_buf_vec[ii] = vec_red_data[spo2_send_cnt+ii];
        ir_buf_vec[ii] = vec_ir_data[spo2_send_cnt+ii];
        green_buf_vec[ii] = vec_green_data[spo2_send_cnt+ii];
    }
    spo2_send_cnt = spo2_send_cnt+8;
    *count = 8;

    for(ii=0; ii<10; ii++)
    {
        gsen_fifo_x[ii] = vec_red_data[spo2_send_cnt1+ii];;
        gsen_fifo_y[ii] = vec_ir_data[spo2_send_cnt1+ii];;
        gsen_fifo_z[ii] = vec_green_data[spo2_send_cnt1+ii];;
    }
    spo2_send_cnt1 = spo2_send_cnt1+10;
    hx3918_spo2_alg_send_data(red_buf_vec, ir_buf_vec, green_buf_vec, *count, gsen_fifo_x, gsen_fifo_y, gsen_fifo_z);

    #else
    if(0 == hx3918_spo2_read(&ppg_s_dat))
    {
        return;
    }

    data->ppg_data = &ppg_s_dat;

    #ifndef GSEN_40MS_TIMMER
    //readFifoByHrsModule();
    #endif

    #ifdef GSENSER_DATA
    hx3918_get_gsensor_data(*count);

    for(ii=0; ii<*count; ii++)
    {
        gsen_fifo_x_send[ii] = gsen_fifo_x[ii];//gsen_fifo_x[32-*count+ii];
        gsen_fifo_y_send[ii] = gsen_fifo_y[ii];//gsen_fifo_y[32-*count+ii];
        gsen_fifo_z_send[ii] = gsen_fifo_z[ii];//gsen_fifo_z[32-*count+ii];

        data->gsen_fifo_x_send[ii] = gsen_fifo_x_send[ii];
        data->gsen_fifo_y_send[ii] = gsen_fifo_y_send[ii];
        data->gsen_fifo_z_send[ii] = gsen_fifo_z_send[ii];

        DEBUG_PRINTF("HX_data: %d/%d %d %d %d %d %d %d %d %d %d\n" , (1+ii), *count,\
                    red_buf[ii], ir_buf[ii] , cal.red_idac, cal.ir_idac, cal.red_cur, cal.ir_cur, \
                    gsen_fifo_x[ii], gsen_fifo_y[ii], gsen_fifo_z[ii]);
    }
    #endif
    #endif /* SPO2_VECTOR end*/
}

void hx3918_spo2_ppg_glao_process(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;
    if (data->ppg_data == NULL) {
        TYHX_ERR("read fail!\n");
        return;
    }

    spo2_results_t alg_results = {MSG_SPO2_ALG_NOT_OPEN,0,0,0,0,0,0};
    SPO2_CAL_SET_T cal = get_spo2_agc_status();
    hx3918_spo2_wear_msg_code_t spo2_wear_status = MSG_SPO2_INIT;//MSG_SPO2_WEAR;
    int32_t *green_buf = &(data->ppg_data->green_data[0]);
    int32_t *red_buf = &(data->ppg_data->red_data[0]);
    int32_t *ir_buf = &(data->ppg_data->ir_data[0]);
    uint8_t *count = &(data->ppg_data->count);

    spo2_wear_status = hx3918_spo2_get_wear_status();
    hrsresult.wearstatus = spo2_wear_status;
    if((MSG_SPO2_WEAR == spo2_wear_status) && (1 == s_ppg_state))
    {
        tyhx_spo2_alg_send_data(red_buf, ir_buf, green_buf, cal.red_idac, cal.ir_idac, cal.green_idac, data->gsen_fifo_x_send, data->gsen_fifo_y_send, data->gsen_fifo_z_send, *count);
    }

    if(1 == s_ppg_state)
    {
        alg_results = tyhx_spo2_alg_get_results();
    }
    hrsresult.lastestspo2 = alg_results.spo2_result;
    hrsresult.lastesthrs = alg_results.hr_result;
    DEBUG_PRINTF("hrsresult.wearstatus=%d, data_cnt=%d, SPO2=%d\n", spo2_wear_status, alg_results.data_cnt, hrsresult.lastestspo2);

    set_spo2_result(hrsresult.lastestspo2);
    set_touch_result(hrsresult.wearstatus);
}

#if 0
void hx3918_spo2_ppg_Int_handle(void)
{
    uint8_t        ii = 0;
    spo2_results_t alg_results = {MSG_SPO2_ALG_NOT_OPEN,0,0,0,0,0,0};
    SPO2_CAL_SET_T cal = get_spo2_agc_status();
    hx3918_spo2_wear_msg_code_t spo2_wear_status = MSG_SPO2_INIT;//MSG_SPO2_WEAR;
    int32_t *green_buf = &(ppg_s_dat.green_data[0]);
    int32_t *red_buf = &(ppg_s_dat.red_data[0]);
    int32_t *ir_buf = &(ppg_s_dat.ir_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    int16_t gsen_fifo_x_send[32] = {0};
    int16_t gsen_fifo_y_send[32] = {0};
    int16_t gsen_fifo_z_send[32] = {0};
    #ifdef SPO2_DATA_CALI
    int32_t red_data_cali, ir_data_cali;
    #endif

    #ifdef SPO2_VECTOR
    for(ii=0; ii<8; ii++)
    {
        red_buf_vec[ii] = vec_red_data[spo2_send_cnt+ii];
        ir_buf_vec[ii] = vec_ir_data[spo2_send_cnt+ii];
        green_buf_vec[ii] = vec_green_data[spo2_send_cnt+ii];
    }
    spo2_send_cnt = spo2_send_cnt+8;
    *count = 8;

    for(ii=0; ii<10; ii++)
    {
        gsen_fifo_x[ii] = vec_red_data[spo2_send_cnt1+ii];;
        gsen_fifo_y[ii] = vec_ir_data[spo2_send_cnt1+ii];;
        gsen_fifo_z[ii] = vec_green_data[spo2_send_cnt1+ii];;
    }
    spo2_send_cnt1 = spo2_send_cnt1+10;
    hx3918_spo2_alg_send_data(red_buf_vec, ir_buf_vec, green_buf_vec, *count, gsen_fifo_x, gsen_fifo_y, gsen_fifo_z);

    #else
    if(0 == hx3918_spo2_read(&ppg_s_dat))
    {
        return;
    }
    #ifndef GSEN_40MS_TIMMER
    //readFifoByHrsModule();
    #endif

    #ifdef GSENSER_DATA
    hx3918_get_gsensor_data(*count);

    for(ii=0; ii<*count; ii++)
    {
        gsen_fifo_x_send[ii] = gsen_fifo_x[ii];//gsen_fifo_x[32-*count+ii];
        gsen_fifo_y_send[ii] = gsen_fifo_y[ii];//gsen_fifo_y[32-*count+ii];
        gsen_fifo_z_send[ii] = gsen_fifo_z[ii];//gsen_fifo_z[32-*count+ii];
        DEBUG_PRINTF("HX_data: %d/%d %d %d %d %d %d %d %d %d %d\n" , (1+ii), *count,\
                    red_buf[ii], ir_buf[ii] , cal.red_idac, cal.ir_idac, cal.red_cur, cal.ir_cur, \
                    gsen_fifo_x[ii], gsen_fifo_y[ii], gsen_fifo_z[ii]);
    }
    #endif

    spo2_wear_status = hx3918_spo2_get_wear_status();
    hrsresult.wearstatus = spo2_wear_status;
    if((MSG_SPO2_WEAR == spo2_wear_status) && (1 == s_ppg_state))
    {
        tyhx_spo2_alg_send_data(red_buf, ir_buf, green_buf, cal.red_idac, cal.ir_idac, cal.green_idac, gsen_fifo_x, gsen_fifo_y, gsen_fifo_z, *count);
    }
    #endif /*SPO2_VECTOR end*/

    if(1 == s_ppg_state)
    {
        alg_results = tyhx_spo2_alg_get_results();
    }
    hrsresult.lastestspo2 = alg_results.spo2_result;
    hrsresult.lastesthrs = alg_results.hr_result;
    DEBUG_PRINTF("hrsresult.wearstatus=%d, SPO2=%d\n", spo2_wear_status, hrsresult.lastestspo2);

    xq_hr_sensor_result[0] = (uint32_t)hrsresult.lastesthrs;
    xq_hr_sensor_result[1] = (uint32_t)hrsresult.lastestspo2;
    xq_hr_sensor_result[4] = (uint32_t)hrsresult.wearstatus;

    //xq_debug("xq_hr_sensor_result: %d %d %d \n" , xq_hr_sensor_result[0], xq_hr_sensor_result[1], xq_hr_sensor_result[4]);

    hx3918_set_offwrist_status((uint8_t)hrsresult.wearstatus);

    #ifdef HRS_BLE_APP
    {
        rawdata_vector_t rawdata;
        for(ii=0; ii<*count; ii++)
        {
            #ifdef SPO2_DATA_CALI
            ir_data_cali = hx3918_ir_data_cali(ir_buf[ii]);
            red_data_cali = hx3918_red_data_cali(red_buf[ii]);
            rawdata.red_raw_data = red_data_cali;
            rawdata.ir_raw_data = ir_data_cali;
            #else
            rawdata.red_raw_data = red_buf[ii];
            rawdata.ir_raw_data = ir_buf[ii];
            #endif

            rawdata.vector_flag = SPO2_VECTOR_FLAG;
            //rawdata.data_cnt = alg_results.data_cnt-*count+ii;
            rawdata.data_cnt = cal.green_idac;
            rawdata.hr_result = alg_results.spo2_result;
            //rawdata.gsensor_x = gsen_fifo_x[ii];
            //rawdata.gsensor_y = gsen_fifo_y[ii];
            //rawdata.gsensor_z = gsen_fifo_z[ii];
            rawdata.gsensor_x = green_buf[ii]>>5;
            rawdata.gsensor_y = cal.red_idac;
            rawdata.gsensor_z = cal.ir_idac;
            rawdata.red_cur = cal.red_cur;
            rawdata.ir_cur = cal.ir_cur;
            ble_rawdata_vector_push(rawdata);
        }
    }
    ble_rawdata_send_handler();
    #endif
}
#endif
#endif

#ifdef HRV_ALG_LIB
void hx3918_hrv_ppg_read_data(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;

    uint8_t ii = 0;
    uint8_t *count = &(ppg_s_dat.count);

    #ifdef HRV_TESTVEC
    int32_t hrm_raw_data;
    hrm_raw_data = vec_data[vec_data_cnt];
    vec_data_cnt++;
    alg_hrv_results = hx3918_hrv_alg_send_data(hrm_raw_data, 0, 0);

    #else
    if(NULL == hx3918_hrv_read(&ppg_s_dat))
    {
        return;
    }
    #ifdef GSENSER_DATA
    for(ii=0; ii<*count; ii++)
    {
        //DEBUG_PRINTF("HX_data:%d/%d %d\n" ,1+ii,*count,PPG_buf[ii]);
    }
    #endif
    #endif
    data->ppg_data = &ppg_s_dat;
}

void hx3918_hrv_ppg_glao_process(void *buf)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)buf;
    if (data->ppg_data == NULL) {
        TYHX_ERR("read fail!\n");
        return;
    }

    uint8_t ii = 0;
    hrv_results_t alg_hrv_results = {MSG_HRV_ALG_NOT_OPEN,0,0,0,0,0};
    int32_t *PPG_buf = &(data->ppg_data->green_data[0]);
    int32_t *ir_buf = &(data->ppg_data->ir_data[0]);
    uint8_t *count = &(data->ppg_data->count);

    hx3918_hrv_wear_msg_code_t wear_mode;

    wear_mode = hx3918_hrv_get_wear_status();
    hrsresult.wearstatus = wear_mode;
    if(MSG_HRV_WEAR == wear_mode)
    {
        alg_hrv_results = tyhx_hrv_alg_send_bufdata(PPG_buf, *count, 0, 0, 0);
        hrsresult.lastesthrv = alg_hrv_results.hrv_result;
        TYHX_LOG("get the hrv = %d\n",alg_hrv_results.hrv_result);
    }

    set_touch_result(hrsresult.wearstatus);
    hr_sensor_result[2] = (uint8_t)alg_hrv_results.hrv_result;
    hr_sensor_result[3] = (uint8_t)alg_hrv_results.hrv_result;
}

#if 0
void hx3918_hrv_ppg_Int_handle(void)
{
    uint8_t        ii = 0;
    hrv_results_t alg_hrv_results = {MSG_HRV_ALG_NOT_OPEN,0,0,0,0,0};
    int32_t *PPG_buf = &(ppg_s_dat.green_data[0]);
    int32_t *ir_buf = &(ppg_s_dat.ir_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    hx3918_hrv_wear_msg_code_t wear_mode;

    #ifdef HRV_TESTVEC
    int32_t hrm_raw_data;
    hrm_raw_data = vec_data[vec_data_cnt];
    vec_data_cnt++;
    alg_hrv_results = hx3918_hrv_alg_send_data(hrm_raw_data, 0, 0);

    #else
    if(NULL == hx3918_hrv_read(&ppg_s_dat))
    {
        return;
    }
    #ifdef GSENSER_DATA
    for(ii=0; ii<*count; ii++)
    {
        //DEBUG_PRINTF("HX_data:%d/%d %d\n" ,1+ii,*count,PPG_buf[ii]);
    }
    #endif

    wear_mode = hx3918_hrv_get_wear_status();
    hrsresult.wearstatus = wear_mode;
    if(MSG_HRV_WEAR == wear_mode)
    {
        //alg_hrv_results = tyhx_hrv_alg_send_bufdata(PPG_buf, *count, 0, 0, 0);
        //hrsresult.lastesthrv = alg_hrv_results.hrv_result;
        //TYHX_LOG("get the hrv = %d\n",alg_hrv_results.hrv_result);
    }
    #endif

    #ifdef HRS_BLE_APP
    {
        rawdata_vector_t rawdata;

        HRS_CAL_SET_T cal= get_hrs_agc_status();
        for(ii=0; ii<*count; ii++)
        {
            rawdata.vector_flag = HRS_VECTOR_FLAG;
            rawdata.data_cnt = 0;
            rawdata.hr_result = alg_hrv_results.hrv_result;
            rawdata.red_raw_data = PPG_buf[ii];
            rawdata.ir_raw_data = 0;
            rawdata.gsensor_x = gsen_fifo_x[ii];
            rawdata.gsensor_y = gsen_fifo_y[ii];
            rawdata.gsensor_z = gsen_fifo_z[ii];
            rawdata.red_cur = cal.led_cur;
            rawdata.ir_cur = 0;
            ble_rawdata_vector_push(rawdata);
        }
    }
    ble_rawdata_send_handler();
    #endif
}
#endif
#endif

#ifdef CHECK_TOUCH_LIB
hx3918_wear_msg_code_t hx3918_wear_check_touch(void)
{
    uint8_t count = 0;
    uint8_t retry_cnt = 0;
    hx3918_wear_msg_code_t hx3918_check_mode_status;

    hx3918_check_touch_enable();

    do {
        hx3918_delay(160); //120

        #ifdef SAR_ALG_LIB
        hx3918_report_prox_status();
        #endif

        count = hx3918_check_touch_read(&ppg_s_dat);
        hx3918_check_mode_status = hx3918_check_touch(ppg_s_dat.s_buf, count);

        if (hx3918_check_mode_status) {
            break;
        }
    } while(retry_cnt++ < 1);

    hrsresult.wearstatus = hx3918_check_mode_status;

    return hx3918_check_mode_status;
}


void hx3918_wear_ppg_Int_handle(void)
{
    uint8_t count = 0;
    uint8_t ii = 0;
    hx3918_wear_msg_code_t hx3918_check_mode_status = MSG_NO_WEAR;

    count = hx3918_check_touch_read(&ppg_s_dat);
    hx3918_check_mode_status = hx3918_check_touch(ppg_s_dat.s_buf, count);
    hrsresult.wearstatus = hx3918_check_mode_status;
    set_touch_result(hrsresult.wearstatus);

    #ifdef HRS_BLE_APP
    {
        rawdata_vector_t rawdata;
        //for(ii=0; ii<*count; ii++)
        //app_ctrl_test = true;
        {
            rawdata.vector_flag = HRS_VECTOR_FLAG;
            rawdata.data_cnt = 0;
            rawdata.hr_result = 0;
            rawdata.red_raw_data = 0;
            rawdata.ir_raw_data = glp[0];
            rawdata.gsensor_x = gbl[0];
            rawdata.gsensor_y = gdiff[1];
            rawdata.gsensor_z = nv_base_data[0];
            rawdata.red_cur = 0;
            rawdata.ir_cur = 0;

            ble_rawdata_vector_push(rawdata);
        }
    }
    ble_rawdata_send_handler();
    #endif
}
#endif

#ifdef CHECK_LIVING_LIB
void hx3918_living_Int_handle(void)
{
    uint8_t ii = 0;
    hx3918_living_results_t living_alg_results = {MSG_LIVING_NO_WEAR,0,0,0};

    int32_t *PPG_buf = &(ppg_s_dat.green_data[0]);
    uint8_t *count = &(ppg_s_dat.count);
    hx3918_hrs_wear_msg_code_t hrs_wear_status = MSG_HRS_NO_WEAR;
    int16_t gsen_fifo_x_send[32] = {0};
    int16_t gsen_fifo_y_send[32] = {0};
    int16_t gsen_fifo_z_send[32] = {0};

    if(0 == hx3918_hrs_read(&ppg_s_dat))
    {
        return;
    }

    #ifndef GSEN_40MS_TIMMER
    // readFifoByHrsModule();
    #endif

    for(ii=0; ii<*count; ii++)
    {
        gsen_fifo_x_send[ii] = gsen_fifo_x[32-*count+ii];
        gsen_fifo_y_send[ii] = gsen_fifo_y[32-*count+ii];
        gsen_fifo_z_send[ii] = gsen_fifo_z[32-*count+ii];
        DEBUG_PRINTF("%d/%d %d %d %d %d %d %d\n", (1+ii), *count, PPG_buf[ii], ir_buf[ii], \
                    gsen_fifo_x[ii], gsen_fisignal_qualityfo_y[ii], gsen_fifo_z[ii], hrs_s_dat.agc_green);
    }

    living_alg_results = hx3918_living_get_results();
    TYHX_LOG("%d %d %d %d\n",living_alg_results.data_cnt,living_alg_results.motion_status,living_alg_results.signal_quality,living_alg_results.wear_status);
    set_touch_result(living_alg_results.wear_status);
}
#endif


void hx3918_lab_test_Int_handle(void)
{
    #ifdef LAB_TEST
    #if defined(TIMMER_MODE)
    uint32_t data_buf[4];
    hx3918_lab_test_read_packet(data_buf);
    DEBUG_PRINTF("%d %d %d %d\n", data_buf[0], data_buf[1], data_buf[2], data_buf[3]);

    #else
    uint8_t count = 0;
    int32_t buf[32];
    count = hx3918_read_fifo_data(buf, 2, 1);
    for (uint8_t i=0; i<count; i++)
    {
        //DEBUG_PRINTF("%d/%d %d %d\r\n" ,1+i,count,buf[i*2],buf[i*2+1]);
    }
    #endif
    #endif
}

int get_hr_sar_switch(void)
{
    return 1;
}

int get_hr_living_switch(void)
{
    return 0;
}

#if 0
void hx3918_ppg_Int_handle(void * p_context)
{
    #if defined(INT_MODE)
    hx3918_agc_Int_handle();
    #endif
    #ifdef SAR_ALG_LIB
    if (get_hr_sar_switch()) {
        hx3918_report_prox_status();
    }
    #endif

    TYHX_LOG("work_mode: %d \n", work_mode_flag);
    switch(work_mode_flag)
    {
    case HRS_MODE:
        #ifdef HRS_ALG_LIB
        hx3918_hrs_ppg_Int_handle();
        #endif
        break;

    case SPO2_MODE:
        #ifdef SPO2_ALG_LIB
        hx3918_spo2_ppg_Int_handle();
        #endif
        break;

    case HRV_MODE:
        #ifdef HRV_ALG_LIB
        hx3918_hrv_ppg_Int_handle();
        #endif
        break;

    case WEAR_MODE:
        #ifdef CHECK_TOUCH_LIB
        hx3918_wear_ppg_Int_handle();
        #endif
        break;

    case LAB_TEST_MODE:
        #ifdef LAB_TEST
        hx3918_lab_test_Int_handle();
        #endif

    case RRI_MODE:
        #ifdef HRS_ALG_LIB
        hx3918_rri_ppg_Int_handle();
        #endif
        break;

    default:
        TYHX_LOG("No current mode!\n");
        break;
    }
}

//void ppg_timeout_handler(void * p_context)
void heart_rate_meas_timeout_handler(void * p_context)
{
    hx3918_ppg_Int_handle(p_context);
}

void hx3918_gesensor_Int_handle(void)
{
    //readFifoByHrsModule();
    #ifdef GSENSER_DATA
    uint8_t ii = 0;
    AxesRaw_t gsen_buf = {0};

    if((WEAR_MODE == work_mode_flag) || (NULL==p_gsensor_fun) || (NULL==p_gsensor_fun->read_xyz_fun))
    {
        return;
    }
    p_gsensor_fun->read_xyz_fun(&gsen_buf);

    for(ii=0; ii<9; ii++)
    {
        gsen_fifo_x[ii] = gsen_fifo_x[ii+1];
        gsen_fifo_y[ii] = gsen_fifo_y[ii+1];
        gsen_fifo_z[ii] = gsen_fifo_z[ii+1];
    }
    gsen_fifo_x[9] = gsen_buf.AXIS_X << 2;
    gsen_fifo_y[9] = gsen_buf.AXIS_Y << 2;
    gsen_fifo_z[9] = gsen_buf.AXIS_Z << 2;
    //TYHX_LOG("gsen_x=%d gsen_y=%d gsen_z=%d\n", gsen_fifo_x[9], gsen_fifo_y[9], gsen_fifo_z[9]);
    #endif
}


void gsen_read_timeout_handler(void * p_context)
{
    #if defined(INT_MODE)
    hx3918_agc_Int_handle();
    #endif

    #ifdef GSEN_40MS_TIMMER
    hx3918_gesensor_Int_handle();
    #endif

    #ifdef LAB_TEST_INT_MODE
    if(work_mode_flag == LAB_TEST_MODE)// add ericy 20210127
    {
        hx3690l_lab_test_read();
    }
    #endif
}
#endif

#endif
#endif
