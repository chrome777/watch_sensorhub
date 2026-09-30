#ifndef __STK3AEX_H__
#define __STK3AEX_H__

#include <stdint.h>
#include "stk3aex_ver.h"
#include "sensor.h"

extern uint8_t stk3aex_pid_list[2];

#define STK3AEX_DEV_NAME         "stk3aex "

#define STK3AEX_FORWARD_SLAVE_ADDR  0x48

#define STK3AEX_ALS_ENABLE
//#define ALS_MID_FIR
//#define STK_FIFO_ENABLE
//#define STK_ALS_AGC_ENABLE
#define STK_ALS_CALI

#ifdef ALS_PS_SEPARATE
    #undef STK3AEX_ALS_ENABLE
#endif

#ifdef ALS_MID_FIR
    #ifndef STK3AEX_ALS_ENABLE
        #undef ALS_MID_FIR
    #endif
#endif

#ifdef ALS_MID_FIR
#define STK_ALS_MID_FIR_LEN              5
#define MAX_ALS_FIR_LEN                  32

typedef struct {
    uint16_t raw[STK_ALS_MID_FIR_LEN];
    uint32_t number;
    uint32_t index;
} STK3AEX_data_filter;
#endif // ALS_MID_FIR

/*ALSPS REGS*/
#define STK_STATE_REG                           0x00
#define STK_IT_FAST1_REG                        0x02
#define STK_IT_FAST2_REG                        0x03
#define STK_SAMPLE_FAST1_REG                    0x05
#define STK_SAMPLE_FAST2_REG                    0x06
#define STK_SAMPLE_SLOW1_REG                    0x07
#define STK_SAMPLE_SLOW2_REG                    0x08
#define STK_THDH1_ALS_REG                       0x0A
#define STK_THDH2_ALS_REG                       0x0B
#define STK_THDL1_ALS_REG                       0x0C
#define STK_THDL2_ALS_REG                       0x0D
#define STK_FLAG_REG                            0x10
#define STK_DATA1_ALS_REG                       0x13
#define STK_DATA2_ALS_REG                       0x14
#define STK_DATA_AGC_REG                        0x17
#define STK_FLG_ALS_AGC_REG                     0x18
#define STK_FLKCTRL_REG                         0x3D
#define STK_PDT_ID_REG                          0x3E
#define STK_RESERVED_REG                        0x3F
#define STK_PRSTCTRL_REG                        0x4D
#define STK_SAMPLE_FLK1_REG                     0x4E
#define STK_SAMPLE_FLK2_REG                     0x4F
#define STK_FIFO_CTRL1_REG                      0x60
#define STK_FIFO_CTRL2_REG                      0x61
#define STK_FIFO_WMLV_REG                       0x62
#define STK_FIFO_CTRL3_REG                      0x63
#define STK_FIFO_FCNT1_REG                      0x64
#define STK_FIFO_FCNT2_REG                      0x65
#define STK_FIFO_OUT_REG                        0x66
#define STK_FIFO_FLAG_REG                       0x67
#define STK_FIFO_CTRL4_REG                      0x68
#define STK_SRAMCTRL_REG                        0x69
#define STK_AGC_CTRL1_REG                       0x6A
#define STK_AGC_CTRL2_REG                       0x6B
#define STK_AGC_12B_REG                         0x6C
#define STK_IT_SLOW1_REG                        0x6E
#define STK_IT_SLOW2_REG                        0x6F
#define STK_SW_RESET_REG                        0x80
#define STK_ALSCTRL_REG                         0xA4

/*********************************************
* Register control                           *
*********************************************/
/* Define state reg */
#define STK_STATE_EN_ALS_SHIFT                  1
#define STK_STATE_EN_ALS_MASK                   0x02
#define STK_ALS_PRS_MASK                        0x03

/* Define flag reg */
#define STK_FLG_ALSDR_SHIFT                     7
#define STK_FLG_ALSSAT_SHIFT                    2

#define STK_INT_ALS_SHIFT                       3

#define STK_FLG_ALSDR_MASK                      0x80
#define STK_FLG_ALSINT_MASK                     0x20
#define STK_FLG_ALSSAR_MASK                     0x04
#define STK_INT_ALS                             0x08

/*********************************************
* Parameters control                         *
*********************************************/
#define STK3AEX_ALS_SLOW_MODE                   0X00
#define STK3AEX_ALS_FAST_MODE                   0X01

#define STK_ALS_PRS1                            0x00
#define STK_ALS_PRS2                            0x01
#define STK_ALS_PRS4                            0x02
#define STK_ALS_PRS8                            0x03

#define STK_ALS_IT_396US                        0x03
#define STK_ALS_IT_495US                        0x04
#define STK_ALS_IT_594US                        0x05
#define STK_ALS_IT_693US                        0x06
#define STK_ALS_IT_792US                        0x07

#define STK_ALS_IT_12_5MS                       0x7E
#define STK_ALS_IT_16_83MS                      0xAA
#define STK_ALS_IT_25MS                         0xFC
#define STK_ALS_IT_50MS                         0x1F9
#define STK_ALS_IT_75MS                         0x2F5
#define STK_ALS_IT_100MS                        0x3FF

#define STK_SAMPLE_TIME_25MS                    0xF9
#define STK_SAMPLE_TIME_50MS                    0x1F3
#define STK_SAMPLE_TIME_100MS                   0x3E7
#define STK_SAMPLE_TIME_125MS                   0x4E1
#define STK_SAMPLE_TIME_150MS                   0x5DB
#define STK_SAMPLE_TIME_200MS                   0x7CF
#define STK_SAMPLE_TIME_500MS                   0x1387
#define STK_SAMPLE_TIME_550MS                   0x157B

#define STK_IT_H(IT)                            ((IT & 0xF00) >> 8)
#define STK_IT_L(IT)                            (IT & 0xFF)
#define STK_IT(H, L)                             (((H & 0xF) << 4) | L)
#define STK_SAMPLE_TIME_H(ST)                   ((ST & 0x7F00) >> 8)
#define STK_SAMPLE_TIME_L(ST)                   (ST & 0xFF)

#define STK_ALS_GAIN_LEVEL0                     0x00    //0.00390625
#define STK_ALS_GAIN_LEVEL1                     0x10    //0.015625
#define STK_ALS_GAIN_LEVEL2                     0x20    //0.0625
#define STK_ALS_GAIN_LEVEL3                     0x30    //0.125
#define STK_ALS_GAIN_LEVEL4                     0x40    //0.25
#define STK_ALS_GAIN_LEVEL5                     0x50    //0.5
#define STK_ALS_GAIN_LEVEL6                     0x60    //1
#define STK_ALS_GAIN_LEVEL7                     0x70    //2
#define STK_ALS_GAIN_LEVEL8                     0x80    //4
#define STK_ALS_GAIN_LEVEL9                     0x90    //16
#define STK_ALS_GAIN_LEVEL10                    0xA0    //64
#define STK_ALS_GAIN_LEVEL11                    0xB0    //256
#define STK_ALS_GAIN_LEVEL12                    0xC0    //512
#define STK_ALS_GAIN_LEVEL13                    0xD0    //1024
#define STK_ALS_GAIN_LEVEL14                    0xE0    //2048
#define STK_ALS_GAIN_LEVEL15                    0xF0    //4096
#define STK_ALS_DEFAULF_GAIN_LEVEL              STK_ALS_GAIN_LEVEL11

#ifdef STK_FIFO_ENABLE
#define  STK_FIFO_SEL_DATA_ALS0             0x00
#define  STK_FIFO_SEL_DATA_ALS1             0x01
#define  STK_FIFO_SEL_DATA_ALS0_ALS1        0x02

#define  STK3AEX_FIFO_MODE_OFF              0x00
#define  STK3AEX_FIFO_MODE_BYPASS           0x10
#define  STK3AEX_FIFO_MODE_NORMAL           0x20
#define  STK3AEX_FIFO_MODE_STREAM           0x30

#define  STK3AEX_FLG_FIFO_OVR_MASK          0x80
#define  STK3AEX_FLG_FIFO_WM_MASK           0x10
#define  STK3AEX_FLG_FIFO_FULL_MASK         0x01

#define STK_FIFO_I2C_READ_FRAME             128//get fifo data one time
#define STK_FIFO_I2C_READ_FRAME_TARGET      128
#endif

#ifdef STK_ALS_AGC_ENABLE
    #define STK_ALS_AGC_EN_MASK                 0xC0
    #define STK_ALS_AGC_EN                      0x80
    #define STK_ALS_AGC_PRST1                   0X00
    #define STK_ALS_AGC_PRST2                   0X04
    #define STK_ALS_AGC_PRST3                   0X08
    #define STK_ALS_AGC_PRST4                   0X0C
    #define STK_ALS_AGC_LOW_HYST                0x01
    #define STK_ALS_AGC_HIGH_HYST               0x02
#endif

#ifdef STK_ALS_CALI
    #define STK3AEX_ALS0_CALI_TARGET_LUX         1000
    #define STK3AEX_ALS1_CALI_TARGET_LUX         1000
#endif

#ifdef STK_FIFO_ENABLE
    #define MAX_FIFO_BUF            1024
    #define FIFO_DATA_COUNT         STK_FIFO_I2C_READ_FRAME
#endif

#ifdef STK_ALS_CALI
typedef enum {
    STK3AEX_CALI_IDLE,
    STK3AEX_CALI_RUNNING,
    STK3AEX_CALI_POLLING_STATUS,
    STK3AEX_CALI_AWAITING_SAMPLE,
    STK3AEX_CALI_DONE
} stk3aex_calibration_status;
#endif

typedef struct stk3aex_cali_table {
    uint32_t als_version[2];
    uint32_t als_scale[2];
    uint32_t als_bias;
} stk3aex_cali_table;

typedef struct stk3aex_cali_info {
#ifdef STK_ALS_CALI
    stk3aex_calibration_status cali_status;
#endif
    stk3aex_cali_table cali_para;
    uint32_t cali_failed_count;
} stk3aex_cali_info;

/* platform data */
struct stk3aex_platform_data {
    uint32_t als_scale;
    bool als_is_dri;
    int int_pin;
    uint32_t int_flags;
};

//#define STK3AEX_ALS_REPORT(stk_data, data)  if ((stk_data)->als_report_cb)  ((stk_data)->als_report_cb(stk_data, data))
//typedef void (*STK_REPORT_CB)(struct stk3aex_data *, uint32_t);

struct stk3aex_data {
    struct stk3aex_platform_data    *pdata;
    //STK_REPORT_CB                   als_report_cb;
    // ALS parameters
#ifdef STK3AEX_ALS_ENABLE
    int32_t alsCali;
    uint16_t als_cali_data[2];
    stk3aex_cali_info cali_info;
#ifdef ALS_MID_FIR
    STK3AEX_data_filter als_data_filter;
#endif
#endif

    // Common parameters
    uint8_t PID;
    /* data for factory */
    uint8_t i2c_addr;
    uint16_t als0_raw_data;
    uint16_t als1_raw_data;
    uint32_t last_raw_data[2];
    uint32_t als_threshold_high;
    uint32_t als_threshold_low;
    uint8_t ledctrl_val;
    uint8_t state_val;
    bool als_rdy;
    bool alsPowerOn;
    bool als1_sel;
    uint32_t als0_gain_ratio;
    uint32_t als1_gain_ratio;
#ifdef STK_FIFO_ENABLE
    uint8_t fifo_data_type;
    uint8_t fifo_ctrl1_status;
    uint8_t fifo_ctrl2_status;
    uint16_t fifo_fcnt_thd;
    uint16_t fifo_frame_cnt;
    uint8_t fifo_frame_byte;
    uint16_t fifo_read_bytes;
    uint8_t fifo_raw_buf[MAX_FIFO_BUF]  __attribute__((aligned(32)));
    uint16_t fifo_data0[FIFO_DATA_COUNT];
    uint16_t fifo_data1[FIFO_DATA_COUNT];
    bool fifo_data_ready;
#endif
};

int stk3aex_set_sw_reset(struct stk3aex_data *alps_data);
int stk3aex_get_pid(struct stk3aex_data *alps_data);
int stk3aex_check_pid(uint8_t pid);
int stk3aex_set_alsps_conf(struct stk3aex_data *alps_data);
int stk3aex_set_als_sample_time(struct stk3aex_data *alps_data);
int stk3aex_set_default_als_thd(struct stk3aex_data *alps_data);

#ifdef STK_ALS_AGC_ENABLE
int stk3aex_get_agc_ctrl1(struct stk3aex_data *alps_data);
int stk3aex_agc_enable(struct stk3aex_data *alps_data, uint8_t Data);
int stk3aex_agc_disable(struct stk3aex_data *alps_data, uint8_t Data);
#else
int stk3aex_set_gain_level(struct stk3aex_data *alps_data);
#endif
int stk3aex_get_agc_status(struct stk3aex_data *alps_data);
int stk3aex_set_manual_gain_mode(struct stk3aex_data *alps_data);

int stk3aex_get_reg1(struct stk3aex_data *alps_data);
int stk3aex_set_reg1(struct stk3aex_data *alps_data, uint8_t Data);
int stk3aex_get_reg2(struct stk3aex_data *alps_data);
int stk3aex_set_reg2(struct stk3aex_data *alps_data, uint8_t Data);
int stk3aex_get_reg3(struct stk3aex_data *alps_data);
int stk3aex_get_pd_sel(struct stk3aex_data *alps_data, uint8_t Data);

int stk3aex_get_alsps_state(struct stk3aex_data *alps_data);

int stk3aex_set_als_power_on(struct stk3aex_data *alps_data, uint8_t State);
int stk3aex_set_als_power_off(struct stk3aex_data *alps_data, uint8_t State);

int stk3aex_set_it_slow(struct stk3aex_data *alps_data);
int stk3aex_get_power_status(struct stk3aex_data *alps_data);
int stk3aex_set_power_mode(struct stk3aex_data *alps_data, uint8_t power_state);

int stk3aex_read_flag_value(struct stk3aex_data *alps_data);
int stk3aex_get_als_status(struct stk3aex_data *alps_data, uint8_t flag);
int stk3aex_get_als_value(struct stk3aex_data *alps_data);
int stk3aex_als_notify(struct stk3aex_data *alps_data, uint8_t agc);

#ifdef STK_ALS_CALI
int stk3aex_cali_als(struct stk3aex_data *alps_data, uint8_t *data);
#endif

#ifdef STK_FIFO_ENABLE
int stk3aex_get_fifo_status(struct stk3aex_data *alps_data);
int stk3aex_set_fifoctrl1(struct stk3aex_data *alps_data);
int stk3aex_fifo_enable(struct stk3aex_data *alps_data, uint8_t status);
int stk3aex_fifo_disable(struct stk3aex_data *alps_data, uint8_t status);

int stk3aex_read_fifo_fcnt(struct stk3aex_data *alps_data);
int stk3aex_read_fifo_data(struct stk3aex_data *alps_data, uint8_t *data);
int stk3aex_get_fifo_value(struct stk3aex_data *alps_data);
#endif

#endif
