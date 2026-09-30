/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-09-22 17:39:10
 * @LastEditTime: 2024-08-28 10:21:41
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/
#ifndef __VC921x_SAMPLE_RESULT_H__
#define __VC921x_SAMPLE_RESULT_H__


#define VC921x_PPGADJ_REAL_EN (1) /* 使能后会缓存每次调整的电流电阻与PPG一一对应，需要200byte左右的RAM */
/****************************************************************************
drviver vc921x RAM:
core+driver: 400bytes + fifo_data_memory <= 1kb
fifo_data_memory static:  128*2 + 64*(2*2+2*1) = 448 bytes
fifo_data_memory dynamic: 128*x + 64*(2*y+2*z) = 0~448 bytes
fifo_data_memory fixdync:
*/
#define VC921x_USE_STATIC_MEMORY  (0)  
#define VC921x_USE_FIXDYNC_MEMORY (1) /* memory is allocated when the device is registered and freed when the device is deregistered */
#define VC921x_USE_MEMORY_SELECT (VC921x_USE_STATIC_MEMORY)
#define VC921x_PPGSLOT_BUFFER_NUM (64) /* memory_buffer(40~64) = enable_ppgslot_num * ( VC921x_PPGSLOT_BUFFER_NUM * sizeof(unsigned short int) ) */
#define VC921x_PS2SLOT_BUFFER_NUM (32) /* memory_buffer(20~32) = enable_bioslot_num * ( VC921x_PS2SLOT_BUFFER_NUM * sizeof(unsigned short int) ) + 1*( VC921x_PS2SLOT_BUFFER_NUM * sizeof(unsigned short int) ) */

/* ps sample frequency config, if work_fast,the frequency=12.5hz, otherwise is 5hz 
[0] ps=  5hz~200ms, fifo_time=1000ms, 800ms, 600ms, 400ms, 200ms
[1] ps=(1000/520)hz~520ms, fifo_time=520ms(25hz), 260ms(50hz), 130ms(100hz), user defined time, ps-fifo working on the same frequency (~9201,VC30F). 
    !!!notice: need config bio_param_time @ vc30fx_core_com.h @ core30fx_set_bioslot_config
[2]........
*/
#define VC921x_PS_WORK_FREQUENCY_CONFIG (0)

/* ppg/ps slot parameter description:
slot_config: structure handle.
enwork: slot configuration enable work, 0-disbale, 1-work_ppg, 2-work_ps.
freqsel: frequency selection, 0-ppg_frequency, 1-ps_frequency. vc921x_core_com.h:enum@VC921x_FREQ_SEL.
storefifo: fifo configuration, 0-nofifo,1-infifo, available when slot_freq_sel is ps_frequency. @VC921x_STORE_FIFO.
current: ppg_slot work current set(0x00~0x7f).
resistance: ppg_slot work resistance set(0~13).
*/
#define VC921x_SLOT_PARAM_CONFIG(slot_config, enwork, freqsel, storefifo, current, resistance) \
    {                                                                                          \
        slot_config.slot_enwork = enwork;                                                      \
        slot_config.slot_freq_sel = freqsel;                                                   \
        slot_config.slot_storefifo = storefifo;                                                \
        slot_config.slot_current = current;                                                    \
        slot_config.slot_resistance = resistance;                                              \
    }
#define VC921x_PPG_SLOT_PARAM_CONFIG(slot_config, current, resistance) VC921x_SLOT_PARAM_CONFIG(slot_config, 1, VC921x_FREQ_PPG, VC921x_IN_STORE, current, resistance)
/*------PS slot default use slot2------*/
#define VC921x_PS_SLOT_PARAM_CONFIG(slot_config, storefifo, current, resistance) VC921x_SLOT_PARAM_CONFIG(slot_config, 2, VC921x_FREQ_PS, storefifo, current, resistance)
/* bio slot parameter description:
bio_config: structure handle.
inn_enable: inside slot configuration enable work, @VC921x_CFG_FUNC.
ext_enable: external slot configuration enable work, @VC921x_CFG_FUNC.
fifo_mode: fifo and ppgmode configuration, @VC921x_BIO_MODE.
*/
#define VC921x_BIO_SLOT_PARAM_CONFIG(bio_config, inn_enable, ext_enable, fifo_mode )         \
    {                                                                                        \
        bio_config.bioinn_enwork = inn_enable;                                               \
        bio_config.bioext_enwork = ext_enable;                                               \
        bio_config.biofifo_mode  = fifo_mode;                                                \
    }
/* tmp slot parameter description:
tmp_config: structure handle.
inn_enable: inside slot configuration enable work, @VC921x_CFG_FUNC.
ext_enable: external slot configuration enable work, @VC921x_CFG_FUNC.
setcur: external slot config work current(0~7).
*/
#define VC921x_TMP_SLOT_PARAM_CONFIG(tmp_config, slot0_enable, slot1_enable, setcur) \
    {                                                                            \
        tmp_config.tempslot0_enwork = slot0_enable;                                  \
        tmp_config.tempslot1_enwork = slot1_enable;                                  \
        tmp_config.tempslot0_setcur = setcur;                                      \
		tmp_config.tempslot1_setcur = setcur;                                      \
    }

/****************************************************************
 * structures:vc921x_sample_info_t
 ***************************************************************/
#if	VC921x_PPGADJ_REAL_EN
typedef struct
{
	unsigned char flag;
	unsigned char ppg_idx;
	unsigned char ppg_cur;
	unsigned char ppg_res;
}vc921x_ppg_info;
#endif
		
typedef struct
{
    /* slot_config */
    unsigned char slot_enwork;    /* slot_enwork, 0-disbale, 1-work_ppg, 2-work_ps. */
    unsigned char slot_freq_sel;  /* 0-ppg_frequency, 1-ps_frequency. vc921x_core_com.h, @VC921x_FREQ_SEL. */
    unsigned char slot_storefifo; /* 0-nofifo,1-infifo, available when slot_freq_sel is ps_frequency. */
    unsigned char slot_led_sel;   /* 0-green led, 1-red led, 2-infrared led */
    /* slot_variable_config */
    unsigned char slot_current;    /* 0~0x7F */
    unsigned char slot_resistance; /* 0~13/0~23 */
    /* slot_result */
    unsigned short int env_data;
    union
    {
        unsigned short int ps_data;
        unsigned short int pre_data;
    } u;
    unsigned char ppg_num;
    unsigned char ppg_buffer[VC921x_PPGSLOT_BUFFER_NUM*3]; /* 按字节存储，可以节省最大RAM */
#if VC921x_PPGADJ_REAL_EN		
		vc921x_ppg_info ppg_infomation[VC921x_PPGSLOT_BUFFER_NUM];
#endif
} vc921x_sample_slot_t;

typedef struct
{
    /* bio_slot config */
    unsigned char bioinn_enwork;
    unsigned char bioext_enwork;
    unsigned char biofifo_mode;      /* @VC921x_BIO_MODE */
    /* temp_slot config */
    unsigned char tempslot0_enwork;
    unsigned char tempslot0_setcur;
    unsigned char tempslot1_enwork;
    unsigned char tempslot1_setcur;
    /* extern result */
    unsigned char bio_fifo_num;
    unsigned short int bioinn_data;
    unsigned short int bioext_data;
    unsigned short int bioabs_calc; /* abs(base-ext_now)?thh */
    unsigned short int temp0_data;
    unsigned short int temp1_data;
    unsigned short int tempref_data;
    unsigned short int bioinn_buffer[VC921x_PS2SLOT_BUFFER_NUM];
    unsigned short int bioext_buffer[VC921x_PS2SLOT_BUFFER_NUM];
} vc921x_sample_extra_t;

typedef struct
{
	unsigned char ic_type_id;
	unsigned char ic_ficv_id;
	unsigned short int ppg_div; /* ppg_frequency  = 20K           / ppg_div */
	unsigned char ps_div;       /* ps_frequency   = ppg_frequency / ps_div */
	unsigned char fifo_div;     /* fifo_frequency = ps_frequency  / fifo_div */
	unsigned char hold_div;			/* ps/fifo_frequency = ppg_frequency  / hold_div */
	unsigned char drop_div;			/* ps/fifo_frequency = ppg_frequency  / drop_div */
	unsigned char fifo_enable;  /* fifo_enable = 1*/
	unsigned char fifo_format;  /* fifo_format,0:16bit, 1:24bit */
	unsigned char adc_resolution; /*  */
	unsigned char wear_drop_flag; /* send original data flag as drop event happens  */
	vc921x_sample_extra_t extra_result;
	vc921x_sample_slot_t slot_result[3];
} vc921x_sample_info_t;

static inline unsigned int VC921x_GET_SLOT_SAMPLE_DATA( vc921x_sample_info_t* psample_info, unsigned char slot_index, unsigned char ppg_index )
{
    if( psample_info->fifo_format == 0 )
    {
        return (psample_info->slot_result[slot_index].ppg_buffer[ppg_index*2]<<8) + (psample_info->slot_result[slot_index].ppg_buffer[ppg_index*2+1] );
    }
    else
    {
        return (psample_info->slot_result[slot_index].ppg_buffer[ppg_index*3]<<16) + (psample_info->slot_result[slot_index].ppg_buffer[ppg_index*3+1]<<8) + (psample_info->slot_result[slot_index].ppg_buffer[ppg_index*3+2] );
    }
}
static inline unsigned int VC921x_GET_SLOT_PS_DATA( vc921x_sample_info_t* psample_info, unsigned char ppg_index )
{
    return (psample_info->slot_result[2].ppg_buffer[ppg_index*2]<<8) + (psample_info->slot_result[2].ppg_buffer[ppg_index*2+1] );
}

#endif /* __VC921x_SAMPLE_RESULT_H__ */
