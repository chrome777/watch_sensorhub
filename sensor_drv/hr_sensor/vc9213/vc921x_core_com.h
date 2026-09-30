/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-09-22 17:39:10
 * @LastEditTime: 2024-04-09 15:26:54
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/
//!!!!!!注意：本头文件不允许用户自己包含及调用相关的API,仅允许vc921x_driver.c包含,避免出错或者是产生的ROM占用
//!!!!!!注意：本头文件不允许用户自己包含及调用相关的API,仅允许vc921x_driver.c包含,避免出错或者是产生的ROM占用
#ifndef __VC921x_CORE_COM_H__
#define __VC921x_CORE_COM_H__

#include "vc921x_sample_result.h"
#include "vc921x_driver_config.h"
#include "sensor_board_api.h"

/* 如果需要指定变量到对应的字段在次定义，且重新编译 */
#define CORE921x_DATA_RAM_SECTION //__attribute__((section(".core921xdata")))
#define CORE921x_FUNC_RAM_SECTION //__attribute__((section(".core921xfunc")))
/*============================================================================
 * CORE921x_DEBUG ：debug interface
 ===========================================================================*/
//#define CORE921x_DEBUG_VERSION
/* 在编译库的时候，-D CORE921x_DEBUG_VERSION 对代码进行分版本生成库(debug/release) */
#ifdef CORE921x_DEBUG_VERSION
extern void log_direct(unsigned int info, const char *fmt, ...);
#define CORE921x_DEBUG_LOG(fmt, ...)                                                   \
    do                                                                                 \
    {                                                                                  \
        log_direct((33 << 24), "[CORE921x_LOG]line(%d)" fmt, __LINE__, ##__VA_ARGS__); \
    } while (0)
#define CORE921x_DEBUG_ERR(fmt, ...)                                                   \
    do                                                                                 \
    {                                                                                  \
        log_direct((33 << 24), "[CORE921x_ERR]line(%d)" fmt, __LINE__, ##__VA_ARGS__); \
    } while (0)
#else
#define CORE921x_DEBUG_LOG(fmt, ...)
#define CORE921x_DEBUG_ERR(fmt, ...)
#endif

#if 0 // CORE921x_DEBUG_LOG example
extern int (*vc921x_dbglog_user)(const char *, ...);
#define CORE921x_DEBUG_LOG(fmt, ...)                                                           \
    do                                                                                         \
    {                                                                                          \
        if (vc921x_dbglog_user)                                                                \
            vc921x_dbglog_user("[CORE921x_LOG]%s(%d)" fmt, __func__, __LINE__, ##__VA_ARGS__); \
    } while (0)
#define CORE921x_DEBUG_ERR(fmt, ...)                                                           \
    do                                                                                         \
    {                                                                                          \
        if (vc921x_dbglog_user)                                                                \
            vc921x_dbglog_user("[CORE921x_ERR]%s(%d)" fmt, __func__, __LINE__, ##__VA_ARGS__); \
    } while (0)
//#else
#define CORE921x_DEBUG_LOG(fmt, ...)
#define CORE921x_DEBUG_ERR(fmt, ...)
#endif

/*============================================================================
 * IC resources marco
 ===========================================================================*/
 /* VC921x IC type ID */
#define VC921x_DEV_REV_ID  0x24
#define VC921x_FDY_VER_ID0 0x10

#define VC921x_FDY_VER_ID1 0x30

#define VC921x_DEFAULT_FREQ (20000) /* 20K */
/* work event */
#define VC921x_EVENT_BIO_FLOW (1 << 6)
#define VC921x_EVENT_INSAMPLE (1 << 5)
#define VC921x_EVENT_CONFLICT (1 << 4)
#define VC921x_EVENT_INTPS_RDY (1 << 3)
#define VC921x_EVENT_INTFIFO_RDY (1 << 2)
#define VC921x_EVENT_INTOVLOAD (1 << 1)
#define VC921x_EVENT_INTPPG_STA (1 << 0)
/* work status */
#define VC921x_STATUS_CH2_OVERLOAD (1 << 2)
#define VC921x_STATUS_CH1_OVERLOAD (1 << 1)
#define VC921x_STATUS_CH0_OVERLOAD (1 << 0)
/* enable event */
#define VC921x_EN_EVT_FREQ2 (1 << 3)
#define VC921x_EN_EVT_FIFO (1 << 2)
#define VC921x_EN_EVT_OVLD (1 << 1)
#define VC921x_EN_EVT_PPG (1 << 0)

typedef enum
{
    VC921x_CFG_DISABLE = 0,
    VC921x_CFG_ENABLE = 1,
} VC921x_CFG_FUNC;

typedef enum
{
    VC921x_PPG_SLOT_0 = 0,
    VC921x_PPG_SLOT_1 = 1,
    VC921x_PPG_SLOT_2 = 2, /* fix=ps */
} VC921x_PPG_SLOT_I;       /* 逻辑工作通道 */

typedef enum
{
    VC921x_PPG_TXCH_0 = 0, /* default:green */
    VC921x_PPG_TXCH_1 = 1, /* default: red */
    VC921x_PPG_TXCH_2 = 2, /* fix=ps,or irled */
} VC921x_PPG_TXCH_I;       /* 物理发光通道 */

typedef enum
{
    VC921x_FREQ_PPG = 0, /* high */
    VC921x_FREQ_PS = 1,  /* low */
} VC921x_FREQ_SEL;

typedef enum
{
    VC921x_NO_STORE = 0,
    VC921x_IN_STORE = 1,
} VC921x_STORE_FIFO;

typedef enum
{
    VC921x_IO_PUSH_PULL = 0,
    VC921x_IO_OPEN_DRAIN = 1,
} VC921x_IO_MODE;
typedef enum
{
    VC921x_IO_DIR_UP_EDGE = 0,
    VC921x_IO_DIR_DOWN_EDGE = 1,
} VC921x_IO_DIR;

typedef enum
{
    VC921x_IO_PULSE_TIM_100US = 0,
    VC921x_IO_PULSE_TIM_200US = 1,
    VC921x_IO_PULSE_TIM_400US = 2,
    VC921x_IO_PULSE_TIM_800US = 3,
} VC921x_IO_PULSE_TIM;

typedef enum
{
    VC921x_SAMPLE_TIM_50US = 0,
    VC921x_SAMPLE_TIM_100US = 1,
    VC921x_SAMPLE_TIM_150US = 2,
    VC921x_SAMPLE_TIM_200US = 3,
} VC921x_SAMPLE_TIM;

typedef enum
{
    VC921x_SLOT_CHSEL_NONE= 0,
    VC921x_SLOT_CHSEL_PD01= 1,
    VC921x_SLOT_CHSEL_PD10= 2,
    VC921x_SLOT_CHSEL_PD11= 3,
}VC921x_SLOT_CHSEL;

typedef enum
{
    VC921x_BIO_NOFIFO_PS_SGL= 0,
    VC921x_BIO_INFIFO_PS_SGL= 1,
    VC921x_BIO_INFIFO_PPG_SGL= 2,
    VC921x_BIO_INFIFO_PPG_SUM= 3,
}VC921x_BIO_MODE;

typedef enum
{
    VC921x_BIO_CHSEL_NONE= 0,
    VC921x_BIO_CHSEL_ETP0= 1,
    VC921x_BIO_CHSEL_ETP1= 2,
    VC921x_BIO_CHSEL_PD11= 3,
}VC921x_BIO_CHSEL;

typedef enum
{
    VC921x_TEMP_SLOT_INN = 0,
    VC921x_TEMP_SLOT_EXT0 = 1,
    VC921x_TEMP_SLOT_EXT1 = 2,
}VC921x_TEMP_SLOT;

typedef enum
{
    VC921x_ADC_RESOLUTION_16BIT = 0,
    VC921x_ADC_RESOLUTION_18BIT = 1,
    VC921x_ADC_RESOLUTION_20BIT = 2,
    VC921x_ADC_RESOLUTION_22BIT = 3,
}VC921x_ADC_RESOLUTION;

typedef enum
{
    VC921x_STOP_WORK_CMD = 0,
    VC921x_START_WORK_CMD,
    VC921x_RESET_SOFT_CMD,
    VC921x_WORK_CMD_NUM,
} VC921x_WORK_CMD;
/*============================================================================
 * VC921x_CORE_API
 ===========================================================================*/
/****************************************************************************
 * @description: 获取内核驱动版本信息
 * @param {char} **ppver
 * @return {int} 0(success),-1(read/write/ticks func_pointer error)
 ****************************************************************************/
static inline int core921x_read_software_version(char **ppver)
{
    extern int __core921x_read_software_version(char **ppver);
    return __core921x_read_software_version(ppver);
}

/****************************************************************************
 * @description: 读取ic的ID参数
 * @param {unsigned char} *pid1 版本ID
 * @param {unsigned char} *pid2 扩展ID
 * @return {int} 0(success),-1(read/write error),1(parameter error),2(ic_id error)
 ****************************************************************************/
static inline int core921x_read_id(unsigned char *pid1, unsigned char *pid2)
{
    extern int __core921x_read_id(unsigned char *pid1, unsigned char *pid2);
    return __core921x_read_id(pid1, pid2);
}

/****************************************************
 * @description: 读取中断事件和过载状态
 * @param {int} *pevt 事件状态
 * @param {unsigned char} *povsta 过载状态
 * @return {int} 0(success),-1(read/write error)
 ****************************************************/
static inline int core921x_read_event_status(unsigned char *pevt, unsigned char *povsta, unsigned char *pwindex_bak, unsigned char *pwindex_rel )
{
    extern int __core921x_read_event_status(unsigned char *pevt, unsigned char *povsta, unsigned char *pwindex_bak, unsigned char *pwindex_rel);
    return __core921x_read_event_status(pevt, povsta, pwindex_bak, pwindex_rel );
}

/***************************************************************************
 * @description: 读取时钟tick
 * @param {unsigned int} *ptick0
 * @param {unsigned int} *ptick1
 * @return {int} 0(success),-1(read/write error)
 ****************************************************************************/
static inline int core921x_read_rcosc_tick(unsigned short int *ptick0, unsigned short int *ptick1)
{
    extern int __core921x_read_rcosc_tick(unsigned short int *ptick0, unsigned short int *ptick1);
    return __core921x_read_rcosc_tick(ptick0, ptick1);
}

/****************************************************************************
 * @description: 读取基础采样数据
 * @param {result_t} *psample_ret
 * @return {int} 0(success),-1(read/write error)
 ****************************************************************************/
static inline int core921x_read_output(vc921x_sample_info_t *psample_ret)
{
    extern int __core921x_read_output(vc921x_sample_info_t * psample_ret);
    return __core921x_read_output(psample_ret);
}

/****************************************************************************
 * @description: 读取fifo_PPG数据
 * @param {result_t} *psample_ret
 * @param {unsigned char} *pread_fifoaddr
 * @return {int} 0(success),-1(read/write error),1(analysis err)
 ****************************************************************************/
static inline int core921x_read_fifo_data(vc921x_sample_info_t *psample_ret, unsigned char *pread_fifoaddr, unsigned char read_windex)
{
    extern int __core921x_read_fifo_data(vc921x_sample_info_t * psample_ret, unsigned char *pread_fifoaddr, unsigned char read_windex);
    return __core921x_read_fifo_data(psample_ret, pread_fifoaddr, read_windex);
}

#if VC921x_PPGADJ_REAL_EN
static inline int core921x_fifo_ppginfo_seek(vc921x_sample_info_t *psample_ret, VC921x_PPG_SLOT_I slot_index, unsigned char start_rindex, unsigned char real_windex)
{
    extern int __core921x_fifo_ppginfo_seek(vc921x_sample_info_t *psample_ret, VC921x_PPG_SLOT_I slot_index, unsigned char start_rindex, unsigned char real_windex);
    return __core921x_fifo_ppginfo_seek(psample_ret, slot_index, start_rindex, real_windex );
}
#endif

/* 通道相关配置 */
static inline int core921x_set_enable_config(VC921x_PPG_SLOT_I slot_index, VC921x_CFG_FUNC config_enable)
{
    extern int __core921x_set_slot_enable_config(VC921x_PPG_SLOT_I slot_index, VC921x_CFG_FUNC config_enable);
    return __core921x_set_slot_enable_config(slot_index, config_enable);
}

static inline int core921x_set_slot_fix_param_config(VC921x_PPG_SLOT_I slot_index, unsigned char rxgain, VC921x_CFG_FUNC freq_isps, unsigned char oversample, VC921x_PPG_TXCH_I txslot, VC921x_SAMPLE_TIM sample_tim, VC921x_CFG_FUNC slot_infifo )
{
    extern int __core921x_set_slot_fix_param_config(VC921x_PPG_SLOT_I slot_index, unsigned char rxgain, VC921x_CFG_FUNC freq_isps, unsigned char oversample, VC921x_PPG_TXCH_I txchsel,  VC921x_SAMPLE_TIM sample_tim, VC921x_CFG_FUNC slot_infifo );
    return __core921x_set_slot_fix_param_config(slot_index, rxgain, freq_isps, oversample, txslot, sample_tim, slot_infifo );
}

static inline int core921x_read_slot_adjust_param(unsigned char *pmax_res, unsigned char *pmin_res, unsigned char *pmax_curr, unsigned char *pmin_curr)
{
    extern int __core921x_read_slot_adjust_param(unsigned char *pmax_res, unsigned char *pmin_res, unsigned char *pmax_curr, unsigned char *pmin_curr);
    return __core921x_read_slot_adjust_param(pmax_res, pmin_res, pmax_curr, pmin_curr);
}
static inline int core921x_read_slot_current_res(VC921x_PPG_SLOT_I slot_index, unsigned char *pslot_curr, unsigned char *pslot_reslvl)
{
    extern int __core921x_read_slot_current_res(VC921x_PPG_SLOT_I slot_index, unsigned char *pslot_curr, unsigned char *pslot_reslvl);
    return __core921x_read_slot_current_res(slot_index, pslot_curr, pslot_reslvl);
}

static inline int core921x_set_ppgslot_current(VC921x_PPG_SLOT_I slot_index, unsigned char current)
{
    extern int __core921x_set_ppgslot_current(VC921x_PPG_SLOT_I slot_index, unsigned char current);
    return __core921x_set_ppgslot_current(slot_index, current);
}

static inline int core921x_set_ppgslot_resistance(VC921x_PPG_SLOT_I slot_index, unsigned char res_level, unsigned char allow_oversample )
{
    extern int __core921x_set_ppgslot_resistance(VC921x_PPG_SLOT_I slot_index, unsigned char res_level, unsigned char allow_oversample );
    return __core921x_set_ppgslot_resistance(slot_index, res_level, allow_oversample );
}
/*--------------------------------------------------------------*/
extern int __core921x_set_slotx_pd_config( VC921x_SLOT_CHSEL slot0_pd, VC921x_SLOT_CHSEL slot1_pd, VC921x_SLOT_CHSEL slot2_pd );
extern int __core921x_set_anti_slot_config( unsigned char anti_current, VC921x_CFG_FUNC deslot0, VC921x_CFG_FUNC deslot1, VC921x_CFG_FUNC deslot2, VC921x_PPG_TXCH_I antich );
extern int __core921x_set_adc_config( VC921x_ADC_RESOLUTION adc_resulution, VC921x_CFG_FUNC ovdata_sum_enable );
extern int __core921x_set_common_config(VC921x_CFG_FUNC deenv_en, VC921x_CFG_FUNC i2crelease_en, VC921x_CFG_FUNC bio_disfreqHop, VC921x_CFG_FUNC fifo_format, VC921x_CFG_FUNC fifo_en, unsigned char cpd);
static inline int core921x_set_common_config(unsigned char fifo_enable, unsigned fifo_format, unsigned char adc_resolution, VC921x_SLOT_CHSEL slot0_pd, VC921x_SLOT_CHSEL slot1_pd, VC921x_SLOT_CHSEL slot2_pd )
{
    VC921x_CFG_FUNC fifo_enable_cfg = (fifo_enable) ? VC921x_CFG_ENABLE : VC921x_CFG_DISABLE;
	VC921x_CFG_FUNC fifo_format_cfg = (fifo_format) ? VC921x_CFG_ENABLE : VC921x_CFG_DISABLE;
    VC921x_ADC_RESOLUTION adc_resolution_cfg = VC921x_ADC_RESOLUTION_16BIT;
    switch ( adc_resolution )
    {
    case 16:adc_resolution_cfg=VC921x_ADC_RESOLUTION_16BIT; break;
    case 18:adc_resolution_cfg=VC921x_ADC_RESOLUTION_18BIT; break;
    case 20:adc_resolution_cfg=VC921x_ADC_RESOLUTION_20BIT; break;
    case 22:adc_resolution_cfg=VC921x_ADC_RESOLUTION_22BIT; break;
    default:adc_resolution_cfg=VC921x_ADC_RESOLUTION_16BIT; break;
    }
    __core921x_set_slotx_pd_config( slot0_pd, slot1_pd, slot2_pd );
    __core921x_set_anti_slot_config( 0/*0-7*/, VC921x_CFG_DISABLE,VC921x_CFG_DISABLE,VC921x_CFG_DISABLE, VC921x_PPG_TXCH_2 );
    __core921x_set_adc_config( adc_resolution_cfg, VC921x_CFG_DISABLE /* ov_type */ );
    return __core921x_set_common_config(VC921x_CFG_ENABLE, VC921x_CFG_ENABLE, VC921x_CFG_ENABLE/*dis_biofreq_hop*/, fifo_format_cfg, fifo_enable_cfg, 0);
}
/* 频率设置相关API */
/****************************************************************************
 * @description: (ppg=20K/div1,ps=ppg/div2,fifo=ps/div3)
 * @param {unsigned short int} div1
 * @param {unsigned char} div2
 * @param {unsigned char} div3
 * @return {int} 0(success),-1(read/write error)
 ****************************************************************************/
static inline int core921x_set_sample_frequency(unsigned short int div1, unsigned char div2, unsigned char div3)
{
    extern int __core921x_set_sample_frequency(unsigned short int div1, unsigned char div2, unsigned char div3);
    return __core921x_set_sample_frequency(div1 - 1, div2 - 1, div3 - 1);
}

static inline int core921x_set_threshold_config(unsigned char ppgth_h, unsigned char ppgth_l)
{
    extern int __core921x_set_threshold_config(unsigned char ppgth_h, unsigned char ppgth_l);
    return __core921x_set_threshold_config(ppgth_h, ppgth_l);
}
static inline int core921x_set_interrupt_config(unsigned char evt_en)
{
    extern int __core921x_set_interrupt_config(VC921x_IO_MODE int_mode, VC921x_IO_DIR int_dir, VC921x_IO_PULSE_TIM int_len, unsigned char evt_en);
    return __core921x_set_interrupt_config(VC921x_IO_PUSH_PULL, VC921x_IO_DIR_UP_EDGE, VC921x_IO_PULSE_TIM_100US, evt_en);
}

static inline int core921x_set_bioslot_config(vc921x_sample_info_t *psample_info, unsigned char addcap)
{
    unsigned char bio_time = 6;
    if( VC921x_BIO_INFIFO_PPG_SGL==psample_info->extra_result.biofifo_mode || VC921x_BIO_INFIFO_PPG_SUM==psample_info->extra_result.biofifo_mode )
    {
#if (VC921x_PS_WORK_FREQUENCY_CONFIG==1)
        bio_time = 3; /* (ps=(25/13)hz~520ms,ps_div=13,fifo_div=1) 5200us */
#elif (VC921x_PS_WORK_FREQUENCY_CONFIG==0)
        switch (psample_info->ps_div) /* time = 2^n * 50 * ps_div */
        {
        case 5:           /* ppg=25，ps=5 */
            bio_time = 5; /* default 8ms:5-4-3-2-1 , 4ms:4-3-2-1-0 */
            break;
        case 10:
            bio_time = 4;
            break;
        case 20:
            bio_time = 3;
            break;
        case 40:
            bio_time = 2;
            break;
        case 80:
            bio_time = 1;
            break;
        default:
            CORE921x_DEBUG_ERR("fifo time error when underclocking");
            break;
        }
#endif
    }
	extern int __core921x_set_bioslot_config(VC921x_CFG_FUNC bioinn_en, VC921x_CFG_FUNC bioext_en, VC921x_BIO_MODE biofifo_mode, VC921x_BIO_CHSEL bio_chsel, unsigned char biofreq, unsigned char biocap, unsigned char biotime) ;
    return __core921x_set_bioslot_config((VC921x_CFG_FUNC)psample_info->extra_result.bioinn_enwork,
                                         (VC921x_CFG_FUNC)psample_info->extra_result.bioext_enwork,
                                         (VC921x_BIO_MODE)psample_info->extra_result.biofifo_mode,
																					VC921x_CFG_BIO_CHANNL_SELECT,
                                         2, addcap, bio_time);
}
static inline int core921x_set_bioinn_addcap(vc921x_sample_info_t *psample_info,unsigned char biocap)
{
		extern int __core921x_set_bioinn_addcap(unsigned char biocap);
    return __core921x_set_bioinn_addcap(biocap);
}

static inline int core921x_set_temperature_config(vc921x_sample_info_t *psample_info)
{
    extern int __core921x_set_temperature_config(VC921x_CFG_FUNC tempslot0_en, VC921x_TEMP_SLOT tempslot0_chsel, unsigned char tempslot0_current, 
                                                 VC921x_CFG_FUNC tempslot1_en, VC921x_TEMP_SLOT tempslot1_chsel, unsigned char tempslot1_current );
    return __core921x_set_temperature_config((VC921x_CFG_FUNC)psample_info->extra_result.tempslot0_enwork, VC921x_TEMP_SLOT_INN, psample_info->extra_result.tempslot0_setcur,
                                             (VC921x_CFG_FUNC)psample_info->extra_result.tempslot1_enwork, VC921x_TEMP_SLOT_EXT1, psample_info->extra_result.tempslot1_setcur );
}

/****************************************************************************
 * @description: 设置RCOSC校准值
 * @param {unsigned char} oscfreq
 * @return {int} 0(success),-1(read/write error)
 ****************************************************************************/
static inline int core921x_set_rcosc_frequency(unsigned char oscfreq)
{
    extern int __core921x_set_rcosc_frequency(unsigned char oscset);
    return __core921x_set_rcosc_frequency(oscfreq);
}

/****************************************************************************
 * @description:
 * @param {VC921x_WORK_CMD} cmd
 * @return {int} 0(success),-1(read/write error),1(parameter error)
 ****************************************************************************/
static inline int core921x_write_work_cmd(VC921x_WORK_CMD cmd)
{
    extern int __core921x_write_work_cmd(VC921x_WORK_CMD cmd);
    return __core921x_write_work_cmd(cmd);
}

/*============================================================================
 * IC config ppg/ps slot function
 ===========================================================================*/
static inline int core921x_sample_slotx_config(VC921x_PPG_SLOT_I slot_index ,vc921x_sample_info_t *psample_info, VC921x_PPG_TXCH_I ppg_tx, unsigned char rxgain, unsigned char oversample, VC921x_SAMPLE_TIM sampletime)
{
    /* ppg slot0 config */
		VC921x_CFG_FUNC freq_isps = (1==psample_info->slot_result[slot_index].slot_freq_sel)?VC921x_CFG_ENABLE:VC921x_CFG_DISABLE;
    if (psample_info->slot_result[slot_index].slot_enwork)
    {
        core921x_set_ppgslot_current(slot_index, psample_info->slot_result[slot_index].slot_current);
        core921x_set_ppgslot_resistance(slot_index, psample_info->slot_result[slot_index].slot_resistance, 0 );
        core921x_set_slot_fix_param_config(slot_index, rxgain, freq_isps, oversample, ppg_tx, sampletime, psample_info->slot_result[slot_index].slot_storefifo );
        core921x_set_enable_config(slot_index, VC921x_CFG_ENABLE);
    }
    return 0;
}
/*=====================================================================================================================================*/
extern int core921x_check_nto_version_init(void);
/****************************************************************
 * CORE_API.write()/set()
 * common interface to write/read configuration
 * write or set config registers, debug or other function.
 ***************************************************************/

extern int vc921x_param_write_flash(unsigned char *pdata, unsigned int size);
extern int vc921x_param_read_flash(unsigned char *pdata, unsigned int size);

extern void *vc921x_malloc(unsigned int size);
extern void vc921x_free(void *ptr);

extern int vc921x_read_register(unsigned char regaddr, unsigned char *pbuf, unsigned short int size);
extern int vc921x_write_register(unsigned char regaddr, unsigned char *pbuf, unsigned short int size);
extern unsigned int vc921x_get_cputimer_tick(void);

#endif /* __VC921x_CORE_COM_H__ */
