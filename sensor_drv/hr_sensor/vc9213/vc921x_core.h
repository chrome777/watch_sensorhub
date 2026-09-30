/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-09-22 17:39:10
 * @LastEditTime: 2025-04-11 16:47:05
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/

#ifndef __VC921x_CORE_H__
#define __VC921x_CORE_H__

#ifndef VC_PACKED
#define VC921x_PACKED //__attribute__((packed))
#endif

/*===============================================================
regist_list_map start...
================================================================*/
#define CORE921x_DEV_VER_ID_H_ADDR (0x00)
#define CORE921x_FDY_EXT_ID_L_ADDR (0x01)
#define CORE921x_WORK_STATUS1_ADDR (0x02)
#define CORE921x_WORK_STATUS2_ADDR (0x03)
#define CORE921x_FIFO_W_INDEX_ADDR (0x04)
#define CORE921x_OSC_CNT0_H_ADDR (0x05)
#define CORE921x_OSC_CNT0_L_ADDR (0x06)
#define CORE921x_OSC_CNT1_H_ADDR (0x07)
#define CORE921x_OSC_CNT1_L_ADDR (0x08)

/****************************************************************
 * ic sample param structure, 0x09 - 0x23 = 28byte
 ***************************************************************/
#define CORE921x_SAMPLE_DATA_ADDR_BASE (0x09)
typedef struct
{
    /* env data, 6byte_12bit[12,0] */
    unsigned char slot0_envh6;
    unsigned char slot0_envl6;
    unsigned char slot1_envh6;
    unsigned char slot1_envl6;
    unsigned char slot2_envh6;
    unsigned char slot2_envl6;
    /* ps data  3byte */
    unsigned char slot0_ps;
    unsigned char slot1_ps;
    unsigned char slot2_ps;
    /* bio data 4byte */
    unsigned char bioinn_valh;
    unsigned char bioinn_vall;
    unsigned char bioext_valh;
    unsigned char bioext_vall;
    /* temp data 6byte */
    unsigned char tempslot0_valh; /* temp0-inside */
    unsigned char tempslot0_vall;
    unsigned char tempslot1_valh; /* temp1-external */
    unsigned char tempslot1_vall;
    unsigned char tempref_valh; /* temp_ext_ref */
    unsigned char tempref_vall;
} VC921x_PACKED core921x_reg_result_t;

/****************************************************************
 * ic config param structure.[SLOT_CONFIG]
 ***************************************************************/
#define CORE921x_CONFIG_SLOT_ADDR_BASE (0x40)
typedef struct
{
    unsigned char oversample : 3;
    unsigned char freq_isps : 1;
    unsigned char rxgain : 3;
    unsigned char enable : 1;
} VC921x_PACKED core921x_slot_ppg_cfg0bit;
typedef struct
{
    unsigned char env_time : 4;
    unsigned char sample_time : 2;
    unsigned char txch : 2;
} VC921x_PACKED core921x_slot_ppg_cfg1bit;
typedef struct
{
    unsigned char current : 7;
    unsigned char storefifo : 1;
} VC921x_PACKED core921x_slot_cfg2bit;
typedef struct
{
    unsigned char sc : 4;
    unsigned char resistance : 4;
} VC921x_PACKED core921x_slot_cfg3bit;
/*---[slot regist map]---*/
typedef struct
{
    union /* 1_byte */
    {
        unsigned char byte;
        core921x_slot_ppg_cfg0bit bits;
    } slot_cfg0;
    union /* 2_byte */
    {
        unsigned char byte;
        core921x_slot_ppg_cfg1bit bits;
    } slot_cfg1;
    union /* 3_byte */
    {
        unsigned char byte;
        core921x_slot_cfg2bit bits;
    } slot_cfg2;
    union /* 4_byte */
    {
        unsigned char byte;
        core921x_slot_cfg3bit bits;
    } slot_cfg3;
} VC921x_PACKED core921x_slot_config_t;

/****************************************************************
 * ic config param structure.[PD_CONFIG + IRQ_RATE_CONFIG + IRQ_CONFIG]
 ***************************************************************/
#define CORE921x_INT_RATE_IRQ_CONFIG_ADDR_BASE (0x4C)

typedef struct
{
    unsigned char slot0_pdch : 2;
    unsigned char slot1_pdch : 2;
    unsigned char slot2_pdch : 2;
    unsigned char reserved : 2;
} VC921x_PACKED core921x_pd_cfgbit;

typedef struct
{
    unsigned char anti_current : 3;
    unsigned char reserved1 : 1;
    unsigned char deslot0 : 1;
    unsigned char deslot1 : 1;
    unsigned char deslot2 : 1;
    unsigned char reserved2 : 1;
} VC921x_PACKED core921x_anti_cfgbit_1120mpw;

typedef struct
{
    unsigned char anti_current : 3;
    unsigned char deslot0 : 1;
    unsigned char deslot1 : 1;
    unsigned char deslot2 : 1;
    unsigned char antiTxch : 2;
} VC921x_PACKED core921x_anti_cfgbit;

typedef struct
{
    unsigned char cpd : 3;
    unsigned char fifo_en : 1;
    unsigned char fifoformat : 1;
    unsigned char bio_disfreqHop : 1; /* del function */
    unsigned char i2crelease_en : 1;
    unsigned char deenv_en : 1;
} VC921x_PACKED core921x_com_cfgbit;
typedef struct
{
    unsigned char ppgthl : 4;
    unsigned char ppgthh : 4;
} VC921x_PACKED core921x_ppgth_cfgbit;

typedef struct
{
    unsigned char intppg_en : 1;
    unsigned char intov_en : 1;
    unsigned char intfifo_en : 1;
    unsigned char intfreq2_en : 1;
    unsigned char intlen : 2;
    unsigned char intdir : 1;
    unsigned char intmode : 1;
} VC921x_PACKED core921x_int_cfgbit;

typedef struct
{
    /* 1byte pdch_config */
    union
    {
        unsigned char byte;
        core921x_pd_cfgbit bits;
    } pd_cfg;
    /* 2_byte:anti_slot */
    union
    {
        unsigned char byte;
        core921x_anti_cfgbit bits;
    }anti_cfg;
    /* 3_byte:com&pdcfg */
    union
    {
        unsigned char byte;
        core921x_com_cfgbit bits;
    } com_cfg;
    /* 4~7_byte */
    unsigned char freq1_divH;
    unsigned char freq1_divL; /* ppg_freq1_div = 20K / rete1 */
    unsigned char freq2_div;  /* ps_freq2_div = ppg_freq / rate2 */
    unsigned char freq3_div;  /* fifo_freq3_div = ps_freq / rate3 */
    /* 8_byte */
    union
    {
        unsigned char byte;
        core921x_ppgth_cfgbit bits;
    } ppgth_cfg;
    /* 9_byte */
    union
    {
        unsigned char byte;
        core921x_int_cfgbit bits;
    } int_cfg;
} VC921x_PACKED core921x_common_config_t;

/****************************************************************
 * ic config param structure.[EXTRA_CONFIG]
 ***************************************************************/
#define CORE921x_EXTRA_CONFIG_ADDR_BASE (0x54)

typedef struct
{
    /* byte1 */
    unsigned char bio_freq : 2;
    unsigned char bio_pdch : 2;
    unsigned char bio_mode : 2; /*  00/01 work in freq2,noFIFO/inFIFO, single sample data
                                    10/11 work in freq1,inFIFO, single sample data / the sum data on freq2 */
    unsigned char bio_inn_en : 1;
    unsigned char bio_ext_en : 1;
} VC921x_PACKED core921x_bio_cfg0bit;
typedef struct
{
    unsigned char bio_time : 3;
    unsigned char bio_capadd : 5;
} VC921x_PACKED core921x_bio_cfg1bit;

typedef struct
{
    unsigned char temp_currset : 3;
    unsigned char temp_reserved_1 : 1;
    unsigned char temp_slotch : 2;
    unsigned char temp_reserved_2 : 1;
    unsigned char temp_enable : 1;
} VC921x_PACKED core921x_temp_cfgbit;
typedef struct
{
    union /* 1_byte */
    {
        unsigned char byte;
        core921x_bio_cfg0bit bits;
    } bio_cfg0;
    union /* 2_byte */
    {
        unsigned char byte;
        core921x_bio_cfg1bit bits;
    } bio_cfg1;
    union /* 3_byte */
    {
        unsigned char byte;
        core921x_temp_cfgbit bits;
    } temp0_cfg;
    union /* 4_byte */
    {
        unsigned char byte;
        core921x_temp_cfgbit bits;
    } temp1_cfg;
} VC921x_PACKED core921x_extra_config_t; // core921x_extra_config_t

typedef struct
{
    unsigned char ovtype : 1;
    unsigned char cmpset : 2;
    unsigned char reserved : 1;
    unsigned char ppg_resulution : 2;
    unsigned char adc_speed : 1;  /* reserved */
    unsigned char env_clkdiv : 1; /* reserved */
} VC921x_PACKED core921x_adc_config_t;

typedef struct
{
    unsigned char ovtype : 1;
    unsigned char reserved : 3;
    unsigned char ppg_resulution : 2;
    unsigned char adc_speed : 1;  /* reserved */
    unsigned char env_clkdiv : 1; /* reserved */
} VC921x_PACKED core921x_adc_config_t_1120mpw;

/****************************************************************
 * work_cmd & fifo_data structure
 ***************************************************************/
#define CORE921x_WORK_CMD_ADDR_BASE (0X7B)
#define CORE921x_WORK_CMD_SIZE (1)
/* fifo addr */
#define CORE921x_FIFO_READADDR_INDEX (0xFE)
#define CORE921x_FIFO_DATA_ADDR (0xff)

/****************************************************************
 * inline func: vc921x_core_memset,vc921x_core_memcpy
 ***************************************************************/
#ifndef NULL
#define NULL (void *)0
#endif
static inline void *vc921x_core_memset(void *dest, int set, unsigned int n)
{
    if (dest == NULL || n <= 0)
    {
        return NULL;
    }
    char *pdest = (char *)dest;
    while (n-- > 0)
    {
        *pdest++ = set;
    }
    return dest;
}
static inline void *vc921x_core_memcpy(void *dest, void *src, unsigned int n)
{
    if (dest == NULL || src == NULL)
    {
        return NULL;
    }
    char *pdest = (char *)dest;
    char *psrc = (char *)src;
    while (n--)
    {
        *pdest++ = *psrc++;
    }
    return dest;
}

#endif /* __VC921x_CORE_H__ */
