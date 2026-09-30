/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-09-22 17:39:10
 * @LastEditTime: 2025-11-10 11:27:03
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/

#include "vc921x_core.h"
#include "vc921x_core_com.h"
#include "vcare_device_com.h"
#include <string.h>

#define CORE921x_FORMAT_ADCBIT_COMPARE(format_n,bit_n)  ( ((format_n)>(bit_n))?((format_n)-(bit_n)):0)
#define CORE921x_DATA_FORMAT_COVNVERT(format_n,bit_n,data) ( (data)>>( CORE921x_FORMAT_ADCBIT_COMPARE( format_n, bit_n ) ) )

static const char CORE921x_VERSION[] = "core921x_v0.29";

/* rxgain+pdres ~ level */
struct vc921x_core_res_table
{
	unsigned char level;
	unsigned char pdres;
	unsigned char rxgain;
};
#if VC921x_CFG_DEFAULT_PPGGAIN_EN
#define MAX_RES_LEVEL 21
#define MIN_RES_LEVEL 0
#define MAX_CURRENT 0x7f
#define MIN_CURRENT 0x10
const struct vc921x_core_res_table vc921x_res_table[] =
	{
		/*  level, pdres, rxgain */
		{0, 0, 1}, /* 200K */
		{1, 1, 1},
		{2, 2, 1}, /* 400K */
		{3, 3, 1}, 
		{4, 4, 1}, /* 800K */
		{5, 5, 1},
		{6, 6, 1}, /* 1.6M */
		{7, 7, 1},
		{8, 8, 1},/* 3.2M */
		{9, 9, 1},
		{10, 10, 1}, /* 6.4M */
		{11, 11, 1}, /*8.96M*/
		{12, 12, 1}, 
		{13, 13, 1}, /*17.92*/
		{14, 12, 2}, 
		{15, 13, 2},/*35.84*/
		{16, 12, 3},
		{17, 13, 3},/*71.68*/
		{18, 12, 4},
		{19, 13, 4}, /* 143.36 */
		{20, 12, 5},
		{21, 13, 5}, /* 286.72 */
};
#else
#define MAX_RES_LEVEL 23
#define MIN_RES_LEVEL 0
#define MAX_CURRENT 0x7f
#define MIN_CURRENT 0
const struct vc921x_core_res_table vc921x_res_table[] =
	{
		/*  level, pdres, rxgain */
		{0, 0, 0}, /* 100K */
		{1, 1, 0},
		{2, 2, 0}, /* 200K */
		{3, 3, 0},
		{4, 4, 0}, /* 400K */
		{5, 5, 0}, 
		{6, 6, 0}, /* 800K */
		{7, 7, 0},
		{8, 8, 0}, /* 1.6M */
		{9, 9, 0},
		{10, 10, 0},/* 3.2M */
		{11, 11, 0},
		{12, 12, 0}, /* 6.4M */
		{13, 13, 0}, /*8.96M*/
		{14, 12, 1}, 
		{15, 13, 1}, /*17.92*/
		{16, 12, 2}, 
		{17, 13, 2},/*35.84*/
		{18, 12, 3},
		{19, 13, 3},/*71.68*/
		{20, 12, 4},
		{21, 13, 4}, /* 143.36 */
		{22, 12, 5},
		{23, 13, 5}, /* 286.72 */
};
#endif

static unsigned char core921x_nto_version=0; /* 0127nto or(0808-1120mpw) */
static unsigned char core921x_0808mpw=0; /* 0808mpw ~ 1120mpw */
/* 需要在刚刚初始化完成之后去调用判断 */
CORE921x_FUNC_RAM_SECTION int core921x_check_nto_version_init(void)
{
	unsigned char mpw0808_test=0xA0;
	unsigned char read_buffer[4]={0};
	unsigned short count1=0, count2=0;
	unsigned int delay_tick=1000;
	vc921x_write_register(0x5C, &mpw0808_test, 1);
	mpw0808_test=0;
	vc921x_read_register(0x5C, &mpw0808_test, 1);
	if( mpw0808_test==0xA0 )
	{
		core921x_0808mpw=0;
		mpw0808_test=0;
		vc921x_write_register(0x5C, &mpw0808_test, 1); /* write 0, clear DEBUG register. */
	}
	else
	{
		core921x_0808mpw=1;
	}
	/* 0127nto ~ 0808_1120mpw  */
	vc921x_read_register( 0x05, &read_buffer[0], 2 );
	while(delay_tick--);
	vc921x_read_register( 0x07, &read_buffer[2], 2 );
	count1 = (read_buffer[0]<<8)+read_buffer[1];
	count2 = (read_buffer[2]<<8)+read_buffer[3];
	if( count2-count1>=1 && count2-count1<=255 )
	{
		core921x_nto_version=0;
	}
	else
	{
		core921x_nto_version=1;
	}
	CORE921x_DEBUG_LOG("0127nto=%d~0808mpw=%d", core921x_nto_version,core921x_0808mpw);
	return core921x_nto_version;
}

CORE921x_FUNC_RAM_SECTION static unsigned char get_level_by_res_rxgain(unsigned char pdres, unsigned char rxgain)
{
	unsigned char index = 0;
	for (index = 0; index < sizeof(vc921x_res_table) / sizeof(vc921x_res_table[0]); index++)
	{
		if ((vc921x_res_table[index].pdres == pdres) && (vc921x_res_table[index].rxgain == rxgain))
		{
			return vc921x_res_table[index].level;
		}
	}
	return 0;
}
CORE921x_FUNC_RAM_SECTION static int get_res_rxgain_by_level(unsigned char level, unsigned char *ppdres, unsigned char *prxgain)
{
	*ppdres = vc921x_res_table[level].pdres;
	*prxgain = vc921x_res_table[level].rxgain;
	return 0;
}

/****************************************************************
 * CORE_API.read()
 * read IC event or sample data
 ***************************************************************/
CORE921x_FUNC_RAM_SECTION int __core921x_read_software_version(char **ppver) //
{
	if (ppver)
	{
		*ppver = (char *)CORE921x_VERSION;
		return 0;
	}
	return -1;
}

CORE921x_FUNC_RAM_SECTION int __core921x_read_id(unsigned char *pid1, unsigned char *pid2) //
{
	int ret = 0;
	if ((NULL == pid1) || (NULL == pid2))
	{
		return 1;
	}
	ret = vc921x_read_register(CORE921x_DEV_VER_ID_H_ADDR, pid1, 1);
	ret = vc921x_read_register(CORE921x_FDY_EXT_ID_L_ADDR, pid2, 1);
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_read_event_status(unsigned char *pevt, unsigned char *povsta, unsigned char *pwindex_bak, unsigned char *pwindex_rel ) //
{
	int ret = 0;
	unsigned char reg[4] = {0};
	ret = vc921x_read_register(CORE921x_WORK_STATUS1_ADDR, reg, 4);
	if (pevt)
	{
		*pevt = reg[0];
	}
	if (povsta)
	{
		*povsta = reg[1];
	}
	if( core921x_nto_version )
	{
		if (pwindex_bak)
		{
			*pwindex_bak = reg[2];
		}
		if (pwindex_rel)
		{
			*pwindex_rel = reg[3];
		}
	}
	else
	{
		if (pwindex_bak)
		{
			*pwindex_bak = reg[2];
		}
		if (pwindex_rel)
		{
			*pwindex_rel = reg[2];
		}
	}	
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_read_rcosc_tick(unsigned short int *ptick0, unsigned short int *ptick1) //
{
	int ret = 0;
	unsigned char reg[4] = {0};
	if( core921x_nto_version==1 )
	{
		ret = vc921x_read_register(CORE921x_OSC_CNT0_H_ADDR+1, reg, 4);
	}
	else
	{
		ret = vc921x_read_register(CORE921x_OSC_CNT0_H_ADDR, reg, 4);
	}
	if (ptick0)
	{
		*ptick0 = (reg[0] << 8) + reg[1];
	}
	if (ptick1)
	{
		*ptick1 = (reg[2] << 8) + reg[3];
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_read_output(vc921x_sample_info_t *psample_ret)
{
	int ret = 0;
	core921x_reg_result_t reg_result = {0};
	if( core921x_nto_version==1 )
	{
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE+1,    (unsigned char *)&reg_result,    6 );
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE+1+6,  (unsigned char *)&reg_result+6,  3 );
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE+1+9,  (unsigned char *)&reg_result+9,  4 );
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE+1+13, (unsigned char *)&reg_result+13, 6 );
	}
	else
	{
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE,    (unsigned char *)&reg_result,    6 );
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE+6,  (unsigned char *)&reg_result+6,  3 );
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE+9,  (unsigned char *)&reg_result+9,  4 );
		ret = vc921x_read_register(CORE921x_SAMPLE_DATA_ADDR_BASE+13, (unsigned char *)&reg_result+13, 6 );
	}
	if( -1==ret ) return -1;
	if (psample_ret)
	{
		psample_ret->slot_result[0].env_data = (reg_result.slot0_envh6 << 8) | reg_result.slot0_envl6;
		psample_ret->slot_result[1].env_data = (reg_result.slot1_envh6 << 8) | reg_result.slot1_envl6;
		psample_ret->slot_result[2].env_data = (reg_result.slot2_envh6 << 8) | reg_result.slot2_envl6;

		psample_ret->slot_result[0].u.ps_data = reg_result.slot0_ps;
		psample_ret->slot_result[1].u.ps_data = reg_result.slot1_ps;
		psample_ret->slot_result[2].u.ps_data = reg_result.slot2_ps;
		
		psample_ret->extra_result.bioinn_data = (reg_result.bioinn_valh << 8) | reg_result.bioinn_vall;
		psample_ret->extra_result.bioext_data = (reg_result.bioext_valh << 8) | reg_result.bioext_vall;
		psample_ret->extra_result.temp0_data = (reg_result.tempslot0_valh << 8) | reg_result.tempslot0_vall;
		psample_ret->extra_result.temp1_data = (reg_result.tempslot1_valh << 8) | reg_result.tempslot1_vall;
		psample_ret->extra_result.tempref_data = (reg_result.tempref_valh << 8) | reg_result.tempref_vall;
	}
	return ret;
}

/*-------------------------------------------------------------------------------------------------------------------------------------
fifo 解析数据相关的函数功能模块
-------------------------------------------------------------------------------------------------------------------------------------*/
CORE921x_FUNC_RAM_SECTION static inline int fifo_calc_sample_slot_nums(vc921x_sample_info_t *psample_ret, unsigned char *p_ppgfreq_slotnum, unsigned char *p_psfreq_slotnum, unsigned char *p_bioppgfreq_slotnum)
{
	/* 1 ppg slot infomation */
	for( unsigned char i=0; i<3; i++ )
	{
		if( psample_ret->slot_result[i].slot_enwork==1 && psample_ret->slot_result[i].slot_freq_sel==VC921x_FREQ_PPG )
		{
			(*p_ppgfreq_slotnum)++;	
		}
		else if( psample_ret->slot_result[i].slot_enwork==2 && psample_ret->slot_result[i].slot_freq_sel==VC921x_FREQ_PS && psample_ret->slot_result[i].slot_storefifo==VC921x_IN_STORE )
		{
			(*p_psfreq_slotnum)++;
		}
	}

	/* 3 bio slot infomation */
	if ((psample_ret->extra_result.bioext_enwork==1||psample_ret->extra_result.bioinn_enwork==1)&&(psample_ret->extra_result.biofifo_mode==VC921x_BIO_INFIFO_PS_SGL||psample_ret->extra_result.biofifo_mode==VC921x_BIO_INFIFO_PPG_SUM))
	{
		if (psample_ret->extra_result.bioext_enwork == 1)
		{
			(*p_psfreq_slotnum)++;
		}
		if (psample_ret->extra_result.bioinn_enwork == 1)
		{
			(*p_psfreq_slotnum)++;
		}
	}
	else if ((psample_ret->extra_result.bioext_enwork==1||psample_ret->extra_result.bioinn_enwork==1)&&(psample_ret->extra_result.biofifo_mode==VC921x_BIO_INFIFO_PPG_SGL))
	{
		if (psample_ret->extra_result.bioext_enwork == 1)
		{
			(*p_bioppgfreq_slotnum)++;
		}
		if (psample_ret->extra_result.bioinn_enwork == 1)
		{
			(*p_bioppgfreq_slotnum)++;
		}
	}
	CORE921x_DEBUG_LOG("slotnum_ppgfreq[%d],slotnum_psfreq[%d], slotnum_bioppg[%d]", *p_ppgfreq_slotnum, *p_psfreq_slotnum, *p_bioppgfreq_slotnum);
	return 0;
}

CORE921x_FUNC_RAM_SECTION static inline int read_data_from_fifo_buffer(const unsigned char *pbuffer, unsigned char *poffset, unsigned char fifo_format_is24bit, unsigned char adc_resolution )
{
	int data = 0;
	if( fifo_format_is24bit )
	{
		if( (*poffset)+2 >=192 ) return 0;
		data = (pbuffer[(*poffset)]<<16) + (pbuffer[(*poffset)+1]<<8) + pbuffer[(*poffset)+2];
		data = CORE921x_DATA_FORMAT_COVNVERT( 24, adc_resolution, data );
		*poffset += 3;
	}
	else
	{
		if( (*poffset)+1 >=192 ) return 0;
		data = (pbuffer[(*poffset)] << 8) + pbuffer[(*poffset) + 1];
		data = CORE921x_DATA_FORMAT_COVNVERT( 16, adc_resolution, data );
		*poffset += 2;
	}
	return data;
}

CORE921x_FUNC_RAM_SECTION static inline int write_data_to_fifo_buffer( unsigned char *pbuffer, unsigned char offset, unsigned int ppg_data, unsigned char fifo_format_is24bit )
{
	if( fifo_format_is24bit )
	{
		if( offset*3+2>=VC921x_PPGSLOT_BUFFER_NUM*3 ) return -1;
		pbuffer[offset*3+0]=(ppg_data>>16)&0xff;
		pbuffer[offset*3+1]=(ppg_data>>8) &0xff;
		pbuffer[offset*3+2]=(ppg_data>>0) &0xff;
	}
	else
	{
		if( offset*2+1>=VC921x_PPGSLOT_BUFFER_NUM*3 ) return -1;
		pbuffer[offset*2+0]=(ppg_data>>8) &0xff;
		pbuffer[offset*2+1]=(ppg_data>>0) &0xff;
	}
	return 0;
}

CORE921x_FUNC_RAM_SECTION int __core921x_read_fifo_data(vc921x_sample_info_t *psample_ret, unsigned char *pread_fifoaddr, unsigned char read_windex) //
{
	int ret = 0;
	unsigned char i = 0, j = 0;
	unsigned char rindex = *pread_fifoaddr;
	unsigned char read_size = 0, wait_size = 0;;
	unsigned char fifo_data[192] = {0};
	unsigned char tmp_fifo_data[192] __attribute__ ((aligned(32)));
	/* fifo有效通道数量 */
	unsigned char ppg_freq_slot_num = 0; /* ppg频率下ppg_slot的数量*/
	unsigned char ps_freq_slot_num = 0;	 /* ps频率下psbio_slot的数量*/
	unsigned char bio_ppgfreq_slot_num = 0; /* ppg频率下bio_slot的数量 */
	unsigned char ppg_ps_fifo_ratio = 0; /* ppg频率与ps频率的占比，用于计算有效ps频率的fifo数据位置 */

	unsigned char fifo_bytes= 0;  /* fifo_bytes= group_len*fifo_div */
	unsigned char group_len = 0; /* ppg0(slot1,2) ppg1(slot1,2) ps(1,2) */
	unsigned char group_num = 0; /* group_len * group_num = fifosize */
	/* array(ppg_freq+ps_freq) */
	unsigned char ppg_freq_array_len = 0;
	unsigned char ps_freq_array_len = 0;
	unsigned char array_offset = 0; /* group 组内偏移 */
	unsigned char slot_index = 0;
	/* 当bio模式为VC921x_BIO_INFIFO_PPG_SGL,需要驱动进行加算 */
	unsigned short int bioext_ppgsgl_sum=0,bioinn_ppgsgl_sum=0;
	/* 解析临时缓存ppg数据 */
	unsigned int analysis_ppg_data=0;
#if VC921x_LIMIT_I2C_FIFO
	unsigned short rindex_offset = 0;
#endif
	unsigned char rindex_bak = 0;
	unsigned char read_size_bak = 0;
	/************* 1.获取配置参数 *************/
	if (!psample_ret)
		return 1;
	ppg_ps_fifo_ratio = psample_ret->ps_div;										/* 假设25/10=2.5hz，ppg频率中间隔10个，插入一个ps */
	fifo_calc_sample_slot_nums(psample_ret, &ppg_freq_slot_num, &ps_freq_slot_num, &bio_ppgfreq_slot_num); /* 获取各个fifo信息 */
	/* calc ppgfreq_fifodata/psfreq_fifodata array length, group length=ppg*ratio+ps  */
	if( 1==psample_ret->fifo_format )
	{
		ppg_freq_array_len += (ppg_freq_slot_num*3);
	}
	else
	{
		ppg_freq_array_len += (ppg_freq_slot_num*2);
	}
	ppg_freq_array_len+= (bio_ppgfreq_slot_num*2);
	ps_freq_array_len += (ps_freq_slot_num * 2);
	group_len = ppg_freq_array_len * ppg_ps_fifo_ratio + ps_freq_array_len;
	fifo_bytes= group_len*psample_ret->fifo_div;
	CORE921x_DEBUG_LOG("group_len(%d)=(%d*%d)+%d", group_len, ppg_freq_array_len, ppg_ps_fifo_ratio, ps_freq_array_len);
	if(group_len==0||fifo_bytes==0)
	{
		return -1;
	}
	/************** 2.校验参数读取 *************/
	/* group=[ ppg0(slot0,slot1)+ppg1(slot0,slot1)+...ppgN(slot0,slot1)+ps(ps,bioinn,bioext) ]
	   fifo =[ group0,group1... ]n */
	if (0 == psample_ret->fifo_enable)
	{
		CORE921x_DEBUG_LOG("psample_ret->fifo_enable=%d", psample_ret->fifo_enable);
		rindex = 0x00; /*disable fifo:fifo=ps频率，数据始于,0x00 */
	}
	if (read_windex == rindex) /* 数据溢出或则无数据 */
	{
		return -2;
	}
	if (read_windex > rindex) /* rindex-windex */
	{
		wait_size = (read_windex - rindex);
	}
	else /* [rindex-192]+[0-windex] */
	{
		wait_size = 192 - rindex + read_windex;
	}
	if( wait_size < fifo_bytes )
	{
		CORE921x_DEBUG_ERR("[%x~%x]waite_size=%d, fifo_bytes=%d", rindex, read_windex, wait_size, fifo_bytes );
		return -3;
	}
	/* windex error process, the windex cover all fifo area and more than the rindex. */
	if (wait_size % fifo_bytes)
	{
		read_size = (wait_size/fifo_bytes)*fifo_bytes;
		CORE921x_DEBUG_ERR("read_fifo_bytes(%d)/group_len(%d) != 0 read_size[%d]", wait_size, fifo_bytes, read_size );
		ret=1;
		if( core921x_nto_version )
		{
			return ret;
		}
	}
	else
	{
		read_size=wait_size;
	}
	*pread_fifoaddr = ((rindex + read_size) >= 192) ? (rindex + read_size - 192) : (rindex + read_size);
	rindex_bak = rindex;
	read_size_bak = read_size;
#if VC921x_LIMIT_I2C_FIFO
		while (read_size > VC921x_MAX_I2C_SIZE)
		{
			ret = vc921x_write_register(CORE921x_FIFO_READADDR_INDEX, &rindex, 1 );
			if (-1 == ret)
				return -6;
			ret = vc921x_read_register(CORE921x_FIFO_DATA_ADDR, tmp_fifo_data, VC921x_MAX_I2C_SIZE);
			if (-1 == ret)
				return -6;
			memcpy(&fifo_data[rindex_offset], tmp_fifo_data, VC921x_MAX_I2C_SIZE);
			/* read offset */
			CORE921x_DEBUG_LOG("limit_read:raddr=%d, roffset=%d,size=%d", rindex, rindex_offset, VC921x_MAX_I2C_SIZE);
			rindex += VC921x_MAX_I2C_SIZE;
			rindex_offset += VC921x_MAX_I2C_SIZE;
			read_size -= VC921x_MAX_I2C_SIZE;
			if( rindex>=192 ) rindex = rindex-192;
		}
		if (read_size)
		{
			ret = vc921x_write_register(CORE921x_FIFO_READADDR_INDEX, &rindex, 1 );
			if (-1 == ret)
				return -6;
			ret = vc921x_read_register(CORE921x_FIFO_DATA_ADDR, tmp_fifo_data, read_size);
			if (-1 == ret)
				return -6;
			memcpy(&fifo_data[rindex_offset], tmp_fifo_data, read_size);
			CORE921x_DEBUG_LOG("limit_read:raddr=%d, roffset=%d,size=%d", rindex, rindex_offset, read_size);
		}
#else	
	ret = vc921x_write_register(CORE921x_FIFO_READADDR_INDEX, &rindex, 1);
	if( -1==ret ) return -6;
	ret = vc921x_read_register(CORE921x_FIFO_DATA_ADDR, tmp_fifo_data, read_size);
	memcpy(&fifo_data[0], tmp_fifo_data, read_size);
#endif
#if VC921x_FIFO_BUFFER_CHECK /* 疑似LW-海思平台出现操作数据得到异常时，多校验一次数据正确性 */
	//根据情况看是否加一个可以产生系统调度的延时，以避开其他外设的干扰	
	unsigned char check_data[192]={0};
	rindex = rindex_bak;
	read_size = read_size_bak;
	#if VC921x_LIMIT_I2C_FIFO
	rindex_offset = 0;
	while (read_size > VC921x_MAX_I2C_SIZE)
	{
		ret = vc921x_write_register(CORE921x_FIFO_READADDR_INDEX, &rindex, 1 );
		if (-1 == ret)
			return -6;
		ret = vc921x_read_register(CORE921x_FIFO_DATA_ADDR, tmp_fifo_data, VC921x_MAX_I2C_SIZE);
		if (-1 == ret)
			return -6;
		memcpy(&check_data[rindex_offset], tmp_fifo_data, VC921x_MAX_I2C_SIZE);
		/* read offset */
		CORE921x_DEBUG_LOG("limit_read:raddr=%d, roffset=%d,size=%d", rindex, rindex_offset, VC921x_MAX_I2C_SIZE);
		rindex += VC921x_MAX_I2C_SIZE;
		rindex_offset += VC921x_MAX_I2C_SIZE;
		read_size -= VC921x_MAX_I2C_SIZE;
		if( rindex>=192 ) rindex = rindex-192;
	}
	if (read_size)
	{
		ret = vc921x_write_register(CORE921x_FIFO_READADDR_INDEX, &rindex, 1 );
		if (-1 == ret)
			return -6;
		ret = vc921x_read_register(CORE921x_FIFO_DATA_ADDR, tmp_fifo_data, read_size);
		if (-1 == ret)
			return -6;
		memcpy(&check_data[rindex_offset], tmp_fifo_data, read_size);
		CORE921x_DEBUG_LOG("limit_read:raddr=%d, roffset=%d,size=%d", rindex, rindex_offset, read_size);
	}
	#else
	ret = vc921x_write_register(CORE921x_FIFO_READADDR_INDEX, &rindex, 1);
	ret = vc921x_read_register(CORE921x_FIFO_DATA_ADDR, tmp_fifo_data, read_size);
	memcpy(&check_data[0], tmp_fifo_data, read_size);
	#endif
	read_size = read_size_bak;
	if( read_size >=4 )
	{
		if( check_data[0]!=fifo_data[0] || check_data[1]!=fifo_data[1] || check_data[2]!=fifo_data[2] || check_data[3]!=fifo_data[3]
			|| check_data[read_size-2]!=fifo_data[read_size-2] || check_data[read_size-1]!=fifo_data[read_size-1] )
		{
			CORE921x_DEBUG_ERR("check fifo data failed(I2C)\n");
			return -4;
		}
	}
#endif

	CORE921x_DEBUG_LOG("[%#x]-[%#x],fifo_bytes=%d,", rindex, read_windex, read_size);
	CORE921x_DEBUG_LOG("PPG_data[0- 8]:0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x", fifo_data[0], fifo_data[1], fifo_data[2], fifo_data[3], fifo_data[4], fifo_data[5], fifo_data[6], fifo_data[7]);
	CORE921x_DEBUG_LOG("PPG_data[9-16]:0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x", fifo_data[8], fifo_data[9], fifo_data[10], fifo_data[11], fifo_data[12], fifo_data[13], fifo_data[14], fifo_data[15]);
	CORE921x_DEBUG_LOG("..............:0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x", fifo_data[read_size - 8], fifo_data[read_size - 7], fifo_data[read_size - 6], fifo_data[read_size - 5], fifo_data[read_size - 4], fifo_data[read_size - 3], fifo_data[read_size - 2], fifo_data[read_size - 1]);
	/******** 3.group,array,cell analysis ********/
	if(group_len==0)
	{
		return 3;
	}
	read_size = read_size_bak;
	group_num = read_size / group_len;
	for (i = 0; i < group_num; i++) /* i=0~N，每次所有通道的采样PPG群数，每个群的处理 */
	{
		array_offset = i * group_len;
		bioinn_ppgsgl_sum=0,bioext_ppgsgl_sum=0;
		/* ppg_freq array analysis*/
		for (j = 0; j < ppg_ps_fifo_ratio; j++) /* j=0-n,每个群里面拥有的ppg_freq的组数轮询 */
		{
			for (slot_index = 0; slot_index < 3; slot_index++)
			{
				if (1 == psample_ret->slot_result[slot_index].slot_enwork && VC921x_FREQ_PPG == psample_ret->slot_result[slot_index].slot_freq_sel)
				{
					psample_ret->slot_result[slot_index].ppg_num += 1;
					analysis_ppg_data = read_data_from_fifo_buffer(fifo_data, &array_offset, psample_ret->fifo_format, psample_ret->adc_resolution );
					write_data_to_fifo_buffer( psample_ret->slot_result[slot_index].ppg_buffer, psample_ret->slot_result[slot_index].ppg_num-1, analysis_ppg_data, psample_ret->fifo_format );
					CORE921x_DEBUG_LOG("slot_result[%d].ppg_data[%d]=%d", slot_index, i*ppg_ps_fifo_ratio+j, analysis_ppg_data );
				}
			}
			if( bio_ppgfreq_slot_num && VC921x_BIO_INFIFO_PPG_SGL==psample_ret->extra_result.biofifo_mode ) /* VC921x_BIO_INFIFO_PPG_SGL */
			{
				if (1 == psample_ret->extra_result.bioinn_enwork) bioinn_ppgsgl_sum+=read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
				if (1 == psample_ret->extra_result.bioext_enwork) bioext_ppgsgl_sum+=read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
			}
		}
		if( bio_ppgfreq_slot_num && VC921x_BIO_INFIFO_PPG_SGL==psample_ret->extra_result.biofifo_mode )
		{
			psample_ret->extra_result.bio_fifo_num += 1;
			if (1 == psample_ret->extra_result.bioinn_enwork)
			{
				psample_ret->extra_result.bioinn_buffer[i] = bioinn_ppgsgl_sum;
				CORE921x_DEBUG_LOG("result.bioinn_buffer[%d]=%d", i, psample_ret->extra_result.bioinn_buffer[i]);
			}
			if (1 == psample_ret->extra_result.bioext_enwork)
			{
				psample_ret->extra_result.bioext_buffer[i] = bioext_ppgsgl_sum;
				CORE921x_DEBUG_LOG("result.bioext_buffer[%d]=%d", i, psample_ret->extra_result.bioext_buffer[i]);
			}
		}
		/* ps_freq array analysis */
		// CORE921x_DEBUG_LOG("PS_ARRAY_OFFSET=(%d)?(%d)", ppg_freq_array_len * ppg_ps_fifo_ratio, array_offset);
		/* 数据交换处理 */
		if ( VC921x_BIO_INFIFO_PS_SGL==psample_ret->extra_result.biofifo_mode )
		{
			if (2 == psample_ret->slot_result[2].slot_enwork && VC921x_IN_STORE == psample_ret->slot_result[2].slot_storefifo)
			{
				psample_ret->slot_result[2].ppg_num += 1;
				analysis_ppg_data = read_data_from_fifo_buffer( fifo_data, &array_offset, 0, 16 );
				write_data_to_fifo_buffer( psample_ret->slot_result[2].ppg_buffer, psample_ret->slot_result[2].ppg_num-1, analysis_ppg_data, 0 );
				CORE921x_DEBUG_LOG("slot_result[2].ps_data[%d]=%d", i, analysis_ppg_data);
			}
			if ( 1 == psample_ret->extra_result.bioinn_enwork || 1 == psample_ret->extra_result.bioext_enwork)
			{
				psample_ret->extra_result.bio_fifo_num += 1;
				if (1 == psample_ret->extra_result.bioinn_enwork)
				{
					psample_ret->extra_result.bioinn_buffer[i] = read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
					CORE921x_DEBUG_LOG("result.bioinn_buffer[%d]=%d", i, psample_ret->extra_result.bioinn_buffer[i]);
				}
				if (1 == psample_ret->extra_result.bioext_enwork)
				{
					psample_ret->extra_result.bioext_buffer[i] = read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
					CORE921x_DEBUG_LOG("result.bioext_buffer[%d]=%d", i, psample_ret->extra_result.bioext_buffer[i]);
				}
			}
		}
		else if(VC921x_BIO_INFIFO_PPG_SUM == psample_ret->extra_result.biofifo_mode)
		{
			if ( 1==psample_ret->extra_result.bioinn_enwork||1==psample_ret->extra_result.bioext_enwork )
			{
				psample_ret->extra_result.bio_fifo_num += 1;
				if (1 == psample_ret->extra_result.bioinn_enwork)
				{
					psample_ret->extra_result.bioinn_buffer[i] = read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
					CORE921x_DEBUG_LOG("result.bioinn_buffer[%d]=%d", i, psample_ret->extra_result.bioinn_buffer[i]);
				}
				if (1 == psample_ret->extra_result.bioext_enwork)
				{
					psample_ret->extra_result.bioext_buffer[i] = read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
					CORE921x_DEBUG_LOG("result.bioext_buffer[%d]=%d", i, psample_ret->extra_result.bioext_buffer[i]);
				}
			}
			if (2 == psample_ret->slot_result[2].slot_enwork && VC921x_IN_STORE == psample_ret->slot_result[2].slot_storefifo)
			{
				psample_ret->slot_result[2].ppg_num += 1;
				analysis_ppg_data = read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
				write_data_to_fifo_buffer( psample_ret->slot_result[2].ppg_buffer, psample_ret->slot_result[2].ppg_num-1, analysis_ppg_data, 0 );
				CORE921x_DEBUG_LOG("slot_result[2].ps_data[%d]=%d", i, analysis_ppg_data);
			}
		}
		else /* VC921x_BIO_NOFIFO_PS_SGL VC921x_BIO_INFIFO_PPG_SGL */
		{
			if (2 == psample_ret->slot_result[2].slot_enwork && VC921x_IN_STORE == psample_ret->slot_result[2].slot_storefifo)
			{
				psample_ret->slot_result[2].ppg_num += 1;
				analysis_ppg_data = read_data_from_fifo_buffer(fifo_data, &array_offset, 0, 16 );
				write_data_to_fifo_buffer( psample_ret->slot_result[2].ppg_buffer, psample_ret->slot_result[2].ppg_num-1, analysis_ppg_data, 0 );
				CORE921x_DEBUG_LOG("slot_result[2].ps_data[%d]=%d", i, analysis_ppg_data);
			}
		}
	} /* end of for(i<group_num), all fifodata */
	
	#if VC921x_PPGADJ_REAL_EN
	/* 补全电流电阻未调整信息 */
	for( i=0; i<3; i++ )
	{
		for( j=1; j<psample_ret->slot_result[i].ppg_num; j++ )
		{
			if( 0==psample_ret->slot_result[i].ppg_infomation[j].flag  )
			{
				psample_ret->slot_result[i].ppg_infomation[j].flag = 1;
				psample_ret->slot_result[i].ppg_infomation[j].ppg_idx = j;
				psample_ret->slot_result[i].ppg_infomation[j].ppg_cur = psample_ret->slot_result[i].ppg_infomation[j-1].ppg_cur;
				psample_ret->slot_result[i].ppg_infomation[j].ppg_res = psample_ret->slot_result[i].ppg_infomation[j-1].ppg_res;
			}
		}
	}
	#endif
	return ret;
}

#if VC921x_PPGADJ_REAL_EN
CORE921x_FUNC_RAM_SECTION int __core921x_fifo_ppginfo_seek(vc921x_sample_info_t *psample_ret, VC921x_PPG_SLOT_I slot_index, unsigned char start_rindex, unsigned char real_windex)
{
	if (!psample_ret)
		return 1;

	vc921x_sample_slot_t *psample_slot = &psample_ret->slot_result[slot_index];
	unsigned char byte_index = 0;
	unsigned char ppg_index = 0;
	/* fifo有效通道数量 */
	unsigned char ppg_freq_slot_num = 0; /* ppg频率下ppg_slot的数量*/
	unsigned char ps_freq_slot_num = 0;	 /* ps频率下psbio_slot的数量*/
	unsigned char bio_ppgfreq_slot_num = 0; /* ppg频率下bio_slot的数量 */
	unsigned char ppg_ps_fifo_ratio = 0; /* ppg频率与ps频率的占比，用于计算有效ps频率的fifo数据位置 */
	
	unsigned char fifo_bytes= 0;  /* fifo_bytes= group_len*fifo_div */
	unsigned char group_len = 0; /* ppg0(slot1,2) ppg1(slot1,2) ps(1,2) */
	unsigned char group_num = 0; /* group_len * group_num = fifosize */
	/* array(ppg_freq+ps_freq) */
	unsigned char ppg_freq_array_len = 0;
	unsigned char ps_freq_array_len = 0;
	unsigned char array_offset = 0; /* group 组内偏移 */
	/************* 1.获取配置参数 *************/

	ppg_ps_fifo_ratio = psample_ret->ps_div;										/* 假设25/10=2.5hz，ppg频率中间隔10个，插入一个ps */
	fifo_calc_sample_slot_nums(psample_ret, &ppg_freq_slot_num, &ps_freq_slot_num, &bio_ppgfreq_slot_num); /* 获取各个fifo信息 */
	/* calc ppgfreq_fifodata/psfreq_fifodata array length, group length=ppg*ratio+ps  */
	if( 1==psample_ret->fifo_format )
	{
		ppg_freq_array_len += (ppg_freq_slot_num*3);
	}
	else
	{
		ppg_freq_array_len += (ppg_freq_slot_num*2);
	}
	ppg_freq_array_len+= (bio_ppgfreq_slot_num*2);
	ps_freq_array_len += (ps_freq_slot_num * 2);
	group_len = ppg_freq_array_len * ppg_ps_fifo_ratio + ps_freq_array_len;
	fifo_bytes= group_len*psample_ret->fifo_div;
	CORE921x_DEBUG_LOG("group_len(%d)=(%d*%d)+%d", group_len, ppg_freq_array_len, ppg_ps_fifo_ratio, ps_freq_array_len);
	if(group_len==0||fifo_bytes==0)
	{
		return -1;
	}
	/************** 2.校验参数读取 *************/
	/* group=[ ppg0(slot0,slot1)+ppg1(slot0,slot1)+...ppgN(slot0,slot1)+ps(ps,bioinn,bioext) ]
	   fifo =[ group0,group1... ]n */
	if (0 == psample_ret->fifo_enable)
	{
		CORE921x_DEBUG_LOG("psample_ret->fifo_enable=%d", psample_ret->fifo_enable);
		start_rindex = 0x00; /*disable fifo:fifo=ps频率，数据始于,0x00 */
	}
	if (real_windex > start_rindex) /* rindex-windex */
	{
		byte_index = (real_windex - start_rindex);
	}
	else /* [rindex-192]+[0-windex] */
	{
		byte_index = 192 - start_rindex + real_windex;
	}
	CORE921x_DEBUG_LOG("[%d]=(%d~%d)", byte_index, start_rindex, real_windex);
	/* 整包便宜 */
	ppg_index += (byte_index/group_len)*ppg_ps_fifo_ratio;
	if (byte_index % group_len)
	{
		ppg_index += (byte_index%group_len)/ppg_freq_array_len;
	}

	if (ppg_index >= VC921x_PPGSLOT_BUFFER_NUM) {
		VCARE_DBG_ERR("group_len(%d)=(%d*%d)+%d", group_len, ppg_freq_array_len, ppg_ps_fifo_ratio, ps_freq_array_len);
		VCARE_DBG_ERR("[%d]=(%d~%d)", byte_index, start_rindex, real_windex);
		VCARE_DBG_ERR("ppg_index=[%d].\n", ppg_index);
		assert(0);
	}

	psample_slot->ppg_infomation[ppg_index].flag = 1;
	psample_slot->ppg_infomation[ppg_index].ppg_idx = ppg_index;
	psample_slot->ppg_infomation[ppg_index].ppg_cur = psample_slot->slot_current;
	psample_slot->ppg_infomation[ppg_index].ppg_res = psample_slot->slot_resistance;
	CORE921x_DEBUG_LOG("ppg_index=[%d]=(%d,%d)", ppg_index, psample_slot->slot_current, psample_slot->slot_resistance );
	return 0;
}
#endif
/****************************************************************
 * CORE_API.write()/set()
 * slot configuration,adjust current,resistance and sampleTime
 * write or set config registers
 ***************************************************************/
CORE921x_FUNC_RAM_SECTION int __core921x_set_slot_enable_config(VC921x_PPG_SLOT_I slot_index, VC921x_CFG_FUNC config_enable)
{
	int ret = 0;
	core921x_slot_config_t slotcfg = {0};
	unsigned char cfg0_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + 4 * slot_index;
	ret = vc921x_read_register(cfg0_addr, (unsigned char *)&slotcfg.slot_cfg0.byte, 1);
	slotcfg.slot_cfg0.bits.enable = config_enable;
	ret = vc921x_write_register(cfg0_addr, (unsigned char *)&slotcfg.slot_cfg0.byte, 1);
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_slot_fix_param_config(VC921x_PPG_SLOT_I slot_index, unsigned char rxgain, VC921x_CFG_FUNC freq_isps, unsigned char oversample, VC921x_PPG_TXCH_I txchsel,  VC921x_SAMPLE_TIM sample_tim, VC921x_CFG_FUNC slot_infifo )
{
	int ret = 0;
	core921x_slot_config_t slotcfg = {0};
	unsigned char slot_base_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + 4 * slot_index;
	ret = vc921x_read_register(slot_base_addr, (unsigned char *)&slotcfg, sizeof(core921x_slot_config_t));
	slotcfg.slot_cfg0.bits.rxgain = rxgain;
	slotcfg.slot_cfg0.bits.freq_isps = freq_isps;
	slotcfg.slot_cfg0.bits.oversample = (oversample > 7) ? 7 : oversample;
	slotcfg.slot_cfg1.bits.txch = txchsel;
	slotcfg.slot_cfg2.bits.storefifo = slot_infifo;
	
	switch (sample_tim)
	{
	case VC921x_SAMPLE_TIM_50US:
		slotcfg.slot_cfg1.bits.env_time = 2;
		slotcfg.slot_cfg1.bits.sample_time = 0;
		slotcfg.slot_cfg3.bits.sc = 3; /* env_time_config+1 */
		break;
	case VC921x_SAMPLE_TIM_100US:
		slotcfg.slot_cfg1.bits.env_time = 5;
		slotcfg.slot_cfg1.bits.sample_time = 1;
		slotcfg.slot_cfg3.bits.sc = 6;
		break;
	case VC921x_SAMPLE_TIM_150US:
		slotcfg.slot_cfg1.bits.env_time = 8;
		slotcfg.slot_cfg1.bits.sample_time = 2;
		slotcfg.slot_cfg3.bits.sc = 9;
		break;
	case VC921x_SAMPLE_TIM_200US:
		slotcfg.slot_cfg1.bits.env_time = 11;
		slotcfg.slot_cfg1.bits.sample_time = 3;
		slotcfg.slot_cfg3.bits.sc = 12;
		break;
	default:
		slotcfg.slot_cfg1.bits.env_time = 5;
		slotcfg.slot_cfg1.bits.sample_time = 1;
		slotcfg.slot_cfg3.bits.sc = 6;
		break;
	}
	ret = vc921x_write_register(slot_base_addr, (unsigned char *)&slotcfg, sizeof(core921x_slot_config_t));
	return ret;
}

/* PPG通道及调整的函数接口 */
CORE921x_FUNC_RAM_SECTION int __core921x_read_slot_adjust_param(unsigned char *pmax_res, unsigned char *pmin_res, unsigned char *pmax_curr, unsigned char *pmin_curr)
{
	*pmax_res = MAX_RES_LEVEL;
	*pmin_res = MIN_RES_LEVEL;
	*pmax_curr = MAX_CURRENT;
	*pmin_curr = MIN_CURRENT;
	return 0;
}

/* 电流+电阻等级的读写,这部分是在使用过程中会反复调用的 */
CORE921x_FUNC_RAM_SECTION int __core921x_read_slot_current_res(VC921x_PPG_SLOT_I slot_index, unsigned char *pslot_curr, unsigned char *pslot_reslvl)
{
	int ret = 0;
	core921x_slot_config_t slotcfg = {0};
	/* read current */
	unsigned char cfg2_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + (slot_index * 4) + 2;
	ret = vc921x_read_register(cfg2_addr, (unsigned char *)&slotcfg.slot_cfg2, 1);
	if (pslot_curr)
	{
		*pslot_curr = slotcfg.slot_cfg2.bits.current;
	}
	/* read reslvl */
	unsigned char cfg0_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + (slot_index * 4);
	unsigned char cfg3_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + (slot_index * 4) + 3;
	vc921x_read_register(cfg0_addr, (unsigned char *)&slotcfg.slot_cfg0, 1);
	vc921x_read_register(cfg3_addr, (unsigned char *)&slotcfg.slot_cfg3, 1);
	if (pslot_reslvl)
	{
		//*pslot_reslvl = slotcfg.slot_cfg3.bits.resistance;
		*pslot_reslvl = get_level_by_res_rxgain(slotcfg.slot_cfg3.bits.resistance, slotcfg.slot_cfg0.bits.rxgain);
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_ppgslot_current(VC921x_PPG_SLOT_I slot_index, unsigned char current)
{
	int ret = 0;
	core921x_slot_cfg2bit slotcfg2 = {0};
	unsigned char cfg2_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + (slot_index * 4) + 2;
	ret = vc921x_read_register(cfg2_addr, (unsigned char *)&slotcfg2, 1);
	slotcfg2.current = (current >= MAX_CURRENT) ? MAX_CURRENT : current;
	slotcfg2.current = (current <= MIN_CURRENT) ? MIN_CURRENT : current;
	ret = vc921x_write_register(cfg2_addr, (unsigned char *)&slotcfg2, 1);
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_ppgslot_resistance(VC921x_PPG_SLOT_I slot_index, unsigned char res_level, unsigned char allow_oversample )
{
	int ret = 0;
	unsigned char res = 0, rxgain = 0;
	core921x_slot_ppg_cfg0bit slotcfg0 = {0};
	core921x_slot_cfg3bit slotcfg3 = {0};
	unsigned char cfg0_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + (slot_index * 4);
	unsigned char cfg3_addr = CORE921x_CONFIG_SLOT_ADDR_BASE + (slot_index * 4) + 3;
	ret = vc921x_read_register(cfg0_addr, (unsigned char *)&slotcfg0, 1);
	ret = vc921x_read_register(cfg3_addr, (unsigned char *)&slotcfg3, 1);
	res_level = (res_level >= MAX_RES_LEVEL) ? MAX_RES_LEVEL : res_level;
	get_res_rxgain_by_level(res_level, &res, &rxgain);
	slotcfg3.resistance = res;
	slotcfg0.rxgain=rxgain;
#if 1
	if (slot_index <= 1 && allow_oversample)
	{
		slotcfg0.oversample = 1 * rxgain;
	}
#endif
	ret = vc921x_write_register(cfg0_addr, (unsigned char *)&slotcfg0, 1);
	ret = vc921x_write_register(cfg3_addr, (unsigned char *)&slotcfg3, 1);
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_slotx_pd_config( VC921x_SLOT_CHSEL slot0_pd, VC921x_SLOT_CHSEL slot1_pd, VC921x_SLOT_CHSEL slot2_pd )
{
	int ret = 0;
	core921x_pd_cfgbit pd_config = {0};
	pd_config.slot0_pdch = slot0_pd;
	pd_config.slot1_pdch = slot1_pd;
	pd_config.slot2_pdch = slot2_pd;
	ret = vc921x_write_register(0x4C, (unsigned char *)&pd_config, sizeof(pd_config));
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_anti_slot_config( unsigned char anti_current, VC921x_CFG_FUNC deslot0, VC921x_CFG_FUNC deslot1, VC921x_CFG_FUNC deslot2, VC921x_PPG_TXCH_I antich )
{
	int ret = 0;
	core921x_anti_cfgbit anti_config = {0};
	core921x_anti_cfgbit_1120mpw anti_config_1120mpw={0};
	if( core921x_nto_version )
	{
		anti_config.anti_current = anti_current>=7?7:anti_current;
		anti_config.deslot0 = deslot0;
		anti_config.deslot1 = deslot1;
		anti_config.deslot2 = deslot2;
		anti_config.antiTxch=antich;
		ret = vc921x_write_register(0x4D, (unsigned char *)&anti_config, sizeof(core921x_anti_cfgbit));
	}
	else
	{
		if( core921x_0808mpw ) return ret;
		anti_config_1120mpw.anti_current = anti_current>=7?7:anti_current;
		anti_config_1120mpw.deslot0 = deslot0;
		anti_config_1120mpw.deslot1 = deslot1;
		anti_config_1120mpw.deslot2 = deslot2;
		ret = vc921x_write_register(0x4D, (unsigned char *)&anti_config_1120mpw, sizeof(core921x_anti_cfgbit_1120mpw));
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_common_config(VC921x_CFG_FUNC deenv_en, VC921x_CFG_FUNC i2crelease_en, VC921x_CFG_FUNC bio_disfreqHop, VC921x_CFG_FUNC fifo_format, VC921x_CFG_FUNC fifo_en, unsigned char cpd)
{
	int ret = 0;
	core921x_com_cfgbit com_config = {0};
	com_config.deenv_en = deenv_en;
	com_config.i2crelease_en = i2crelease_en;
	com_config.bio_disfreqHop = bio_disfreqHop;
	com_config.fifoformat = fifo_format;
	com_config.fifo_en = fifo_en;
	com_config.cpd = cpd;
	if( core921x_0808mpw )
	{
		com_config.bio_disfreqHop = 0; /* deFlick */
		ret = vc921x_write_register(0x4D, (unsigned char *)&com_config, sizeof(com_config));
	}
	else
	{
		ret = vc921x_write_register(0x4E, (unsigned char *)&com_config, sizeof(com_config));
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_sample_frequency(unsigned short int div1, unsigned char div2, unsigned char div3)
{
	int ret = 0;
	unsigned char freq_config[4] = {0};
	freq_config[0] = (div1 >> 8);
	freq_config[1] = (div1 & 0xFF);
	freq_config[2] = div2;
	freq_config[3] = div3;
	if( core921x_0808mpw )
	{
		ret = vc921x_write_register(0x4E, freq_config, sizeof(freq_config));
	}
	else
	{
		ret = vc921x_write_register(0x4F, freq_config, sizeof(freq_config));
	}
	return ret;
}

/****************************************************************
 * CORE_API.write()/set()
 * txchx_comconfig & ppg threshold configuration
 * write or set config registers
 ***************************************************************/
CORE921x_FUNC_RAM_SECTION int __core921x_set_threshold_config(unsigned char ppgth_h, unsigned char ppgth_l)
{
	int ret = 0;
	core921x_ppgth_cfgbit ppgth_config = {0};
	ppgth_config.ppgthh = (ppgth_h >= 0xf) ? 0xf : ppgth_h;
	ppgth_config.ppgthl = (ppgth_l >= 0xf) ? 0xf : ppgth_l;
	if( core921x_0808mpw )
	{
		ret = vc921x_write_register(0x52, (unsigned char *)&ppgth_config, 1);
	}
	else
	{
		ret = vc921x_write_register(0x53, (unsigned char *)&ppgth_config, 1);
	}
	return ret;
}
/****************************************************************
 * CORE_API.write()/set()
 * extra(ADC,BIO,temperature,AT/DT) configuration
 * write or set config registers
 ***************************************************************/
CORE921x_FUNC_RAM_SECTION int __core921x_set_interrupt_config(VC921x_IO_MODE int_mode, VC921x_IO_DIR int_dir, VC921x_IO_PULSE_TIM int_len, unsigned char evt_en)
{
	int ret = 0;
	core921x_int_cfgbit int_config = {0};
	int_config.intmode = (unsigned char)int_mode;
	int_config.intdir = (unsigned char)int_dir;
	int_config.intlen = (unsigned char)int_len;
	if (evt_en & VC921x_EN_EVT_FREQ2)
	{
		int_config.intfreq2_en = 1;
	}
	if (evt_en & VC921x_EN_EVT_FIFO)
	{
		int_config.intfifo_en = 1;
	}
	if (evt_en & VC921x_EN_EVT_OVLD)
	{
		int_config.intov_en = 1;
	}
	if (evt_en & VC921x_EN_EVT_PPG)
	{
		int_config.intppg_en = 1;
	}
	if( core921x_0808mpw )
	{
		ret = vc921x_write_register(0x53, (unsigned char *)&int_config, sizeof(int_config));
	}
	else
	{
		ret = vc921x_write_register(0x54, (unsigned char *)&int_config, sizeof(int_config));
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_bioslot_config(VC921x_CFG_FUNC bioinn_en, VC921x_CFG_FUNC bioext_en, VC921x_BIO_MODE biofifo_mode, VC921x_BIO_CHSEL bio_chsel, unsigned char biofreq, unsigned char biocap, unsigned char biotime) 
{
	int ret = 0;
	core921x_bio_cfg0bit bio_config0 = {0};
	core921x_bio_cfg1bit bio_config1 = {0};
	bio_config0.bio_inn_en = bioinn_en;
	bio_config0.bio_ext_en = bioext_en;
	bio_config0.bio_mode = biofifo_mode;
	bio_config0.bio_pdch = bio_chsel;
	bio_config0.bio_freq = (biofreq > 3) ? 3 : biofreq;

	bio_config1.bio_capadd = (biocap > 0x1f) ? (0x1f) : biocap;
	bio_config1.bio_time = (biotime > 0x7) ? (0xf) : biotime;
	if( core921x_0808mpw )
	{
		ret = vc921x_write_register(0x54, (unsigned char *)&bio_config0, 1);
		ret = vc921x_write_register(0x55, (unsigned char *)&bio_config1, 1);
	}
	else
	{
		ret = vc921x_write_register(0x55, (unsigned char *)&bio_config0, 1);
		ret = vc921x_write_register(0x56, (unsigned char *)&bio_config1, 1);
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_bioinn_addcap(unsigned char biocap)
{
	int ret = 0;
	core921x_bio_cfg1bit bio_config1 = {0};
	if( core921x_0808mpw )
	{
		vc921x_read_register(0x55, (unsigned char *)&bio_config1, 1);
		bio_config1.bio_capadd = (biocap > 0x1f) ? (0x1f) : biocap;
		ret = vc921x_write_register(0x55, (unsigned char *)&bio_config1, 1);
	}
	else
	{
		vc921x_read_register(0x56, (unsigned char *)&bio_config1, 1);
		bio_config1.bio_capadd = (biocap > 0x1f) ? (0x1f) : biocap;
		ret = vc921x_write_register(0x56, (unsigned char *)&bio_config1, 1);
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_temperature_config(VC921x_CFG_FUNC tempslot0_en, VC921x_TEMP_SLOT tempslot0_chsel, unsigned char tempslot0_current, 
VC921x_CFG_FUNC tempslot1_en, VC921x_TEMP_SLOT tempslot1_chsel, unsigned char tempslot1_current )
{
	int ret = 0;
	core921x_temp_cfgbit temp_config[2] = {0};
	temp_config[0].temp_enable = tempslot0_en;
	temp_config[0].temp_slotch = tempslot0_chsel;
	temp_config[0].temp_currset = (tempslot0_current >= 7) ? 7 : tempslot0_current;
	temp_config[1].temp_enable = tempslot1_en;
	temp_config[1].temp_slotch = tempslot1_chsel;
	temp_config[1].temp_currset =  (tempslot1_current >= 7) ? 7 : tempslot1_current;
	if(core921x_0808mpw)
	{
		ret = vc921x_write_register(0x56, (unsigned char *)&temp_config, sizeof(temp_config));
	}
	else
	{
		ret = vc921x_write_register(0x57, (unsigned char *)&temp_config, sizeof(temp_config));
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_adc_config( VC921x_ADC_RESOLUTION adc_resulution, VC921x_CFG_FUNC ovdata_sum_enable )
{
	int ret=0;
	core921x_adc_config_t adc_config={0};
	core921x_adc_config_t_1120mpw adc_config_1120mpw={0};
	if( core921x_nto_version )
	{
		adc_config.ppg_resulution=adc_resulution;
		adc_config.ovtype = ovdata_sum_enable;
		adc_config.cmpset = 3;
		adc_config.env_clkdiv=0;
		adc_config.adc_speed=0;
		ret = vc921x_write_register(0x59, (unsigned char *)&adc_config, sizeof(adc_config));
	}
	else
	{
		adc_config_1120mpw.ppg_resulution=adc_resulution;
		adc_config_1120mpw.ovtype = ovdata_sum_enable;
		adc_config_1120mpw.reserved = 0;
		adc_config_1120mpw.env_clkdiv=0;
		adc_config_1120mpw.adc_speed=0;
		if( core921x_0808mpw )
		{
			ret = vc921x_write_register(0x58, (unsigned char *)&adc_config_1120mpw, sizeof(adc_config_1120mpw));
		}
		else
		{
			ret = vc921x_write_register(0x59, (unsigned char *)&adc_config_1120mpw, sizeof(adc_config_1120mpw));
		}
	}
	//CORE921x_DEBUG_LOG("write register adc_resulution=[%d],ovdata_sum_enable=[%d]", adc_resulution, ovdata_sum_enable);
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_set_rcosc_frequency(unsigned char oscset)
{
	int ret = 0;
	if( core921x_0808mpw )
	{
		ret = vc921x_write_register(0x59, &oscset, 1);
	}
	else
	{
		ret = vc921x_write_register(0x5A, &oscset, 1);
	}
	return ret;
}

CORE921x_FUNC_RAM_SECTION int __core921x_write_work_cmd(VC921x_WORK_CMD cmd) //
{
	int ret = 0;
	unsigned char wcmd = 0;
	switch (cmd)
	{
	case VC921x_STOP_WORK_CMD:
		wcmd = 0x00;
		break;
	case VC921x_START_WORK_CMD:
		wcmd = 0x5A;
		break;
	case VC921x_RESET_SOFT_CMD:
		wcmd = 0xA5;
		break;
	default:
		return 1;
	}
	ret = vc921x_write_register(CORE921x_WORK_CMD_ADDR_BASE, &wcmd, 1);
	return ret;
}
