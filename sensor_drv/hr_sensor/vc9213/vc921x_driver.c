/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-11-03 01:20:20
 * @LastEditTime: 2025-11-12 15:48:38
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/
#include "vc921x_core_com.h"
#include "vc921x_driver_config.h"
#include "vc921x_driver.h"

#if (VC921x_CFG_WEAR_BIO_OLD_EN==VC921x_FUNC_ENABLE)
#include "BIODetect_V15_1.h"
#endif

#ifndef VC_ABS_MAX
#define VC_ABS_MAX(a, b, max) (((a) > (b)) ? ((a) - (b)) : (max + (a) - (b)))
#endif
#ifndef VC_ABS
#define VC_ABS(a, b) (((a) > (b)) ? ((a) - (b)) : ((b) - (a)))
#endif

#ifndef VC921x_ENV_CONVERT
#define VC921x_ENV_CONVERT( hex_env ) (((hex_env)>>8)*50+((hex_env)&0xff))
#endif

unsigned short int VC921x_CFG_MCU_TICK_FREQUENCY=32768; /* extern unsigned short int VC921x_CFG_MCU_TICK_FREQUENCY; */
unsigned short int VC921x_WEAR_PARAM_BIO_ABS_HOLD=100; /* extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_HOLD;  */
unsigned short int VC921x_WEAR_PARAM_BIO_ABS_DROP=100; /* extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_HOLD;  */

static unsigned int bio_value1;
static unsigned int bio_value2;
static unsigned int bio_diff;

static unsigned int get_wear_param_bio_delta(void)
{
    return bio_diff ? bio_diff : VC921x_WEAR_PARAM_BIO_DELTA;
}

int vc921x_drv_calc_wear_param_bio_delta(unsigned int value1, unsigned int value2)
{
    int ret = -1;
    unsigned int delta = VC_ABS(value1, value2) * 0.5f;
    if (delta > BIO_IN) {
        bio_diff = delta;
        ret = 0;
    }

    VCARE_DBG_ERR( "value:[%d, %d], bio_diff:%d.", value1, value2, bio_diff);
    return ret;
}

static unsigned int vc921x_calc_ps_reflect_thh( unsigned char psI, unsigned char psR, unsigned char ps_adcbit )
{
#if 0
	unsigned int calc_psthh = 0;
	float fix_I = vcare_I_exponent_func( 0.8f, VC921x_WEAR_PARAM_PS_CURRENT );
	float fix_R = vcare_R_exponent_func( 100.0f*(1<<VC921x_WEAR_PARAM_PS_GAIN), VC921x_WEAR_PARAM_PS_RESISTANCE );
	float real_I= vcare_I_exponent_func( 0.8f, psI );
	float real_R= vcare_R_exponent_func( 100.0f*(1<<VC921x_PPG_GAIN), psR ); /* !!notice:gain_min=1 */

	unsigned int adc_gain=1<<(ps_adcbit-16);
	float k = (real_I*real_R)/(fix_I*fix_R*(1<<VC921x_WEAR_PARAM_PS_GAIN));
	calc_psthh=k*VC921x_WEAR_PARAM_PSTH*adc_gain;
	
	VCARE_DBG_LOG( "fix_I=%d(%f)mA, fix_R=%d(%f)K", VC921x_WEAR_PARAM_PS_CURRENT, fix_I, VC921x_WEAR_PARAM_PS_RESISTANCE, fix_R );
	VCARE_DBG_LOG( "real_I=%d(%f)mA,real_R=%d(%f)K", psI, real_I, psR, real_R );
	VCARE_DBG_LOG("adcgain(%d,k=%f),fix_psthh=%d,calc_psthh=%d",adc_gain,k, VC921x_WEAR_PARAM_PSTH, calc_psthh );
	return calc_psthh;
#else
	unsigned int calc_psthh = 0;
	unsigned int fix_I = vcare_I_exponent_func( 800, VC921x_WEAR_PARAM_PS_CURRENT )/100; /* 0.1mA */
	unsigned int fix_R = vcare_R_exponent_func( 100*(1<<VC921x_WEAR_PARAM_PS_GAIN), VC921x_WEAR_PARAM_PS_RESISTANCE );
	unsigned int real_I= vcare_I_exponent_func( 800, psI )/100; /* 0.1mA */
	unsigned int real_R= vcare_R_exponent_func( 100*(1<<VC921x_PPG_GAIN), psR ); /* !!notice:gain_min=1 */
	
	if( 0==fix_I ) fix_I=8;
	if( 0==real_I ) real_I=8;
	unsigned int adc_gain=1<<(ps_adcbit-16);
	unsigned int k = 1000*(real_I*real_R)/(fix_I*fix_R*(1<<VC921x_WEAR_PARAM_PS_GAIN));
	calc_psthh=k*VC921x_WEAR_PARAM_PSTH*adc_gain/1000;
	
	VCARE_DBG_LOG( "fix_I=%d(%d)mA, fix_R=%d(%d)K", VC921x_WEAR_PARAM_PS_CURRENT, fix_I, VC921x_WEAR_PARAM_PS_RESISTANCE, fix_R );
	VCARE_DBG_LOG( "real_I=%d(%d)mA,real_R=%d(%d)K", psI, real_I, psR, real_R );
	VCARE_DBG_LOG("adcgain(%d,k=%d),fix_psthh=%d,calc_psthh=%d",adc_gain,k, VC921x_WEAR_PARAM_PSTH, calc_psthh );
	return calc_psthh;
#endif
}

static unsigned short startup_inntemperature=0;
static unsigned int check_cpu_tick[2]={0}, check_dev_tick[2]={0};
static int drv921x_nto_version=0;
/* [dichotomy] startup will calc rcosc */
static unsigned char rcosc_max = 127;
static unsigned char rcosc_min = 0;
static unsigned char rcosc_mid = 63;

/* [dichotomy] reset bio param */
#define VC921x_CALC_BIOINN_OFFSET 100
static unsigned short int last_ext_bio=0; /* 判断外部bio的稳定性 */
/* 二分夹为二选一时，分别测试记录得到最合适得值 */
static unsigned char remember_biomax_mark=0; 
static unsigned char remember_biomin_mark=0;
static unsigned short int remember_biomax_value = 0;
static unsigned short int remember_biomin_value = 0;
/* 二分中值及采样标志 */
static unsigned short int last_inn_bio_mid=0; 
static unsigned char set_flg_mid=0;
/* 二分初始数据 */
static unsigned char set_cap_max=31; 
static unsigned char set_cap_mid=16;
static unsigned char set_cap_min=1;

#if (VC921x_USE_MEMORY_SELECT == VC921x_USE_STATIC_MEMORY)
static vc921x_sample_info_t sample_info = {0};	/* sample config & sample result */
static vc921x_adjust_info adjust_info[3] = {0}; /* slot_adjust_infomation */
static vc921x_wear_info wear_info = {0};		/* wear_status_infomation */
static vc921x_clk_info clk_info = {0};			/* oscclk_calibration_infomation */
static vc921x_drv_info drv_info = {0};			/* driver_param_infomation */
static vc921x_sample_info_t *sample_info_handle = &sample_info;
static vc921x_adjust_info *adjust_info_handle[3] = { &adjust_info[0], &adjust_info[1], &adjust_info[2] };
static vc921x_wear_info *wear_info_handle = &wear_info;
static vc921x_clk_info *clk_info_handle = &clk_info;
static vc921x_drv_info *drv_info_handle = &drv_info;

#elif (VC921x_USE_MEMORY_SELECT==VC921x_USE_FIXDYNC_MEMORY)
static vc921x_sample_info_t *sample_info_handle = NULL;
static vc921x_adjust_info *adjust_info_handle[3] = {NULL, NULL,NULL};
static vc921x_wear_info *wear_info_handle = NULL;
static vc921x_clk_info *clk_info_handle = NULL;
static vc921x_drv_info *drv_info_handle = NULL;
#endif

static void drv_calibration_clk_clear(void);
static int drv_read_sample_param(vc921x_sample_info_t *psample_ret);
static int drv_read_fifo_data(vc921x_sample_info_t *psample_result);
static int drv_read_event_status(vc921x_drv_info *pdrv_info);

/********************************************************************************************************
 * 驱动参数内存申请/释放，初始化/结束使用
 ********************************************************************************************************/
int vc921x_drv_memroy_alloc(void)
{
#if (VC921x_USE_MEMORY_SELECT == VC921x_USE_FIXDYNC_MEMORY)
	sample_info_handle = vc921x_malloc(sizeof(vc921x_sample_info_t));
	if (NULL == sample_info_handle)
	{
		VCARE_DBG_ERR("sample_info_handle malloc failed");
		goto SAMPLE_INFO_MEM_ERROR;
	}
	vcare_memset(sample_info_handle, 0, sizeof(vc921x_sample_info_t));

	adjust_info_handle[0] = vc921x_malloc(sizeof(vc921x_adjust_info));
	if (NULL == adjust_info_handle[0])
	{
		VCARE_DBG_ERR("adjust_info_handle[0] malloc failed");
		goto ADJ_INFO0_MEM_ERROR;
	}
	vcare_memset(adjust_info_handle[0], 0, sizeof(vc921x_adjust_info));

	adjust_info_handle[1] = vc921x_malloc(sizeof(vc921x_adjust_info));
	if (NULL == adjust_info_handle[1])
	{
		VCARE_DBG_ERR("adjust_info_handle[1] malloc failed");
		goto ADJ_INFO1_MEM_ERROR;
	}
	vcare_memset(adjust_info_handle[1], 0, sizeof(vc921x_adjust_info));
	
	adjust_info_handle[2] = vc921x_malloc(sizeof(vc921x_adjust_info));
	if (NULL == adjust_info_handle[2])
	{
		VCARE_DBG_ERR("adjust_info_handle[2] malloc failed");
		goto ADJ_INFO2_MEM_ERROR;
	}
	vcare_memset(adjust_info_handle[2], 0, sizeof(vc921x_adjust_info));

	wear_info_handle = vc921x_malloc(sizeof(vc921x_wear_info));
	if (NULL == wear_info_handle)
	{
		VCARE_DBG_ERR("wear_info_handle malloc failed");
		goto WEAR_INFO_MEM_ERROR;
	}
	vcare_memset(wear_info_handle, 0, sizeof(vc921x_wear_info));

	clk_info_handle = vc921x_malloc(sizeof(vc921x_clk_info));
	if (NULL == clk_info_handle)
	{
		VCARE_DBG_ERR("clk_info_handle malloc failed");
		goto CLK_INFO_MEM_ERROR;
	}
	vcare_memset(clk_info_handle, 0, sizeof(vc921x_clk_info));

	drv_info_handle = vc921x_malloc(sizeof(vc921x_drv_info));
	if (NULL == drv_info_handle)
	{
		VCARE_DBG_ERR("drv_info_handle malloc failed");
		goto DRV_INFO_MEM_ERROR;
	}
	vcare_memset(drv_info_handle, 0, sizeof(vc921x_drv_info));
	return 0;

DRV_INFO_MEM_ERROR:
	vc921x_free(clk_info_handle);
CLK_INFO_MEM_ERROR:
	vc921x_free(wear_info_handle);
WEAR_INFO_MEM_ERROR:
	vc921x_free(adjust_info_handle[2]);
ADJ_INFO2_MEM_ERROR:
	vc921x_free(adjust_info_handle[1]);
ADJ_INFO1_MEM_ERROR:
	vc921x_free(adjust_info_handle[0]);
ADJ_INFO0_MEM_ERROR:
	vc921x_free(sample_info_handle);
SAMPLE_INFO_MEM_ERROR:
	return -1;
#else
	return 0;
#endif
}
int vc921x_drv_memroy_free(void)
{
#if (VC921x_USE_MEMORY_SELECT == VC921x_USE_FIXDYNC_MEMORY)
	vc921x_free(drv_info_handle);
	vc921x_free(clk_info_handle);
	vc921x_free(wear_info_handle);
	vc921x_free(adjust_info_handle[2]);
	vc921x_free(adjust_info_handle[1]);
	vc921x_free(adjust_info_handle[0]);
	vc921x_free(sample_info_handle);
#endif
	return 0;
}
static void drv_sample_result_memroy_finished(vc921x_sample_info_t *presult_info)
{
	unsigned char i = 0;
	presult_info->wear_drop_flag = 0;
	if (drv_info_handle->fifo_read_data_valid)
	{
		/* ppg ps slot */
		for (i = 0; i < 3; i++)
		{
			presult_info->slot_result[i].ppg_num = 0;
			vcare_memset(presult_info->slot_result[i].ppg_buffer, 0, sizeof(presult_info->slot_result[i].ppg_buffer));
			#if VC921x_PPGADJ_REAL_EN
			vcare_memset(presult_info->slot_result[i].ppg_infomation, 0, sizeof(presult_info->slot_result[i].ppg_infomation) );
			presult_info->slot_result[i].ppg_infomation[0].flag = 1;
			presult_info->slot_result[i].ppg_infomation[0].ppg_idx=0;
			presult_info->slot_result[i].ppg_infomation[0].ppg_cur = presult_info->slot_result[i].slot_current;
			presult_info->slot_result[i].ppg_infomation[0].ppg_res = presult_info->slot_result[i].slot_resistance;
			#endif
		}
		/* bioinn bioext */
		presult_info->extra_result.bio_fifo_num = 0;
		vcare_memset(presult_info->extra_result.bioinn_buffer, 0, sizeof(presult_info->extra_result.bioinn_buffer));
		vcare_memset(presult_info->extra_result.bioext_buffer, 0, sizeof(presult_info->extra_result.bioext_buffer));
	}
}

/********************************************************************************************************
 * 驱动参数保存部分
 ********************************************************************************************************/
static int drv_infomation_param_save(void)
{
	int ret = 0;
	unsigned char save_buf[12] = {0};
	save_buf[0] = 0xAA;
	save_buf[1] = drv_info_handle->optimal_bio_valid = 1;
	save_buf[2] = drv_info_handle->optimal_cap;

	save_buf[3] = (drv_info_handle->optimal_bio_gap >> 24) & 0xff; /* calibration deviation */
	save_buf[4] = (drv_info_handle->optimal_bio_gap >> 16) & 0xff;
	save_buf[5] = (drv_info_handle->optimal_bio_gap >> 8) & 0xff;
	save_buf[6] = (drv_info_handle->optimal_bio_gap >> 0) & 0xff;
	save_buf[7] = (drv_info_handle->optimal_bio_temp >> 24) & 0xff; /* temperature deviation */
	save_buf[8] = (drv_info_handle->optimal_bio_temp >> 16) & 0xff;
	save_buf[9] = (drv_info_handle->optimal_bio_temp >> 8) & 0xff;
	save_buf[10] = (drv_info_handle->optimal_bio_temp >> 0) & 0xff;
	ret = vc921x_param_write_flash(save_buf, sizeof(save_buf));
	drv_info_handle->optimal_bio_load = 0;
	VCARE_DBG_LOG("save bio param: %d,%d,%d,%d(temp)", drv_info_handle->optimal_bio_valid, drv_info_handle->optimal_cap, drv_info_handle->optimal_bio_gap, drv_info_handle->optimal_bio_temp);
	return ret; /* successed return 0 */
}
static int drv_infomation_param_load(void)
{
	int ret = 0;
	unsigned char load_buf[12] = {0};
	if( drv_info_handle->optimal_bio_load )
	{
		return 0;
	}
	ret = vc921x_param_read_flash(load_buf, sizeof(load_buf));
	if (load_buf[0] == 0xAA)
	{
		drv_info_handle->optimal_bio_valid = load_buf[1];
		drv_info_handle->optimal_cap = load_buf[2];
		drv_info_handle->optimal_bio_gap = (int)((load_buf[3] << 24) + (load_buf[4] << 16) + (load_buf[5] << 8) + (load_buf[6]));
		drv_info_handle->optimal_bio_temp= (int)((load_buf[7] << 24) + (load_buf[8] << 16) + (load_buf[9] << 8) + (load_buf[10]));
	}
	else
	{
		drv_info_handle->optimal_bio_valid = 0;
		drv_info_handle->optimal_cap = 0;
		drv_info_handle->optimal_bio_gap = 0;
		drv_info_handle->optimal_bio_temp=0;
		ret=0;
	}
	drv_info_handle->optimal_bio_load = 1;
	VCARE_DBG_LOG("load bio param: %d,%d,%d,%d(temp)", drv_info_handle->optimal_bio_valid, drv_info_handle->optimal_cap, drv_info_handle->optimal_bio_gap, drv_info_handle->optimal_bio_temp);
	return ret; /* successed return 0 */
}
/* clear param,and  */
static int drv_infomation_param_reset(void)
{
	drv_info_handle->optimal_bio_valid = 0;
	drv_info_handle->optimal_cap = 0;
	drv_info_handle->optimal_bio_gap = 0;
	drv_info_handle->optimal_bio_temp=0;
	/* init [dichotomy]param */
	last_ext_bio=0;
	remember_biomax_mark=0; 
	remember_biomin_mark=0;
	remember_biomax_value = 0;
	remember_biomin_value = 0;
	/* 二分中值及采样标志 */
	last_inn_bio_mid=0; 
	set_flg_mid=0;
	/* 二分初始数据 */
	set_cap_max=31; 
	set_cap_mid=16;
	set_cap_min=1;
	return 0;
}
/*****************************************************************************
 * driver_work_mode table:
 * {WORK_MODE, MODE_INIT_FUNC, MODE_HANDLER_FUNC }
 *****************************************************************************/
static const vc921x_mode_ops *sel_mode_ops = NULL;
static int drv_heartrate_mode_init(void);
static int drv_spo2_mode_init(void);
static int drv_bloodpressure_mode_init(void);
static int drv_wear_mode_init(void);
static int drv_temperature_mode_init(void);
static int drv_factory_green_ps_mode_init(void);
static int drv_factory_ir_red_mode_init(void);
static int drv_hrspo2_mode_init(void);
/*handler*/
static int drv_ppg_mode_handler(const void *ops_self, vcare_ppg_device_t *pdev);
static int drv_factory_mode_handler(const void *ops_self, vcare_ppg_device_t *pdev);

static const vc921x_mode_ops mode_ops[] =
	{
		/* work_mode, work_mode_init, work_mode_handler */
		{WORK_MODE_HR, drv_heartrate_mode_init, drv_ppg_mode_handler},
		{WORK_MODE_SPO2, drv_spo2_mode_init, drv_ppg_mode_handler},
		{WORK_MODE_HRV, drv_heartrate_mode_init, drv_ppg_mode_handler},
		{WORK_MODE_STRESS, drv_heartrate_mode_init, drv_ppg_mode_handler},
		{WORK_MODE_BLOODPRESSURE, drv_bloodpressure_mode_init, drv_ppg_mode_handler},
		{WORK_MODE_WEAR, drv_wear_mode_init, drv_ppg_mode_handler},
		{WORK_MODE_TEMPERATURE, drv_temperature_mode_init, drv_ppg_mode_handler},
		{WORK_MODE_FACTORY0, drv_factory_green_ps_mode_init, drv_factory_mode_handler},
		{WORK_MODE_FACTORY1, drv_factory_ir_red_mode_init, drv_factory_mode_handler},
		{WORK_MODE_HRSPO2, drv_hrspo2_mode_init, drv_ppg_mode_handler},
};

/******************************************************************************
 * 初始化部分
 ******************************************************************************/
static void drv_infomation_param_init(vcare_ppg_device_t *pdev)
{
	int i;
	unsigned char max_cur = 0, min_cur = 0, max_res_lvl = 0, min_res_lvl = 0;
	/* slot_adjust param */
	core921x_read_slot_adjust_param(&max_res_lvl, &min_res_lvl, &max_cur, &min_cur);
	for (i = 0; i < 3; i++)
	{
		adjust_info_handle[i]->const_max_current = max_cur;
		adjust_info_handle[i]->const_min_current = min_cur;
		adjust_info_handle[i]->max_current = max_cur;
		adjust_info_handle[i]->const_max_res_level = max_res_lvl;
		adjust_info_handle[i]->const_min_res_level = min_res_lvl;
		adjust_info_handle[i]->max_res_level = max_res_lvl;
		adjust_info_handle[i]->adj_param.current_step = VC921x_ADJ_I_STEP_DFT;
		adjust_info_handle[i]->adj_param.direction = VC921x_ADJUST_DIR_NONE;
		adjust_info_handle[i]->adj_param.direction_last = VC921x_ADJUST_DIR_NONE;
		adjust_info_handle[i]->fix_spo2_cur = 0;
		if( 0!=drv_info_handle->hr_algo_mode && ( WORK_MODE_HR==drv_info_handle->work_mode ) )
		{
			adjust_info_handle[i]->const_min_current = VC921x_PPG_SPORT_MINCUR;
		}
	}
#if VC921x_CFG_PPGO2_FIX_CUR
	if( WORK_MODE_SPO2==drv_info_handle->work_mode )
	{
		adjust_info_handle[0]->fix_spo2_cur = 1;
		adjust_info_handle[1]->fix_spo2_cur = 1;
		VCARE_DBG_LOG("WORK_MODE_SPO2 fix spo2 cur");
	}
	else if( WORK_MODE_HRSPO2==drv_info_handle->work_mode )
	{
		adjust_info_handle[1]->fix_spo2_cur = 1;
		adjust_info_handle[2]->fix_spo2_cur = 1;
		VCARE_DBG_LOG("WORK_MODE_HRSPO2 fix spo2 cur");
	}
#endif
	/* dev_wear param */
	drv_info_handle->optimal_bio_valid =1; /* 先置1，等待在factory模式下主动清除后进行配平 */
#if (VC921x_WEAR_DFT_HOLD == VC921x_CFG_WEAR_DEFAULT_STA)
	wear_info_handle->last_status = (WEAR_STA_NONE == wear_info_handle->last_status) ? WEAR_STA_HOLD : wear_info_handle->last_status;
#else
	#if (VC921x_CFG_WEAR_BIO_OLD_EN!=VC921x_FUNC_ENABLE)
	/* 注意：只能非边沿活体的条件下，第一次或者停止工作后，重置活体状态为DROP。边沿的方式调用stop因为机制问题，无论如何都不能完美处理stop之后的状态 */
	wear_info_handle->bio_wear_result = (WEAR_STA_NONE == wear_info_handle->last_status) ? VC921x_BIO_STA_DROP : wear_info_handle->bio_wear_result;
	#endif
	wear_info_handle->last_status = (WEAR_STA_NONE == wear_info_handle->last_status) ? WEAR_STA_DROP : wear_info_handle->last_status;
#endif
#if (VC921x_FUNC_ENABLE != VC921x_CFG_WEAR_DETECTION)
	wear_info_handle->last_status = WEAR_STA_HOLD;
#endif
	/* 切换模式如果为摘下时，需要关灯 */
	if (wear_info_handle->last_status == WEAR_STA_DROP && (drv_info_handle->work_mode != WORK_MODE_FACTORY0 && drv_info_handle->work_mode != WORK_MODE_FACTORY1))
	{
		for (i = 0; i < 3; i++)
		{
			if (sample_info_handle->slot_result[i].slot_enwork == 1)
			{
				core921x_set_enable_config((VC921x_PPG_SLOT_I)i, VC921x_CFG_DISABLE);
				sample_info_handle->slot_result[i].slot_enwork = 0;
			}
			if( drv_info_handle->ppg_convert_ps )
			{
				drv_info_handle->ppg_convert_ps=0;
				VC921x_PS_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[2] /*slot2_ps*/, VC921x_IN_STORE /*storefifo*/, VC921x_WEAR_PARAM_PS_CURRENT /*current*/, VC921x_WEAR_PARAM_PS_RESISTANCE /*resistance*/);
				core921x_sample_slotx_config( VC921x_PPG_SLOT_2, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_WEAR_PARAM_PS_GAIN /*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
			}
		}
	}
	wear_info_handle->wear_status = wear_info_handle->last_status;
	pdev->wear = wear_info_handle->last_status;

	wear_info_handle->drop_cnt = VC921x_CFG_WEAR_DROP_CNT;
	wear_info_handle->hold_cnt = VC921x_CFG_WEAR_HOLD_CNT;
	wear_info_handle->acce_wear_status = WEAR_STA_HOLD;
	wear_info_handle->algo_wear_status = WEAR_STA_HOLD;
	/* dev_clk param */
	drv_calibration_clk_clear();
	/* read_fifo_address */
	drv_info_handle->read_fifo_address = 0;
	if( drv_info_handle->work_mode==WORK_MODE_SPO2 || drv_info_handle->work_mode==WORK_MODE_HRSPO2 )
	{
		drv_info_handle->ppg_max_thval = VC921x_PPG_SPO2_MAX_DEFT_THVAL;
		drv_info_handle->ppg_min_thval = VC921x_PPG_SPO2_MIN_DEFT_THVAL;
	}
	else
	{
		drv_info_handle->ppg_max_thval = VC921x_PPG_MAX_DEFT_THVAL;
		drv_info_handle->ppg_min_thval = VC921x_PPG_MIN_DEFT_THVAL;
	}
	if (wear_info_handle->bio_wear_result == VC921x_BIO_STA_NONE)
	{
#if (VC921x_CFG_WEAR_BIO_OLD_EN==VC921x_FUNC_ENABLE)
		f_BIOInit( get_wear_param_bio_delta(), VC921x_WEAR_PARAM_PS_DELTA );
		VCARE_DBG_LOG("f_BIOedgeinit(%d, %d)", get_wear_param_bio_delta(), VC921x_WEAR_PARAM_PS_DELTA );
//		f_BIOInit( VC921x_WEAR_PARAM_BIO_DELTA, VC921x_WEAR_PARAM_PS_DELTA );
//		VCARE_DBG_LOG("f_BIOedgeinit(%d, %d)", VC921x_WEAR_PARAM_BIO_DELTA, VC921x_WEAR_PARAM_PS_DELTA );
#endif
	}
}

static int drv_calc_bioinn_auto_addcap(unsigned char status, vc921x_sample_info_t *psample_info)
{
	unsigned char finished_set=0;
	unsigned char finished_mark=0;
	#if VC921x_CFG_IRQ_BY_TIMER_EN
	if ( 1==drv_info_handle->fifo_read_data_valid )
	#else
	if (status & VC921x_EVENT_INTPS_RDY)
	#endif
	{
		if (drv_info_handle->optimal_bio_valid)
		{
			return 0;
		}
		/* 判断是否bioext发生变化，如果变化太大，那么直接校准失败 */
		if( last_ext_bio!=0 && VC_ABS(last_ext_bio,psample_info->extra_result.bioext_data)>=20 )
		{
			VCARE_DBG_ERR("calc bioinn error, bioext running...");
		}
		last_ext_bio = psample_info->extra_result.bioext_data;
		/* 二分法校准，循环赋值，设置参数与采样值呈负相关 */
		if( set_flg_mid==1 )
		{
			set_flg_mid=0;
			last_inn_bio_mid=psample_info->extra_result.bioinn_data;
		}
		if( last_inn_bio_mid==0 )
		{
			core921x_set_bioinn_addcap(psample_info,set_cap_mid);
			set_flg_mid=1;
			return 0;
		}
		/* 在合理范围内快速退出 */
		if( (psample_info->extra_result.bioext_data-VC921x_CALC_BIOINN_OFFSET)<=last_inn_bio_mid && (psample_info->extra_result.bioext_data+VC921x_CALC_BIOINN_OFFSET)>=last_inn_bio_mid )
		{
			finished_set=set_cap_mid;
			finished_mark=1;
			VCARE_DBG_LOG("(+-100)now set cap[%d,%d,%d],now_bio_val[%d](%d) ->set[%d]", set_cap_min,set_cap_mid, set_cap_max,
			last_inn_bio_mid,  psample_info->extra_result.bioext_data, last_inn_bio_mid );
		}
		else /* 不在范围，范围比较大，继续二分 */
		{
			/* 检索完成，需要再min和max中取一个值 */
			if( (set_cap_max-set_cap_min)<=1 )
			{
				if(remember_biomax_mark==1)
				{
					remember_biomax_mark=0;
					remember_biomax_value = psample_info->extra_result.bioinn_data;
				}
				if( remember_biomin_mark==1 )
				{
					remember_biomin_mark=0;
					remember_biomin_value = psample_info->extra_result.bioinn_data;
				}
				if( remember_biomax_value==0 )
				{
					remember_biomax_mark=1;
					core921x_set_bioinn_addcap(psample_info,set_cap_max);
					return 0;
				}
				if( remember_biomin_value==0 )
				{
					remember_biomin_mark=1;
					core921x_set_bioinn_addcap(psample_info,set_cap_min);
					return 0;
				}
				if( VC_ABS(remember_biomin_value,psample_info->extra_result.bioext_data) <= VC_ABS(remember_biomax_value,psample_info->extra_result.bioext_data) )
				{
					finished_set=set_cap_min;/* 取min,结束 */
					last_inn_bio_mid = remember_biomin_value;
				}
				else 
				{
					finished_set=set_cap_max;/* 取max，结束 */
					last_inn_bio_mid = remember_biomax_value;
				}
				finished_mark=1;
				VCARE_DBG_LOG("mingap(%d)[%d],maxgap(%d)[%d]->(%d)",set_cap_min,VC_ABS(remember_biomin_value,psample_info->extra_result.bioext_data),
				set_cap_max,VC_ABS(remember_biomax_value,psample_info->extra_result.bioext_data), finished_set);
			}
			/* 继续执行二分逼近 */
			if( last_inn_bio_mid<psample_info->extra_result.bioext_data )
			{
				VCARE_DBG_LOG("(mid<bioext)now set cap[%d,%d,%d],now_bio_val[%d](%d) ->set[%d]", set_cap_min,set_cap_mid, set_cap_max,
				last_inn_bio_mid, psample_info->extra_result.bioext_data, (set_cap_min+set_cap_mid)/2 );
				set_cap_max = set_cap_mid;
				set_cap_mid = (set_cap_min+set_cap_mid)/2;
				set_flg_mid = 1;
				core921x_set_bioinn_addcap(psample_info,set_cap_mid);
			}
			else if( last_inn_bio_mid>psample_info->extra_result.bioext_data )
			{
				VCARE_DBG_LOG("(mid>bioext)now set cap[%d,%d,%d],now_bio_val[%d](%d) ->set[%d]", set_cap_min,set_cap_mid, set_cap_max,
				last_inn_bio_mid, psample_info->extra_result.bioext_data, (set_cap_max+set_cap_mid)/2 );
				set_cap_min = set_cap_mid;
				set_cap_mid = (set_cap_max+set_cap_mid)/2;
				set_flg_mid = 1;
				core921x_set_bioinn_addcap(psample_info,set_cap_mid);
			}
			else if( last_inn_bio_mid==psample_info->extra_result.bioext_data ) /* 完全相等，直接结束 */
			{
				VCARE_DBG_LOG("(mid=bioext)now set cap[%d,%d,%d],now_bio_val[%d](%d) ->set[%d]", set_cap_min,set_cap_mid, set_cap_max,
				last_inn_bio_mid, psample_info->extra_result.bioext_data, set_cap_mid);
				finished_set=set_cap_mid;
				finished_mark=1;
			}
		}
		if( finished_mark ) /* 查找结束处理 */
		{
			drv_info_handle->optimal_cap = finished_set;
			drv_info_handle->optimal_bio_gap = last_inn_bio_mid - psample_info->extra_result.bioext_data;
			drv_info_handle->optimal_bio_temp= psample_info->extra_result.temp0_data; /* inn_temp */
			/* set optimal_cap */
			core921x_set_bioinn_addcap(psample_info,drv_info_handle->optimal_cap);
			VCARE_DBG_LOG("optimal_cap=%d, optimal_bio_gap=%d", drv_info_handle->optimal_cap, drv_info_handle->optimal_bio_gap );
			/* save flash_ok */
			drv_infomation_param_save();
		}
	}
	return -1;
}

static void drv_calibration_entry_fast_irq( void )
{
	core921x_set_interrupt_config( VC921x_EN_EVT_FREQ2|VC921x_EN_EVT_FIFO | VC921x_EN_EVT_OVLD | VC921x_EN_EVT_PPG );
}
static void drv_calibration_exit_fast_irq( void )
{
	if( drv_info_handle->work_mode==WORK_MODE_FACTORY0 || drv_info_handle->work_mode==WORK_MODE_FACTORY1 )
	{
		core921x_set_interrupt_config( VC921x_EN_EVT_FREQ2 | VC921x_EN_EVT_FIFO | VC921x_EN_EVT_OVLD );
	}
	else
	{
		core921x_set_interrupt_config( VC921x_EN_EVT_FIFO | VC921x_EN_EVT_OVLD | VC921x_EN_EVT_PPG );
	}
}

static void drv_common_register_config( vc921x_drv_info *pdrv_info )
{
	sample_info_handle->ppg_div = pdrv_info->ppg_div;
	sample_info_handle->ps_div = pdrv_info->ps_div;
	sample_info_handle->fifo_div = pdrv_info->fifo_div;
	sample_info_handle->hold_div = pdrv_info->ps_div;
	sample_info_handle->drop_div = pdrv_info->drop_div;
#if (VC921x_CFG_DROP_REDUCE_FREQ==VC921x_FUNC_ENABLE && 0==VC921x_PS_WORK_FREQUENCY_CONFIG)
	if( WEAR_STA_DROP==wear_info_handle->wear_status )
	{
		sample_info_handle->ps_div= pdrv_info->drop_div;
		sample_info_handle->fifo_div=1;
	}
#endif
	sample_info_handle->fifo_enable = 1;
	sample_info_handle->adc_resolution = 16; /* adc位数设置=16,18,20,22,注意初版0808mp的22bitADC不可用 */
	sample_info_handle->fifo_format = ( sample_info_handle->adc_resolution>=18 )?1:0;
	core921x_set_common_config(sample_info_handle->fifo_enable, sample_info_handle->fifo_format, sample_info_handle->adc_resolution,
								VC921x_CFG_PPG_CHANNL_SELECT, VC921x_CFG_PPG_CHANNL_SELECT, VC921x_CFG_PPG_CHANNL_SELECT);
	/* set frequency and enable IRQ */
	core921x_set_sample_frequency(sample_info_handle->ppg_div, sample_info_handle->ps_div, sample_info_handle->fifo_div);
	core921x_set_interrupt_config( VC921x_EN_EVT_FIFO | VC921x_EN_EVT_OVLD | VC921x_EN_EVT_PPG );
	/* ps2 */
	VC921x_PS_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[2] /*slot2_ps*/, VC921x_IN_STORE /*storefifo*/, VC921x_WEAR_PARAM_PS_CURRENT /*current*/, VC921x_WEAR_PARAM_PS_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config( VC921x_PPG_SLOT_2, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_WEAR_PARAM_PS_GAIN/*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* bio */
#if (VC921x_FUNC_ENABLE == VC921x_CFG_WEAR_BIO_EN)
	VC921x_BIO_SLOT_PARAM_CONFIG(sample_info_handle->extra_result, VC921x_CFG_ENABLE /*bio_innenable*/, VC921x_CFG_ENABLE /*bio_extenable*/, VC921x_BIO_INFIFO_PPG_SUM /*biofifo_mode*/);
	core921x_set_bioslot_config(sample_info_handle, drv_info_handle->optimal_cap);
#endif
	/* inn-slot0,用于修正活体问题偏差及检验IC异常状态 */
	VC921x_TMP_SLOT_PARAM_CONFIG(sample_info_handle->extra_result, VC921x_CFG_ENABLE /*tmpslot0_enable*/, VC921x_CFG_ENABLE /*tmpslot1_enable*/, 6 /*tmp_setcur*/);
	core921x_set_temperature_config(sample_info_handle);
}

static int drv_heartrate_mode_init(void)
{
	unsigned char hr_over_sample_config=0;
	unsigned char hr_ppg_resistance=VC921x_PPG_RESISTANCE;
	unsigned char hr_ppg_current=VC921x_PPG_CURT;
	VC921x_SAMPLE_TIM sample_time_config = VC921x_SAMPLE_TIM_100US;
	if( WORK_MODE_HR==sel_mode_ops->mode )
	{
		hr_over_sample_config  = 0;
		sample_info_handle->adc_resolution = 16; /* adc位数设置=16,18,20 */
		if( drv_info_handle->hr_algo_mode != 0 ) /* 20240531.心率普通模式特殊配置，开启16倍过采，200us发光@algo.h */
		{
			hr_over_sample_config = VC921x_CFG_SPORT_HR_OVERSAMPLE;
			sample_time_config = VC921x_CFG_SPORT_HR_SAMPLETIME;
			hr_ppg_resistance = VC921x_PPG_SPORT_DFTRES;
			hr_ppg_current = VC921x_PPG_SPORT_MINCUR;
		}
		sample_info_handle->fifo_format = ( sample_info_handle->adc_resolution>=18 )?1:0;
		core921x_set_common_config(sample_info_handle->fifo_enable, sample_info_handle->fifo_format, sample_info_handle->adc_resolution,
								               VC921x_CFG_PPG_CHANNL_SELECT, VC921x_CFG_PPG_CHANNL_SELECT, VC921x_CFG_PPG_CHANNL_SELECT);
	}
	/* ppg1-green */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[0] /*slot0_ppg*/, hr_ppg_current /*current*/, hr_ppg_resistance /*resistance*/);
	core921x_sample_slotx_config( VC921x_PPG_SLOT_0, sample_info_handle, VC921x_PPG_TXCH_0, VC921x_PPG_GAIN /*rxgain*/, hr_over_sample_config /*oversample,2^N*/, sample_time_config);
	#if VC921x_PPGADJ_REAL_EN
	vcare_memset(sample_info_handle->slot_result[0].ppg_infomation, 0, sizeof(sample_info_handle->slot_result[0].ppg_infomation) );
	sample_info_handle->slot_result[0].ppg_infomation[0].flag = 1;
	sample_info_handle->slot_result[0].ppg_infomation[0].ppg_idx=0;
	sample_info_handle->slot_result[0].ppg_infomation[0].ppg_cur = hr_ppg_current;
	sample_info_handle->slot_result[0].ppg_infomation[0].ppg_res = hr_ppg_resistance;
	#endif
	return 0;
}

static int drv_spo2_mode_init(void)
{
	sample_info_handle->adc_resolution = 16; /* adc位数设置=16,18,20,22 */
	sample_info_handle->fifo_format = ( sample_info_handle->adc_resolution>=18 )?1:0;
	core921x_set_common_config(sample_info_handle->fifo_enable, sample_info_handle->fifo_format, sample_info_handle->adc_resolution,
								VC921x_CFG_PPG_CHANNL_SELECT, VC921x_CFG_PPG_CHANNL_SELECT, VC921x_CFG_PPG_CHANNL_SELECT);
	/* ppg0 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[0] /*slot0_ppg*/, VC921x_SPO2_IRS_CURT /*current*/, VC921x_SPO2_IRS_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_0, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_PPG_GAIN /*rxgain*/, 3 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* ppg1 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[1] /*slot0_ppg*/, VC921x_SPO2_RED_CURT /*current*/, VC921x_SPO2_RED_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_1, sample_info_handle, VC921x_PPG_TXCH_1, VC921x_PPG_GAIN /*rxgain*/, 3 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	#if VC921x_PPGADJ_REAL_EN
	vcare_memset(sample_info_handle->slot_result[0].ppg_infomation, 0, sizeof(sample_info_handle->slot_result[0].ppg_infomation) );
	sample_info_handle->slot_result[0].ppg_infomation[0].flag = 1;
	sample_info_handle->slot_result[0].ppg_infomation[0].ppg_idx=0;
	sample_info_handle->slot_result[0].ppg_infomation[0].ppg_cur = VC921x_SPO2_IRS_CURT;
	sample_info_handle->slot_result[0].ppg_infomation[0].ppg_res = VC921x_SPO2_IRS_RESISTANCE;
	vcare_memset(sample_info_handle->slot_result[1].ppg_infomation, 0, sizeof(sample_info_handle->slot_result[1].ppg_infomation) );
	sample_info_handle->slot_result[1].ppg_infomation[0].flag = 1;
	sample_info_handle->slot_result[1].ppg_infomation[0].ppg_idx=0;
	sample_info_handle->slot_result[1].ppg_infomation[0].ppg_cur = VC921x_SPO2_RED_CURT;
	sample_info_handle->slot_result[1].ppg_infomation[0].ppg_res = VC921x_SPO2_RED_RESISTANCE;
	#endif
	return 0;
}
static int drv_bloodpressure_mode_init(void)
{
	/* ppg0 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[0] /*slot0_ppg*/, VC921x_PPG_CURT /*current*/, VC921x_PPG_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_0, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_PPG_GAIN /*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	return 0;
}
static int drv_wear_mode_init(void)
{
	return 0;
}
static int drv_factory_green_ps_mode_init(void)
{
	/* ppg0 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[0] /*slot0_ppg*/, VC921x_FAT_GREEN_MAX_CURT /*current*/, VC921x_FAT_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_0, sample_info_handle, VC921x_PPG_TXCH_0, VC921x_FAT_GAIN /*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* ppg1 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[1] /*slot0_ppg*/, VC921x_FAT_RED_MAX_CURT /*current*/, VC921x_FAT_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_1, sample_info_handle, VC921x_PPG_TXCH_1, VC921x_FAT_GAIN /*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* ps2 */
	VC921x_PS_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[2] /*slot2_ps*/, VC921x_IN_STORE /*storefifo*/, VC921x_WEAR_PARAM_PS_CURRENT /*current*/, VC921x_WEAR_PARAM_PS_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_2, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_WEAR_PARAM_PS_GAIN/*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* bio/temp */
#if (VC921x_FUNC_ENABLE == VC921x_CFG_WEAR_BIO_EN)
	VC921x_BIO_SLOT_PARAM_CONFIG(sample_info_handle->extra_result, VC921x_CFG_ENABLE /*bio_innenable*/, VC921x_CFG_ENABLE /*bio_extenable*/, VC921x_BIO_INFIFO_PPG_SUM /*biofifo_mode*/ );
	core921x_set_bioslot_config(sample_info_handle, drv_info_handle->optimal_cap);
#endif
	/* += enable freq2ps irq */
	core921x_set_interrupt_config( VC921x_EN_EVT_FREQ2 | VC921x_EN_EVT_FIFO | VC921x_EN_EVT_OVLD );
	return 0;
}
static int drv_factory_ir_red_mode_init(void)
{
	/* ppg0 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[0] /*slot0_ppg*/, VC921x_FAT_IR_MAX_CURT /*current*/, VC921x_FAT_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_0, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_FAT_GAIN /*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* ppg1 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[1] /*slot0_ppg*/, VC921x_FAT_RED_MAX_CURT /*current*/, VC921x_FAT_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_1, sample_info_handle, VC921x_PPG_TXCH_1, VC921x_FAT_GAIN /*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* ps2 */
	VC921x_PS_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[2] /*slot2_ps*/, VC921x_IN_STORE /*storefifo*/, VC921x_WEAR_PARAM_PS_CURRENT /*current*/, VC921x_WEAR_PARAM_PS_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config(VC921x_PPG_SLOT_2, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_WEAR_PARAM_PS_GAIN/*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* bio/temp */
#if (VC921x_FUNC_ENABLE == VC921x_CFG_WEAR_BIO_EN)
	VC921x_BIO_SLOT_PARAM_CONFIG(sample_info_handle->extra_result, VC921x_CFG_ENABLE /*bio_innenable*/, VC921x_CFG_ENABLE /*bio_extenable*/, VC921x_BIO_INFIFO_PPG_SUM /*biofifo_mode*/ );
	core921x_set_bioslot_config(sample_info_handle, drv_info_handle->optimal_cap);
#endif
	VC921x_TMP_SLOT_PARAM_CONFIG(sample_info_handle->extra_result, VC921x_CFG_ENABLE /*tmpslot0_enable*/, VC921x_CFG_ENABLE /*tmpslot1_enable*/, 6 /*tmp_setcur*/);
	core921x_set_temperature_config(sample_info_handle);
	/* += enable freq2ps irq */
	core921x_set_interrupt_config( VC921x_EN_EVT_FREQ2 | VC921x_EN_EVT_FIFO | VC921x_EN_EVT_OVLD );
	return 0;
}
static int drv_temperature_mode_init(void)
{
	return 0;
}

static int drv_hrspo2_mode_init(void)
{
	drv_info_handle->ppg_convert_ps=1;
	/* ppg0 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[0] /*slot0_ppg*/, VC921x_PPG_CURT /*current*/, VC921x_PPG_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config( VC921x_PPG_SLOT_0, sample_info_handle, VC921x_PPG_TXCH_0, VC921x_PPG_GAIN /*rxgain*/, 0 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* ppg1 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[1] /*slot0_ppg*/, VC921x_SPO2_RED_CURT /*current*/, VC921x_SPO2_RED_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config( VC921x_PPG_SLOT_1, sample_info_handle, VC921x_PPG_TXCH_1, VC921x_PPG_GAIN /*rxgain*/, 3 /*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	/* ppg-ps2 */
	VC921x_PPG_SLOT_PARAM_CONFIG(sample_info_handle->slot_result[2] /*slot2_ppg*/, VC921x_SPO2_IRS_CURT /*current*/, VC921x_SPO2_IRS_RESISTANCE /*resistance*/);
	core921x_sample_slotx_config( VC921x_PPG_SLOT_2, sample_info_handle, VC921x_PPG_TXCH_2, VC921x_PPG_GAIN /*rxgain*/, 3/*oversample,2^N*/, VC921x_SAMPLE_TIM_100US);
	return 0;
}

static void drv_work_init(vcare_ppg_device_t *pdev, int mode, unsigned short int ppg_div, unsigned char ps_div, unsigned char fifo_div, unsigned char drop_div, unsigned char algo_mode)
{
	if( VC921x_DEV_REV_ID==pdev->id1 && VC921x_FDY_VER_ID0==pdev->id2 )
	{
		sample_info_handle->ic_type_id = VC921x_DEV_REV_ID;
		sample_info_handle->ic_ficv_id = VC921x_FDY_VER_ID0;
	}
	else
	{
		VCARE_DBG_ERR("vc921x id error");
		return ;
	}
	/* set & init param */
	drv_info_handle->work_mode = mode;
	drv_info_handle->ppg_div = ppg_div;
	drv_info_handle->ps_div = ps_div;
	drv_info_handle->fifo_div = fifo_div;
	drv_info_handle->drop_div = drop_div;
	drv_info_handle->hr_algo_mode = algo_mode; /* 新增传入算法模式，配置不同心率配置 */
	drv_info_handle->ppg_convert_ps=0;
	drv_infomation_param_load();
	core921x_write_work_cmd(VC921x_RESET_SOFT_CMD);
	core921x_write_work_cmd(VC921x_STOP_WORK_CMD);
	core921x_write_work_cmd(VC921x_START_WORK_CMD);
	drv921x_nto_version = core921x_check_nto_version_init(); /* 初始化判断1120mpw和0127nto */
	core921x_write_work_cmd(VC921x_RESET_SOFT_CMD);
	core921x_write_work_cmd(VC921x_STOP_WORK_CMD);
	/* 公共配置初始化 */
	drv_common_register_config( drv_info_handle );
	/* 模式配置初始化 */
	if (sel_mode_ops)
	{
		if (sel_mode_ops->mode_init) sel_mode_ops->mode_init();
	}
	else
	{
		return;
	}
	/* 驱动参数初始化*/
	drv_infomation_param_init(pdev);
	/* 血样模式配置不同的阈值 */
	core921x_set_threshold_config(drv_info_handle->ppg_max_thval, drv_info_handle->ppg_min_thval);
#if 1
	unsigned char config_debug_reg1[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg2[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg3[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg4[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	int reg_size = 8;
	unsigned char debug_index = 0;
	vc921x_read_register( 0x40, config_debug_reg1, reg_size );
	vc921x_read_register( 0x48, config_debug_reg2, reg_size );
	vc921x_read_register( 0x50, config_debug_reg3, reg_size );
	vc921x_read_register( 0x48, config_debug_reg4, reg_size );
	VCARE_DBG_LOG("[0x40]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg1[0 + debug_index], config_debug_reg1[1 + debug_index], config_debug_reg1[2 + debug_index], config_debug_reg1[3 + debug_index],
				  config_debug_reg1[4 + debug_index], config_debug_reg1[5 + debug_index], config_debug_reg1[6 + debug_index], config_debug_reg1[7 + debug_index]);
	debug_index += 0;
	VCARE_DBG_LOG("[0x48]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg2[0 + debug_index], config_debug_reg2[1 + debug_index], config_debug_reg2[2 + debug_index], config_debug_reg2[3 + debug_index],
				  config_debug_reg2[4 + debug_index], config_debug_reg2[5 + debug_index], config_debug_reg2[6 + debug_index], config_debug_reg2[7 + debug_index]);
	debug_index += 0;
	VCARE_DBG_LOG("[0x50]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg3[0 + debug_index], config_debug_reg3[1 + debug_index], config_debug_reg3[2 + debug_index], config_debug_reg3[3 + debug_index],
				  config_debug_reg3[4 + debug_index], config_debug_reg3[5 + debug_index], config_debug_reg3[6 + debug_index], config_debug_reg3[7 + debug_index]);
	debug_index += 0;
	VCARE_DBG_LOG("[0x58]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg4[0 + debug_index], config_debug_reg4[1 + debug_index], config_debug_reg4[2 + debug_index], config_debug_reg4[3 + debug_index],
				  config_debug_reg4[4 + debug_index], config_debug_reg4[5 + debug_index], config_debug_reg4[6 + debug_index], config_debug_reg4[7 + debug_index]);
#endif
	core921x_write_work_cmd(VC921x_START_WORK_CMD);
}

/********************************************************************************************************
 *佩戴检测部分代码
 ********************************************************************************************************/
#if (VC921x_CFG_WEAR_BIO_OLD_EN==VC921x_FUNC_ENABLE)
static int drv_calc_biology_sense( vc921x_wear_info *pwear_info, vc921x_sample_info_t *presult, unsigned short int bioinn_data, unsigned short int bioext_data, unsigned short int ps_data )
{
	static unsigned int calc_ps = 0;
	static int calc_bio_ext=0;
	int ret = 0;
	/* bio ps 有效判断 */
	if( bioext_data && ps_data )
	{
		calc_bio_ext = bioext_data;
		calc_ps = ps_data;
	}
	ret = f_BIOdetect(calc_bio_ext, calc_ps, VC921x_WEAR_PARAM_PSTH);
	VCARE_DBG_LOG("__f_TPedge(%d,%d,%d)=%d =>[%d]", calc_bio_ext, calc_ps, VC921x_WEAR_PARAM_PSTH, ret, pwear_info->bio_wear_result);
	if ( VC921x_BIO_STA_HOLD == ret)
	{
		pwear_info->bio_wear_result = VC921x_BIO_STA_HOLD;
		pwear_info->algo_wear_status = WEAR_STA_HOLD; /* bio重新佩戴重置心率算法佩戴状态 */
	}
	else if ( VC921x_BIO_STA_DROP == ret)
	{
		pwear_info->bio_wear_result = VC921x_BIO_STA_DROP;
	}
	return pwear_info->bio_wear_result;
}
#else
static int drv_calc_biology_sense_absolute(vc921x_wear_info *pwear_info, vc921x_sample_info_t *presult, unsigned short int bioinn_data, unsigned short int bioext_data, unsigned short int ps_data)
{
	unsigned short int bio_refence_base = 0;
	unsigned char bio_ps_decline = 0; /* 1-单次下降满足，2-连续下降满足 */
	if (presult->extra_result.bioinn_enwork == 0 && presult->extra_result.bioext_enwork ==0 )
	{
		return VC921x_BIO_STA_NONE;
	}
	if( !drv_info_handle->optimal_bio_valid )
	{
		return VC921x_BIO_STA_NONE;
	}
	/* ps 有效判断 */
	if (ps_data)
	{
		/* 单次下降达到阈值 */
		if (pwear_info->last_ps_data[0] > ps_data && (pwear_info->last_ps_data[0] - ps_data) >= VC921x_WEAR_PARAM_PS_DELTA)
		{
			bio_ps_decline = 1;
		}
		/*连续两次供下降达到了阈值的1.5倍,避免刚好遇到两次采样缓慢下降的情况*/
		if ((pwear_info->last_ps_data[1] > pwear_info->last_ps_data[0]) && (pwear_info->last_ps_data[0] > ps_data) && (pwear_info->last_ps_data[1] - ps_data) >= (VC921x_WEAR_PARAM_PS_DELTA * 15 / 10))
		{
			bio_ps_decline = 2;
		}
		/* buffer move */
		pwear_info->last_ps_data[1] = pwear_info->last_ps_data[0];
		pwear_info->last_ps_data[0] = ps_data;
	}
	/* bio 有效判断 */
	if (bioinn_data && bioext_data)
	{
		int real_bio_gap = drv_info_handle->optimal_bio_gap+(drv_info_handle->optimal_bio_temp-presult->extra_result.temp0_data)/36.0f*1.735f;
		VCARE_DBG_LOG("calc_temp=%f", (drv_info_handle->optimal_bio_temp-presult->extra_result.temp0_data)/36.0f*1.735f );
		bio_refence_base = bioinn_data - real_bio_gap;
		VCARE_DBG_LOG("bio_gap=%d(real=%d), bio_base=%d, bio_ext=%d, abs_gap(%d?[%d,%d])",
					  drv_info_handle->optimal_bio_gap, real_bio_gap, bio_refence_base,
					  bioext_data, VC_ABS(bioext_data, bio_refence_base), VC921x_WEAR_PARAM_BIO_ABS_DROP, VC921x_WEAR_PARAM_BIO_ABS_HOLD);
		presult->extra_result.bioabs_calc = VC_ABS(bioext_data, bio_refence_base);
		if (VC_ABS(bioext_data, bio_refence_base) >= VC921x_WEAR_PARAM_BIO_ABS_HOLD)
		{
			pwear_info->bio_wear_result = VC921x_BIO_STA_HOLD;
			pwear_info->algo_wear_status = WEAR_STA_HOLD; /* bio重新佩戴重置心率算法佩戴状态 */
		}
		else if ((VC_ABS(bioext_data, bio_refence_base) <= VC921x_WEAR_PARAM_BIO_ABS_DROP) && bio_ps_decline)
		{
			pwear_info->bio_wear_result = VC921x_BIO_STA_DROP;
		}
	}
	return pwear_info->bio_wear_result;
}
#endif

static vc921x_wear_change drv_wear_status_identify(vc921x_wear_info *pwear_info, vc921x_sample_info_t *presult)
{
	vc921x_wear_change ret_change = VC921x_WEAR_NO_CHANGE;
	int ret_bio_algo = VC921x_BIO_STA_NONE;
	/* 根据是否存入fifo对参数进行取值 和 采样次数进行判断 */
	unsigned char data_index = 0;
	unsigned char sample_num = 1;
	unsigned int ps = 0;
	unsigned short int env = 0;
	unsigned short int bioinn = 0;
	unsigned short int bioext = 0;
	unsigned int calc_psthh=VC921x_WEAR_PARAM_PSTH;
	
	if (presult->slot_result[2].slot_storefifo == 1)
	{
		sample_num = presult->slot_result[2].ppg_num;
	}
	if( drv_info_handle->ppg_convert_ps )
	{
		sample_num=1;
	}
	for (data_index = 0; data_index < sample_num; data_index++)
	{
		if (presult->slot_result[2].slot_storefifo == 1)
		{
			ps = VC921x_GET_SLOT_PS_DATA(presult, data_index );
		}
		else
		{
			ps = presult->slot_result[2].u.ps_data << 8;
		}
		if (presult->extra_result.biofifo_mode == VC921x_BIO_NOFIFO_PS_SGL)
		{
			bioinn = presult->extra_result.bioinn_data;
			bioext = presult->extra_result.bioext_data;
		}
		else
		{
			bioinn = presult->extra_result.bioinn_buffer[data_index];
			bioext = presult->extra_result.bioext_buffer[data_index];
		}
		env = presult->slot_result[2].env_data;
#if (VC921x_FUNC_DISABLE == VC921x_CFG_WEAR_BIO_EN)
		ret_bio_algo = VC921x_BIO_STA_NONE;
#else
		if( drv_info_handle->ppg_convert_ps )
		{
			ret_bio_algo = VC921x_BIO_STA_NONE;
		}
		else
		{
			#if (VC921x_CFG_WEAR_BIO_OLD_EN==VC921x_FUNC_ENABLE)
			ret_bio_algo = drv_calc_biology_sense( pwear_info, presult, bioinn, bioext, ps );
			#else
			ret_bio_algo = drv_calc_biology_sense_absolute(pwear_info, presult, bioinn, bioext, ps);
			#endif
		}
#endif
		VCARE_DBG_LOG("status[%d] ps=%d,env=%d,bio_inn ext=(%d,%d)>bioret=%d", pwear_info->wear_status, ps, env, bioinn, bioext, ret_bio_algo);
		VCARE_DBG_LOG("extern heart_algo_ret=%d,gsnesor_axis_ret=%d", pwear_info->algo_wear_status, pwear_info->acce_wear_status);
#if (VC921x_FUNC_DISABLE == VC921x_CFG_WEAR_ALG_EN)
		pwear_info->algo_wear_status = WEAR_STA_HOLD;
#endif
#if (VC921x_FUNC_DISABLE == VC921x_CFG_WEAR_ACC_EN)
		pwear_info->acce_wear_status = WEAR_STA_HOLD;
#endif
		if( drv_info_handle->ppg_convert_ps )
		{
			calc_psthh=vc921x_calc_ps_reflect_thh( presult->slot_result[2].slot_current, presult->slot_result[2].slot_resistance, presult->adc_resolution );
			VCARE_DBG_LOG("PS,fix(%d-%d),dyn(%d-%d)", ps, VC921x_WEAR_PARAM_PSTH, \
			VC921x_GET_SLOT_SAMPLE_DATA(presult, 2, presult->slot_result[2].ppg_num-1 ) ,calc_psthh );
			ps=VC921x_GET_SLOT_SAMPLE_DATA(presult, 2, presult->slot_result[2].ppg_num-1 );
		}
		switch (pwear_info->wear_status)
		{
		case WEAR_STA_DROP:
			if ((ps >= calc_psthh) && (env <= VC921x_WEAR_PARAM_ENVMIN) && (VC921x_BIO_STA_NONE == ret_bio_algo || VC921x_BIO_STA_HOLD == ret_bio_algo) &&
				(WEAR_STA_HOLD == pwear_info->algo_wear_status) && (WEAR_STA_HOLD == pwear_info->acce_wear_status))
			{
				VCARE_DBG_LOG("drop->hold_cnt=%d", pwear_info->hold_cnt);
				if (--pwear_info->hold_cnt <= 0)
				{
					pwear_info->hold_cnt = VC921x_CFG_WEAR_HOLD_CNT;
					pwear_info->drop_cnt = VC921x_CFG_WEAR_DROP_CNT;
					pwear_info->wear_status = WEAR_STA_HOLD;
					ret_change = VC921x_DROP_TO_HOLD;
					goto CHANGE_RETURN;
				}
			}
			else
			{
				pwear_info->hold_cnt = VC921x_CFG_WEAR_HOLD_CNT;
			}
			break;
		case WEAR_STA_HOLD:
			if ((ps < calc_psthh) || (env > VC921x_WEAR_PARAM_ENVMAX) || (VC921x_BIO_STA_DROP == ret_bio_algo) || (WEAR_STA_DROP == pwear_info->algo_wear_status))
			{
				if ((WEAR_STA_DROP == pwear_info->algo_wear_status) || (VC921x_BIO_STA_DROP == ret_bio_algo))
				{
					pwear_info->drop_cnt = 1;
				}
				VCARE_DBG_LOG("hold->drop_cnt=%d", pwear_info->drop_cnt);
				if (--pwear_info->drop_cnt <= 0)
				{
					pwear_info->hold_cnt = VC921x_CFG_WEAR_HOLD_CNT;
					pwear_info->drop_cnt = VC921x_CFG_WEAR_DROP_CNT;
					pwear_info->wear_status = WEAR_STA_DROP;
					ret_change = VC921x_HOLD_TO_DROP;
					goto CHANGE_RETURN;
				}
			}
			else
			{
				pwear_info->drop_cnt = VC921x_CFG_WEAR_DROP_CNT;
			}
			break;
		default:
			break;
		}
	}
CHANGE_RETURN:
	return ret_change;
}

static int drv_read_wear_sample_data(vc921x_sample_info_t *pwear_result_info)
{
	drv_read_sample_param(pwear_result_info);
	drv_read_fifo_data(pwear_result_info);
	if( !clk_info_handle->clk_calc_status )
	{
		pwear_result_info->slot_result[0].ppg_num=0;/* clear ppg_data number, the clock_frequency wait calibration */
		pwear_result_info->slot_result[1].ppg_num=0;
	}
	return 0;
}

static wear_status drv_get_wear_status(vcare_ppg_device_t *pdev)
{
	#define VC9213_SKIP_STARTUP_BIO (1)
	wear_status calc_status = wear_info_handle->last_status;
	vc921x_wear_change wear_change = VC921x_WEAR_NO_CHANGE;
	vc921x_sample_info_t *result_info_ptr = pdev->result;
#if VC9213_SKIP_STARTUP_BIO
	static unsigned char skip_counter = 0;
#endif
#if (VC921x_CFG_WEAR_DETECTION == VC921x_FUNC_DISABLE)
	return WEAR_STA_HOLD;
#endif
	/* 数据读取及处理 */
	drv_read_event_status(drv_info_handle);
	drv_read_wear_sample_data(result_info_ptr);
	/* 时钟校准未完成，不对佩戴检测进行判断，并且跳过2次，避免BIO不稳定 */
	if( 1 != clk_info_handle->clk_calc_status ) 
	{
		return calc_status;
	}
#if VC9213_SKIP_STARTUP_BIO
	if( skip_counter++<2 )
	{
		return calc_status;
	}
#endif
	VCARE_DBG_LOG("fifo_read_data_valid=%d", drv_info_handle->fifo_read_data_valid);
	if ( drv_info_handle->fifo_read_data_valid )
	{
		wear_change = drv_wear_status_identify(wear_info_handle, result_info_ptr);
		if (VC921x_DROP_TO_HOLD == wear_change)
		{
			calc_status = WEAR_STA_HOLD;
			wear_info_handle->wear_status = calc_status;
			wear_info_handle->last_status = calc_status;
			pdev->wear = calc_status;
			drv_calibration_clk_clear();
			drv_work_init(pdev, drv_info_handle->work_mode, drv_info_handle->ppg_div, drv_info_handle->ps_div, drv_info_handle->fifo_div, drv_info_handle->drop_div, drv_info_handle->hr_algo_mode );
		}
		else if (VC921x_HOLD_TO_DROP == wear_change)
		{
			calc_status = WEAR_STA_DROP;
			wear_info_handle->wear_status = calc_status;
			wear_info_handle->last_status = calc_status;
			pdev->wear = calc_status;
			/* 必须重新初始化，重置windex,否则摘下的瞬间，会出现windex错误偏移，导致数据解析出错 */
			drv_work_init(pdev, drv_info_handle->work_mode, drv_info_handle->ppg_div, drv_info_handle->ps_div, drv_info_handle->fifo_div, drv_info_handle->drop_div, drv_info_handle->hr_algo_mode);
			result_info_ptr->wear_drop_flag = 1; /* 用于发送摘下时原始数据标志 */
		}
	}
	return calc_status;
}

/********************************************************************************************************
 * 自动化调整部分代码
 ********************************************************************************************************/
static int drv_adjust_overload_max_current(vc921x_sample_info_t *psample_result_info, unsigned char overload, int event)
{
	int ret = 0;
	unsigned char slot_i = 0;
	vc921x_adjust_info *padjust_info = NULL;
	unsigned char ovload_mark[3] = {overload & VC921x_STATUS_CH0_OVERLOAD, overload & VC921x_STATUS_CH1_OVERLOAD, overload & VC921x_STATUS_CH2_OVERLOAD};
	for (slot_i = 0; slot_i < 3; slot_i++)
	{
		padjust_info = adjust_info_handle[slot_i];
		if (ovload_mark[slot_i])
		{
			VCARE_DBG_LOG("ovload_mark[%d] now_cur=%d", slot_i, padjust_info->current);
			if (padjust_info->current != 0)
			{
				padjust_info->current--;
				padjust_info->max_current = padjust_info->current;
				/* 出现过ovld,直接一步到位切到最小，避免重复ovload */
				if( padjust_info->const_max_current && padjust_info->const_max_current<=padjust_info->max_current )
				{
					padjust_info->max_current = padjust_info->const_max_current;
				}
				else
				{
					padjust_info->const_max_current = padjust_info->max_current;
				}
				/* set adjust mark & adjust param */
				#if VC921x_PPGADJ_REAL_EN	
				if( 0==core921x_set_ppgslot_current((VC921x_PPG_SLOT_I)slot_i, padjust_info->current) )
				{
					sample_info_handle->slot_result[slot_i].slot_current = padjust_info->current;
				}
				core921x_fifo_ppginfo_seek(sample_info_handle, slot_i, drv_info_handle->read_fifo_address, drv_info_handle->write_fifo_address_rel);
				#else
				core921x_set_ppgslot_current((VC921x_PPG_SLOT_I)slot_i, padjust_info->current);
				#endif
			}
			else
			{
				ret = -1;
			}
		}
	}
	return ret;
}
static int drv_adjust_slot_current_res(vc921x_adjust_info *padjust_info, unsigned char slot_index, unsigned char thh_res_level, unsigned char thh_current)
{
	unsigned char allow_oversample = 0;
	unsigned char old_res_level = padjust_info->res_level;
	unsigned char old_current = padjust_info->current;
	unsigned short int old_current_step = padjust_info->adj_param.current_step;
	VCARE_DBG_LOG("ADF_SLOT[%d]-dir(%d)-R_I thh[%d,%d] R_I now(%d,%d)", slot_index, padjust_info->adj_param.direction, thh_res_level, thh_current, old_res_level, old_current);
	if (padjust_info->current == thh_current || padjust_info->fix_spo2_cur )
	{
		if (padjust_info->res_level == thh_res_level)
		{
			VCARE_DBG_ERR("RESLVL-OFFSET-LOW IS MAX/MIN--[%d]>=[%d]", old_res_level, thh_res_level);
			return -1;
		}
		else
		{
			if (padjust_info->adj_param.direction == VC921x_ADJUST_DIR_UP)
			{
				padjust_info->res_level = (old_res_level >= thh_res_level) ? (thh_res_level) : (old_res_level + 1);
			}
			else
			{
				padjust_info->res_level = (old_res_level <= thh_res_level) ? (thh_res_level) : (old_res_level - 1);
			}
			/* 血氧通道固定电流后，不启用下面的补丁，否则会调整异常，20250805 */
			if( 0==padjust_info->fix_spo2_cur )
			{
				/* 20241030.电阻降到默认+4以下时，限制最大电流到约0x65,下调故当前电流置为最小 */
				if( drv_info_handle->work_mode!=WORK_MODE_FACTORY0 && drv_info_handle->work_mode!=WORK_MODE_FACTORY1 && padjust_info->res_level < VC921x_PPG_RESISTANCE+4 )
				{
					padjust_info->max_current = 0x65;
					padjust_info->current = (padjust_info->adj_param.direction == VC921x_ADJUST_DIR_UP)? padjust_info->max_current: padjust_info->const_min_current;
				}
				else if( drv_info_handle->work_mode!=WORK_MODE_FACTORY0 && drv_info_handle->work_mode!=WORK_MODE_FACTORY1 && padjust_info->res_level >= VC921x_PPG_RESISTANCE+4 )
				{
					padjust_info->max_current = padjust_info->const_max_current;
					padjust_info->current = (padjust_info->adj_param.direction == VC921x_ADJUST_DIR_UP)? padjust_info->max_current: padjust_info->const_min_current;
				}
			}
		}
	}
	else
	{
		/* calc step */
		if (padjust_info->adj_param.direction_last == VC921x_ADJUST_DIR_NONE)
		{
			old_current_step *= 16;
		}
		else if (padjust_info->adj_param.direction_last == padjust_info->adj_param.direction)
		{
			old_current_step = (old_current_step == 1 || old_current_step == 2) ? ((old_current_step + 1) * 16) : (old_current_step * VC921x_ADJ_I_INCREASE); /* 同向加大步长，但是在1和2的时候，1.4倍无法使整型增长,就直接+1 */
		}
		else
		{
			old_current_step = old_current_step * VC921x_ADJ_I_DECREASE;
		}
		padjust_info->adj_param.current_step = old_current_step >> 4;
		padjust_info->adj_param.current_step = (padjust_info->adj_param.current_step <= VC921x_ADJ_I_STEP_MIN) ? VC921x_ADJ_I_STEP_MIN : padjust_info->adj_param.current_step;
		padjust_info->adj_param.current_step = (padjust_info->adj_param.current_step >= VC921x_ADJ_I_STEP_MAX) ? VC921x_ADJ_I_STEP_MAX : padjust_info->adj_param.current_step;
		/* adjust current */
		if (VC921x_ADJUST_DIR_UP == padjust_info->adj_param.direction)
		{
			padjust_info->current = ((old_current + padjust_info->adj_param.current_step) > thh_current) ? thh_current : (old_current + padjust_info->adj_param.current_step);
		}
		else if (VC921x_ADJUST_DIR_DOWN == padjust_info->adj_param.direction)
		{
			padjust_info->current = (old_current < padjust_info->adj_param.current_step) ? thh_current : old_current - padjust_info->adj_param.current_step;
			padjust_info->current = ( padjust_info->current < thh_current )? thh_current : padjust_info->current;
		}
		padjust_info->adj_param.direction_last = padjust_info->adj_param.direction;
	}
	VCARE_DBG_LOG("index=%d,res_level=%d,current=%d,step=%d", slot_index, padjust_info->res_level, padjust_info->current, padjust_info->adj_param.current_step);
	if (WORK_MODE_HR == drv_info_handle->work_mode) /* 暂定得是只有心率模式下支持修改过采配置 */
	{
		allow_oversample = 0;
	}
	#if VC921x_PPGADJ_REAL_EN	
	if( 0==core921x_set_ppgslot_resistance((VC921x_PPG_SLOT_I)slot_index, padjust_info->res_level, allow_oversample ) )
	{
		sample_info_handle->slot_result[slot_index].slot_resistance = padjust_info->res_level;
	}
	if( 0==core921x_set_ppgslot_current((VC921x_PPG_SLOT_I)slot_index, padjust_info->current) )
	{
		sample_info_handle->slot_result[slot_index].slot_current = padjust_info->current;
	}
	core921x_fifo_ppginfo_seek(sample_info_handle, slot_index, drv_info_handle->read_fifo_address, drv_info_handle->write_fifo_address_rel);
	#else
	core921x_set_ppgslot_resistance((VC921x_PPG_SLOT_I)slot_index, padjust_info->res_level, allow_oversample );
	core921x_set_ppgslot_current((VC921x_PPG_SLOT_I)slot_index, padjust_info->current);
	#endif
	return 0;
}

static int drv_adjust_slot_ppg_overflow(vc921x_sample_info_t *psample_result_info, int event)
{
	unsigned char slot_i = 0;
	unsigned int over_ppgdata = 0;
	vc921x_adjust_info *padjust_info = NULL;
	vc921x_sample_slot_t *pslot_ret = NULL;
	for (slot_i = 0; slot_i < 3; slot_i++)
	{
		padjust_info = adjust_info_handle[slot_i];
		pslot_ret = &psample_result_info->slot_result[slot_i];
		over_ppgdata = pslot_ret->u.pre_data;
		if (1 == pslot_ret->slot_enwork)
		{
			VCARE_DBG_LOG("ppg_overflow(%d)=4bit[%d]", over_ppgdata, VC921x_PPG_CONV_BIT4(over_ppgdata) );
			if (VC921x_PPG_CONV_BIT4(over_ppgdata) > drv_info_handle->ppg_max_thval)
			{
				padjust_info->adj_param.direction = VC921x_ADJUST_DIR_DOWN;
				drv_adjust_slot_current_res(padjust_info, slot_i, padjust_info->const_min_res_level, padjust_info->const_min_current);
			}
			else if (VC921x_PPG_CONV_BIT4(over_ppgdata) < drv_info_handle->ppg_min_thval)
			{
				padjust_info->adj_param.direction = VC921x_ADJUST_DIR_UP;
				drv_adjust_slot_current_res(padjust_info, slot_i, padjust_info->const_max_res_level, padjust_info->max_current);
			}
			else
			{
				padjust_info->adj_param.direction = VC921x_ADJUST_DIR_NONE;
				padjust_info->adj_param.direction_last = VC921x_ADJUST_DIR_NONE;
				VCARE_DBG_LOG("slot[%d] in the range,clear slot adjustment direction", slot_i);
			}
		}
	}
	return 0;
}

static int drv_auto_adjust_slot_config(int event, unsigned char ov_status)
{
	if( wear_info_handle->wear_status==WEAR_STA_DROP )
	{
		return -1;
	}
	if ((event&VC921x_EVENT_INTOVLOAD)||VC921x_CFG_IRQ_BY_TIMER_EN)
	{
		drv_adjust_overload_max_current(sample_info_handle, ov_status, event);
	}
	if((event&VC921x_EVENT_INTPPG_STA)||VC921x_CFG_IRQ_BY_TIMER_EN)
	{
		drv_adjust_slot_ppg_overflow(sample_info_handle, event);
	}
	else
	{
		/* clear adjust_param */
		adjust_info_handle[0]->adj_param.direction = VC921x_ADJUST_DIR_NONE;
		adjust_info_handle[0]->adj_param.direction_last = VC921x_ADJUST_DIR_NONE;
		adjust_info_handle[1]->adj_param.direction = VC921x_ADJUST_DIR_NONE;
		adjust_info_handle[1]->adj_param.direction_last = VC921x_ADJUST_DIR_NONE;
		adjust_info_handle[2]->adj_param.direction = VC921x_ADJUST_DIR_NONE;
		adjust_info_handle[2]->adj_param.direction_last = VC921x_ADJUST_DIR_NONE;
	}
	return 0;
}

/********************************************************************************************************
 * 时钟校准部分
 *******************************************************************************************************/
static int drv_calibration_oscclk_frequency(vc921x_clk_info *pclk_info)
{
	unsigned char count_vaild = 1;
	unsigned char i = 0;
	unsigned int clock_tick[2] = {0};
	unsigned short int osc_tick[2] = {0};
	unsigned short osc_frequency[2];

	clock_tick[0] = vc921x_get_cputimer_tick();
	core921x_read_rcosc_tick(&osc_tick[0], &osc_tick[1]);
	clock_tick[1] = vc921x_get_cputimer_tick();
	if ((osc_tick[0] > osc_tick[1]) || (clock_tick[0] > clock_tick[1]))
	{
		pclk_info->count_index = 0;
		VCARE_DBG_ERR("osc/clk ticks is error\n");
		return 1;
	}
	pclk_info->osc_count[pclk_info->count_index * 2] = osc_tick[0];
	pclk_info->osc_count[pclk_info->count_index * 2 + 1] = osc_tick[1];
	pclk_info->clk_count[pclk_info->count_index * 2] = clock_tick[0];
	pclk_info->clk_count[pclk_info->count_index * 2 + 1] = clock_tick[1];
	pclk_info->count_index++;
	if (pclk_info->count_index >= 3)
	{
		pclk_info->count_index = 0;
		for (i = 0; i < 2; i++)
		{
			count_vaild = count_vaild && (VC_ABS(VC_ABS_MAX(pclk_info->clk_count[2 * i + 2], pclk_info->clk_count[2 * i], VC921x_CFG_MCU_TICK_MAX), VC_ABS_MAX(pclk_info->clk_count[2 * i + 3], pclk_info->clk_count[2 * i + 1], VC921x_CFG_MCU_TICK_MAX)) < VC921x_CFG_CLK_CALC_DEVIATION);
			count_vaild = count_vaild && (VC_ABS(VC_ABS_MAX(pclk_info->osc_count[2 * i + 2], pclk_info->osc_count[2 * i], 0xffff), VC_ABS_MAX(pclk_info->osc_count[2 * i + 3], pclk_info->osc_count[2 * i + 1], 0xffff)) < VC921x_CFG_CLK_CALC_DEVIATION);
			count_vaild = count_vaild && (!(pclk_info->clk_count[2 * i + 2] == pclk_info->clk_count[2 * i])); /* avoid divisor==0, diffCountIsOk set false */
			count_vaild = count_vaild && (!(pclk_info->osc_count[2 * i + 2] == pclk_info->osc_count[2 * i])); /* avoid divisor==0, diffCountIsOk set false */
		}
		if (count_vaild)
		{
			for (i = 0; i < 2; i++)
			{
				osc_frequency[i] = VC_ABS_MAX((unsigned int)pclk_info->osc_count[2 * i + 2], pclk_info->osc_count[2 * i], 0xffff) * VC921x_CFG_MCU_TICK_FREQUENCY / VC_ABS_MAX((unsigned int)pclk_info->clk_count[2 * i + 2], pclk_info->clk_count[2 * i], VC921x_CFG_MCU_TICK_MAX);
				VCARE_DBG_LOG("f20kOsc[20K_%d]=(%d)", i, osc_frequency[i]);
			}
			if (VC_ABS(osc_frequency[0], osc_frequency[1]) <= 20)
			{
				pclk_info->rcosc_frequency = (osc_frequency[0] + osc_frequency[1]) / 2;
				pclk_info->clk_calc_freq_status = 1;
			}
			return 0;
		}
	}
	return 2;
}

static int drv_auto_calibration_oscclk(vc921x_clk_info *pclk_info)
{
	/* calibration the osc frequency by method of bisection */
	if (pclk_info->clk_calc_freq_status && pclk_info->rcosc_frequency)
	{
		pclk_info->clk_calc_freq_status = 0;
		if (pclk_info->rcosc_frequency >= VC921x_FREQUENCY_MAX)
		{
			if( drv921x_nto_version )
			{
				rcosc_min = (rcosc_mid <= 0xfe) ? rcosc_mid + 1 : 0xff;
			}
			else
			{
				rcosc_min = (rcosc_mid <= 0x7e) ? rcosc_mid + 1 : 0x7f;
			}
		}
		else if (pclk_info->rcosc_frequency <= VC921x_FREQUENCY_MIN)
		{
			rcosc_max = (rcosc_mid >= 1) ? (rcosc_mid - 1) : 0;
		}
		else
		{
			pclk_info->clk_calc_status = 1; /* calibration finished mark */
			pclk_info->osc_gap_cnt = 0;
			rcosc_max = rcosc_mid + 2; /* 修正成功后，扩张一个调整点的范围，以便温漂时调整余量 */
			rcosc_min = rcosc_mid - 2;
		}
		rcosc_mid = (rcosc_max + rcosc_min) / 2;
		VCARE_DBG_LOG("min,max[%d,%d]~min(%d)", rcosc_min, rcosc_max, rcosc_mid);
		core921x_set_rcosc_frequency(rcosc_mid);
		pclk_info->rcosc_calibration = rcosc_mid;
		/* 如果发生温漂，修改收缩的上下限，进行缓慢修正时钟 */
		if ((pclk_info->rcosc_frequency <= VC921x_FREQUENCY_MIN) && VC_ABS(rcosc_max, rcosc_min) <= 2)
		{
			rcosc_min -= 2;
			VCARE_DBG_LOG("!!!temp->min,max[%d,%d]~min(%d)", rcosc_min, rcosc_max, rcosc_mid);
		}
		if ((pclk_info->rcosc_frequency >= VC921x_FREQUENCY_MAX) && VC_ABS(rcosc_max, rcosc_min) <= 2)
		{
			rcosc_max += 2;
			VCARE_DBG_LOG("!!!temp->min,max[%d,%d]~min(%d)", rcosc_min, rcosc_max, rcosc_mid);
		}
	}
	return 0;
}

static int drv_calibration_oscclk_config(vcare_ppg_device_t *pdev)
{
	vc921x_clk_info *pclk_info = clk_info_handle;
#if 1
	if (pclk_info->clk_calc_status)
#else
	if (pclk_info->clk_calc_status && pclk_info->osc_gap_cnt <= VC921x_CFG_CLK_CALC_GAPTIME)
#endif
	{
		pclk_info->osc_gap_cnt++;
		return 0;
	}
	/* calibration clk running, enter fast irq config */
	drv_calibration_entry_fast_irq(  );
	drv_calibration_oscclk_frequency(pclk_info);
	drv_auto_calibration_oscclk(pclk_info);
	if( pclk_info->clk_calc_status ) /* calibration clk finished, exit fast irq config */
	{
		startup_inntemperature = sample_info_handle->extra_result.temp0_data;
		drv_calibration_exit_fast_irq(  );
	}
	return 1;
}
static void drv_calibration_clk_clear(void)
{
	static unsigned char is_first_run = 1;
	vc921x_clk_info *pclk_info = clk_info_handle;
	pclk_info->last_check_ticks = 0;
	pclk_info->osc_gap_cnt = 0;
	pclk_info->count_index = 0;
	pclk_info->clk_calc_freq_status = 0;
	/* 校验频率温度清空 */
	check_cpu_tick[0]=0,check_cpu_tick[1]=0;
	check_dev_tick[0]=0,check_dev_tick[1]=0;
	if (is_first_run == 1)
	{
		is_first_run = 0;
		if( drv921x_nto_version )
		{
			rcosc_max = 255,rcosc_min = 0,rcosc_mid = 127;
		}
		else
		{
			rcosc_max = 127,rcosc_min = 0,rcosc_mid = 63;
		}
		pclk_info->clk_calc_status = 0;
		core921x_set_rcosc_frequency(rcosc_mid);
	}
	else
	{
		if( pclk_info->rcosc_calibration==0 ) 
		{
			if( drv921x_nto_version )
			{
				rcosc_max = 255,rcosc_min = 0,rcosc_mid = 127;
			}
			else
			{
				rcosc_max = 127,rcosc_min = 0,rcosc_mid = 63;
			}
			pclk_info->clk_calc_status = 0;
			pclk_info->rcosc_calibration=rcosc_mid;
		}
		core921x_set_rcosc_frequency(pclk_info->rcosc_calibration);
	}
}

static int drv_check_running_gaptime(void)
{
#if VC921x_CFG_CLK_CLAC_IRQGAP_EN
	int ret = 0;
	unsigned short int curr_ticks = 0;
	unsigned short int ticks_chk, ticks_gap = 0;
	unsigned short int ticks1 = 0, ticks2 = 0;
	unsigned char times_gap = 0;
	core921x_read_rcosc_tick(&ticks1, &ticks2);
	times_gap = (1000 * drv_info_handle->ppg_div / VC921x_DEFAULT_FREQ) * VC921x_IRQ_GAP_RATIO;
	ticks_chk = (ticks2 >= ticks1) ? (ticks2 - ticks1) : (0xffff + ticks2 - ticks1);
	if (ticks_chk <= 10)
	{
		curr_ticks = ticks1;
	}
	else
	{	/* IC问题，可能出现其中一个tick低位出现异常，如果出现异常则取另外一共tick作为运算准 */
		curr_ticks = (ticks2&0xff)?(ticks2):(ticks1);
		VCARE_DBG_ERR("read check tick failed(%d,%d)", ticks1, ticks2);
	}
	// ticks_gap = 2000;
	if (0 != curr_ticks && 0 != clk_info_handle->last_check_ticks)
	{
		ticks_gap = (curr_ticks >= clk_info_handle->last_check_ticks) ? (curr_ticks - clk_info_handle->last_check_ticks) : (0xffff + curr_ticks - clk_info_handle->last_check_ticks);
	}
	if (ticks_gap <= 20 * times_gap) /* 20k,1ms~20ticks */
	{
		VCARE_DBG_ERR("last(%d)now(%d)gap[%d<%d]", clk_info_handle->last_check_ticks, curr_ticks, ticks_gap, 20 * times_gap);
		ret = -1;
	}
	clk_info_handle->last_check_ticks = curr_ticks;
	return ret;
#else
	return 0;
#endif
}

static void drv_fifo_error_softreset( void )
{
	static unsigned char last_add_mark=0;
	int config_reg_size = 8;
	unsigned char save_config1[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char save_config2[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char save_config3[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char save_config4[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	/* 软复位，清空所有数据，避免传入算法或者引起其他异常 */
	drv_sample_result_memroy_finished( sample_info_handle );
	vc921x_read_register( 0x40, save_config1, config_reg_size );
	vc921x_read_register( 0x48, save_config2, config_reg_size );
	vc921x_read_register( 0x50, save_config3, config_reg_size );
	vc921x_read_register( 0x48, save_config4, config_reg_size );
	core921x_write_work_cmd( VC921x_STOP_WORK_CMD );
	core921x_write_work_cmd( VC921x_RESET_SOFT_CMD );
	drv_info_handle->read_fifo_address = 0;
	vc921x_write_register( 0x40, save_config1, config_reg_size );
	vc921x_write_register( 0x48, save_config2, config_reg_size );
	vc921x_write_register( 0x50, save_config3, config_reg_size );
	vc921x_write_register( 0x48, save_config4, config_reg_size );
	core921x_write_work_cmd( VC921x_START_WORK_CMD );
	if( last_add_mark==0 )
	{
		last_add_mark=1;
		core921x_set_rcosc_frequency( clk_info_handle->rcosc_calibration-1 );
	}
	else
	{
		last_add_mark=0;
		core921x_set_rcosc_frequency( clk_info_handle->rcosc_calibration+1 );
	}
	#if 1
	unsigned char config_debug_reg1[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg2[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg3[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg4[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char debug_index = 0;
	vc921x_read_register( 0x40, config_debug_reg1, config_reg_size );
	vc921x_read_register( 0x48, config_debug_reg2, config_reg_size );
	vc921x_read_register( 0x50, config_debug_reg3, config_reg_size );
	vc921x_read_register( 0x48, config_debug_reg4, config_reg_size );
	VCARE_DBG_LOG("[0x40]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg1[0 + debug_index], config_debug_reg1[1 + debug_index], config_debug_reg1[2 + debug_index], config_debug_reg1[3 + debug_index],
				  config_debug_reg1[4 + debug_index], config_debug_reg1[5 + debug_index], config_debug_reg1[6 + debug_index], config_debug_reg1[7 + debug_index]);
	debug_index += 0;
	VCARE_DBG_LOG("[0x48]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg2[0 + debug_index], config_debug_reg2[1 + debug_index], config_debug_reg2[2 + debug_index], config_debug_reg2[3 + debug_index],
				  config_debug_reg2[4 + debug_index], config_debug_reg2[5 + debug_index], config_debug_reg2[6 + debug_index], config_debug_reg2[7 + debug_index]);
	debug_index += 0;
	VCARE_DBG_LOG("[0x50]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg3[0 + debug_index], config_debug_reg3[1 + debug_index], config_debug_reg3[2 + debug_index], config_debug_reg3[3 + debug_index],
				  config_debug_reg3[4 + debug_index], config_debug_reg3[5 + debug_index], config_debug_reg3[6 + debug_index], config_debug_reg3[7 + debug_index]);
	debug_index += 0;
	VCARE_DBG_LOG("[0x58]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg4[0 + debug_index], config_debug_reg4[1 + debug_index], config_debug_reg4[2 + debug_index], config_debug_reg4[3 + debug_index],
				  config_debug_reg4[4 + debug_index], config_debug_reg4[5 + debug_index], config_debug_reg4[6 + debug_index], config_debug_reg4[7 + debug_index]);
	#endif
}
/********************************************************************************************************
 *数据读取部分
 ********************************************************************************************************/
static int drv_read_fifo_data(vc921x_sample_info_t *psample_result)
{
	int read_fifo_ret = 0;
	vc921x_sample_info_t *sample_result_ptr = psample_result;
	unsigned char bio_fifo_error_cnt=0;
	unsigned char bio_fifo_error_flg=0;
	unsigned char ps_fifo_error_flg=0;
	if (!sample_result_ptr)
	{
		return -1;
	}
	/* fifo中断 */
	if (0 != drv_info_handle->fifo_read_finished_sync)
	{
		return 0;
	}
	drv_info_handle->fifo_read_finished_sync = 1;
	read_fifo_ret = core921x_read_fifo_data(sample_result_ptr, &drv_info_handle->read_fifo_address, drv_info_handle->write_fifo_address_bak);
	VCARE_DBG_LOG("read_fifo updata read address: %d, write_address:%d, write_address_rel:%d",drv_info_handle->read_fifo_address, drv_info_handle->write_fifo_address_bak, drv_info_handle->write_fifo_address_rel );
	if (read_fifo_ret>=0)
	{
		drv_info_handle->fifo_read_data_valid = 1;
		/* nto版本直接更新read_addr */
		if( drv921x_nto_version )
		{
			if( read_fifo_ret==1 )
			{
				drv_info_handle->read_fifo_address = drv_info_handle->write_fifo_address_bak;
				/* fifo错误，清空fifo数据 */
				VCARE_DBG_LOG("===PS_FIFO_ERROR===") ;
				drv_sample_result_memroy_finished( sample_info_handle );
				return read_fifo_ret;
			}
		}
		else
		{
			if( read_fifo_ret==1 && (drv_info_handle->int_event&VC921x_EN_EVT_FIFO) && !(drv_info_handle->int_event&VC921x_EVENT_INSAMPLE) ) /* 当出现了fifo中断，且并不是fifo数量的倍数时，可以认定为错位，进行纠错处理 */
			{
				drv_info_handle->read_fifo_address = drv_info_handle->write_fifo_address_bak;
				drv_info_handle->fifo_read_data_valid = 2;
				VCARE_DBG_LOG("delay response read_addr updata:%d=write_addr:%d", drv_info_handle->read_fifo_address, drv_info_handle->write_fifo_address_bak);
			}
			/* 20240119.校验RO_PS与fifo_PS是否异常（如果异常则可以判断为fifo异常错位：1.过度延后导致的fifo覆盖反转，2.ICfifo数据异常丢失） 
			 *  20240229.添加bio的全部出现0xff的情况，判断为fifo异常错位
			 */
			if( sample_result_ptr->extra_result.bioext_enwork && sample_result_ptr->extra_result.bio_fifo_num!=0 )
			{
				for( bio_fifo_error_cnt=0; bio_fifo_error_cnt<sample_result_ptr->extra_result.bio_fifo_num; bio_fifo_error_cnt++ )
				{
					VCARE_DBG_LOG("bio=%x ~ 0xff",sample_result_ptr->extra_result.bioext_buffer[bio_fifo_error_cnt] );
					if( (sample_result_ptr->extra_result.bioext_buffer[bio_fifo_error_cnt]&0xff) != 0xff )
					{
						bio_fifo_error_cnt=0;
						break;
					}
				}
				VCARE_DBG_LOG("bio_num=%d,%d",sample_result_ptr->extra_result.bio_fifo_num, bio_fifo_error_cnt);
				if( sample_result_ptr->extra_result.bio_fifo_num==bio_fifo_error_cnt )
				{
					bio_fifo_error_flg=1;
				}
			}
			if( sample_result_ptr->slot_result[2].slot_enwork==2 && sample_result_ptr->slot_result[2].ppg_num!=0 )
			{
				VCARE_DBG_LOG("last_ps=%x ~ %x",VC921x_GET_SLOT_PS_DATA(sample_result_ptr, sample_result_ptr->slot_result[2].ppg_num-1), sample_result_ptr->slot_result[2].u.ps_data );
				if( VC921x_GET_SLOT_PS_DATA(sample_result_ptr, sample_result_ptr->slot_result[2].ppg_num-1)>>8 != sample_result_ptr->slot_result[2].u.ps_data )
				{
					ps_fifo_error_flg=1;
				}
			}
			/* bio_fifo_error || ps_fifo_error */
			if( bio_fifo_error_flg || ps_fifo_error_flg )
			{
				VCARE_DBG_LOG("===PS_FIFO_ERROR===") ;
				drv_fifo_error_softreset();
				return read_fifo_ret;
			}
		}
		/* 20241018.在insample的时候，如果出现中断延时处理/定时器，获取到的RO_bio的值可能还未完全采样计算完成，需要从fifo中更新数据 
		*  20250808.经反馈，根据中断原因无法涵盖所有异常情况，改成都判断一下，不相等则同步成fifo中的数据
		*/
		if( (VC921x_BIO_NOFIFO_PS_SGL!=sample_result_ptr->extra_result.biofifo_mode) )
		{
			if( sample_result_ptr->extra_result.bioext_enwork &&
				  sample_result_ptr->extra_result.bioext_data != sample_result_ptr->extra_result.bioext_buffer[sample_result_ptr->extra_result.bio_fifo_num-1] )
			{
				sample_result_ptr->extra_result.bioext_data = sample_result_ptr->extra_result.bioext_buffer[sample_result_ptr->extra_result.bio_fifo_num-1];
				VCARE_DBG_ERR("INSAMPLE_ERR_EXTBIO-modify=%d",sample_result_ptr->extra_result.bioext_data);
			}
			if( sample_result_ptr->extra_result.bioinn_enwork &&
				  sample_result_ptr->extra_result.bioinn_data != sample_result_ptr->extra_result.bioinn_buffer[sample_result_ptr->extra_result.bio_fifo_num-1])
			{
				sample_result_ptr->extra_result.bioinn_data = sample_result_ptr->extra_result.bioinn_buffer[sample_result_ptr->extra_result.bio_fifo_num-1];
				VCARE_DBG_ERR("INSAMPLE_ERR_INNBIO-modify=%d",sample_result_ptr->extra_result.bioinn_data);
			}
		}
	}
	else
	{
		VCARE_DBG_ERR("read_fifo_ret error(%d)", read_fifo_ret);
		return read_fifo_ret;
	}
	return 0;
}

static int drv_read_sample_param(vc921x_sample_info_t *psample_ret)
{
	unsigned char slot_i = 0;
	unsigned char slot_current = 0, slot_res_lvl = 0;
	if (0 == drv_info_handle->param_read_finished_sync)
	{
		core921x_read_output(psample_ret);
		VCARE_DBG_LOG("env(0x)=%x-%x-%x(%d,%d,%d)", psample_ret->slot_result[0].env_data, 
													psample_ret->slot_result[1].env_data, 
													psample_ret->slot_result[2].env_data,
													VC921x_ENV_CONVERT(psample_ret->slot_result[0].env_data), 
													VC921x_ENV_CONVERT(psample_ret->slot_result[1].env_data), 
													VC921x_ENV_CONVERT(psample_ret->slot_result[2].env_data));
		VCARE_DBG_LOG("ppg/ps_data=%d-%d-%d", psample_ret->slot_result[0].u.ps_data, psample_ret->slot_result[1].u.ps_data, psample_ret->slot_result[2].u.ps_data);
		VCARE_DBG_LOG("bio01_data=%d-%d", psample_ret->extra_result.bioinn_data, psample_ret->extra_result.bioext_data);
		VCARE_DBG_LOG("temp01_data=%d-%d-ref(%d)", psample_ret->extra_result.temp0_data, psample_ret->extra_result.temp1_data, psample_ret->extra_result.tempref_data);
		
		psample_ret->slot_result[0].env_data = VC921x_ENV_CONVERT(psample_ret->slot_result[0].env_data);
		psample_ret->slot_result[1].env_data = VC921x_ENV_CONVERT(psample_ret->slot_result[1].env_data);
		psample_ret->slot_result[2].env_data = VC921x_ENV_CONVERT(psample_ret->slot_result[2].env_data);
		for (slot_i = 0; slot_i < 3; slot_i++)
		{
			core921x_read_slot_current_res((VC921x_PPG_SLOT_I)slot_i, &slot_current, &slot_res_lvl);
			psample_ret->slot_result[slot_i].slot_current = slot_current;
			psample_ret->slot_result[slot_i].slot_resistance = slot_res_lvl;
			adjust_info_handle[slot_i]->current = slot_current;
			adjust_info_handle[slot_i]->res_level = slot_res_lvl;
		}
		drv_info_handle->param_read_finished_sync = 1;
		VCARE_DBG_LOG("slot[0]cur%d,res%d ^ slot[1]cur%d,res%d ^ slot[2]cur%d,res%d",
					  psample_ret->slot_result[0].slot_current, psample_ret->slot_result[0].slot_resistance,
					  psample_ret->slot_result[1].slot_current, psample_ret->slot_result[1].slot_resistance,
					  psample_ret->slot_result[2].slot_current, psample_ret->slot_result[2].slot_resistance);
		VCARE_DBG_LOG("slot[0]thh_cur=%d,%d,slot[1]thh_cur=%d,%d,slot[2]thh_cur=%d,%d", 
						adjust_info[0].const_min_current, adjust_info[0].max_current, 
						adjust_info[1].const_min_current, adjust_info[1].max_current, 
						adjust_info[2].const_min_current, adjust_info[2].max_current );
	}
	return 0;
}

static int drv_read_event_status(vc921x_drv_info *pdrv_info)
{
	if (0 == pdrv_info->event_read_finished_sync)
	{
		core921x_read_event_status(&pdrv_info->int_event, &pdrv_info->ov_status, &pdrv_info->write_fifo_address_bak, &pdrv_info->write_fifo_address_rel);
		pdrv_info->event_read_finished_sync = 1;
		VCARE_DBG_LOG("read_event=[%x], read_status=[%x], read_Windex=[%x]~rel[%x]", pdrv_info->int_event, pdrv_info->ov_status, pdrv_info->write_fifo_address_bak, pdrv_info->write_fifo_address_rel );
	}
	return 0;
}

/********************************************************************************************************
 * 中断事件处理部分调用逻辑
 ********************************************************************************************************/
static int drv_ppg_mode_handler(const void *ops_self, vcare_ppg_device_t *pdev)
{
	vc921x_sample_info_t *sample_result_ptr = pdev->result;
	vc921x_mode_ops *self_ptr = (vc921x_mode_ops *)ops_self;
	drv_calibration_oscclk_config( pdev );
	if( 1 == clk_info_handle->clk_calc_status )
	{
		drv_auto_adjust_slot_config(drv_info_handle->int_event, drv_info_handle->ov_status);
	}
	if ( 1 == clk_info_handle->clk_calc_status )
	{
		drv_read_fifo_data(sample_result_ptr);
	}
	else
	{
		VCARE_DBG_ERR("WORK_MODE_[%d] clk_status[%d]", self_ptr->mode, clk_info_handle->clk_calc_status);
	}
	return 0;
}
static int drv_factory_mode_handler(const void *ops_self, vcare_ppg_device_t *pdev)
{
	int ret = 0;
	unsigned short int base =0;
	vc921x_sample_info_t *sample_result_ptr = pdev->result;
	drv_calibration_oscclk_config( pdev );
	if (drv_info_handle->int_event & VC921x_EVENT_INTOVLOAD)
	{
		ret = drv_adjust_overload_max_current(sample_result_ptr, drv_info_handle->ov_status, drv_info_handle->int_event);
	}
	drv_read_fifo_data(sample_result_ptr);
	if( 1==clk_info_handle->clk_calc_status )
	{
		drv_calc_bioinn_auto_addcap(drv_info_handle->int_event, sample_result_ptr);
	}
	base = sample_result_ptr->extra_result.bioinn_data - drv_info_handle->optimal_bio_gap;
	sample_result_ptr->extra_result.bioabs_calc = VC_ABS( sample_result_ptr->extra_result.bioext_data, base );
	return ret;
}

/*********************************************************************************************************
 * DRV_API 对外功能模块部分
 ********************************************************************************************************/
int vc921x_drv_init_start_work(void *pdevice, int workmode, unsigned short int ppgdiv, unsigned char psdiv, unsigned char fifodiv, unsigned char dropdiv)
{
	vcare_ppg_device_t *pdev = (vcare_ppg_device_t *)pdevice;
	char *drv_ver = NULL;
	unsigned char mode_count = 0;
	unsigned char mode_index = 0;
	vcare_memset(sample_info_handle, 0, sizeof(vc921x_sample_info_t));
	pdev->result = sample_info_handle; /* 采样指针传递 */
	core921x_read_software_version(&drv_ver);
	core921x_read_id(&pdev->id1, &pdev->id2); /* 0x24, 0x10 */
	VCARE_DBG_LOG("[%s]devID0-2=0x%02x 0x%02x", drv_ver, pdev->id1, pdev->id2);
	mode_count = sizeof(mode_ops) / sizeof(mode_ops[0]);
	sel_mode_ops = NULL;
	for (mode_index = 0; mode_index < mode_count; mode_index++)
	{
		if (workmode == mode_ops[mode_index].mode)
		{
			sel_mode_ops = &mode_ops[mode_index];
			break;
		}
	}
	if (!sel_mode_ops)
	{
		VCARE_DBG_ERR("work_mode is error(NULL),please code mode");
		return -1;
	}
	drv_work_init(pdev, workmode, ppgdiv, psdiv, fifodiv, dropdiv, pdev->heart_algo_mode);
	return 0;
}
int vc921x_drv_get_hwsw_infomation(char **str_drv_ver, unsigned char *pid1, unsigned char *pid2)
{
	core921x_read_software_version(str_drv_ver);
	core921x_read_id(pid1, pid2);
	return 0;
}
int vc921x_drv_exit_stop_work(void *pdevice)
{
	wear_info_handle->last_status = WEAR_STA_NONE;
	core921x_write_work_cmd(VC921x_RESET_SOFT_CMD);
	core921x_write_work_cmd(VC921x_STOP_WORK_CMD);
	return 0;
}
int vc921x_drv_software_reset(void *pdevice)
{
	wear_info_handle->last_status = WEAR_STA_NONE;
	return core921x_write_work_cmd(VC921x_RESET_SOFT_CMD);
}
int vc921x_drv_wakeup_work(void *pdevice)
{
	return core921x_write_work_cmd(VC921x_START_WORK_CMD);
}
int vc921x_drv_sleep_work(void *pdevice)
{
	wear_info_handle->last_status = WEAR_STA_NONE;
	return core921x_write_work_cmd(VC921x_STOP_WORK_CMD);
}
int vc921x_drv_set_algo_wear_status(void *pdevice, int status)
{
	wear_info_handle->algo_wear_status = (status == -1) ? (WEAR_STA_DROP) : (WEAR_STA_HOLD);
	return 0;
}
int vc921x_drv_set_acce_wear_status(void *pdevice, int status)
{
	/* 产生运动量，清除心率摘下标志 */
	if (0 == status)
	{
		wear_info_handle->acce_wear_status = WEAR_STA_DROP;
	}
	else
	{
		wear_info_handle->acce_wear_status = WEAR_STA_HOLD;
		wear_info_handle->algo_wear_status = WEAR_STA_HOLD;
	}
	return 0;
}
wear_status vc921x_drv_get_wear_status(void *pdevice)
{
	vcare_ppg_device_t *pdev = (vcare_ppg_device_t *)pdevice;
	if (!sel_mode_ops)
	{
		return WEAR_STA_HOLD;
	}
	if (pdev->workmode == WORK_MODE_FACTORY0 || pdev->workmode == WORK_MODE_FACTORY1)
	{
		return WEAR_STA_HOLD;
	}
	return drv_get_wear_status(pdevice);
}

void vc921x_drv_get_wear_detail_result( unsigned char *bio_ret, unsigned char *algo_ret, unsigned char *acce_ret )
{
	*bio_ret  = (VC921x_BIO_STA_HOLD==wear_info_handle->bio_wear_result)?1:0;
	*algo_ret = (WEAR_STA_HOLD==wear_info_handle->algo_wear_status)?1:0;
	*acce_ret = (WEAR_STA_HOLD==wear_info_handle->acce_wear_status)?1:0;
}

/* irq/timer callback interface. */
int vc921x_drv_get_result_handler(void *pdevice)
{
	vcare_ppg_device_t *pdev = (vcare_ppg_device_t *)pdevice;
	pdev->result = sample_info_handle;
	vc921x_sample_info_t *sample_result_ptr = pdev->result;
	if (!sample_result_ptr || !sel_mode_ops )
	{
		return -2;
	}
	/* 读取基础采样数据 */
	drv_read_event_status(drv_info_handle);
	if( drv_info_handle->int_event==0 )
	{
		return -1;
	}
	if (drv_info_handle->int_event & VC921x_EVENT_CONFLICT)
	{
		VCARE_DBG_ERR("work_status=%x", drv_info_handle->int_event);
		return -1;
	}
	/* check gap time */
	if (0 != drv_check_running_gaptime())
	{
		VCARE_DBG_ERR("running gaptime");
		return -1;
	}
	drv_read_sample_param(sample_result_ptr);
	/* 模式数据处理 */
	if (sel_mode_ops->mode_handler)
	{
		sel_mode_ops->mode_handler(sel_mode_ops, pdev);
	}
	return 0;
}

void vc921x_drv_read_event_infomation_byIRQ(void)
{
	drv_read_event_status(drv_info_handle);
}

int vc921x_drv_is_fifo_event(void *pdevice)
{
	if( drv_info_handle->fifo_read_data_valid )
	{
		return 1;
	}
	return 0;
}
int vc921x_drv_is_ps_event(void *pdevice)
{
	if (drv_info_handle->int_event & (VC921x_EVENT_INTPS_RDY))
	{
		return 1;
	}
	return 0;
}
int vc921x_drv_is_ppg_event(void *pdevice)
{
	if (drv_info_handle->int_event & (VC921x_EVENT_INTPPG_STA))
	{
		return 1;
	}
	return 0;
}
int vc921x_drv_clear_reset_bio_param(void *pdevice)
{
	drv_infomation_param_reset();
	core921x_set_bioinn_addcap( sample_info_handle, set_cap_mid );
	return 0;
}

unsigned char vc921x_drv_check_frequency_abnormal( unsigned short dev_tick1, unsigned short dev_tick2, unsigned int cpu_tick1, unsigned int cpu_tick2 )
{
	static unsigned short calc_freq[2]={0};
	unsigned int cpu_tick_diff=0,dev_tick_diff=0;
	float gap_time_diff=0.0f;
	if( !clk_info_handle->clk_calc_status ) return 0;
	check_cpu_tick[1] = check_cpu_tick[0];
	check_dev_tick[1] = check_dev_tick[0];
	check_cpu_tick[0] = cpu_tick1;
	check_dev_tick[0] = dev_tick1;
	if( VC_ABS_MAX(dev_tick2,dev_tick1,0xffff)>=20 || VC_ABS_MAX(cpu_tick2, cpu_tick1, VC921x_CFG_MCU_TICK_MAX)>=32 )
	{
		check_cpu_tick[0]=0,check_cpu_tick[1]=0;
		check_dev_tick[0]=0,check_dev_tick[1]=0;
		return 0;
	}
	if (0 == check_cpu_tick[1]||0 == check_cpu_tick[0])
	{
		return 0;
	}
	if (0 == check_dev_tick[1]||0==check_dev_tick[0])
	{
		return 0;
	}
	cpu_tick_diff = VC_ABS_MAX( check_cpu_tick[0], check_cpu_tick[1], VC921x_CFG_MCU_TICK_MAX );
	dev_tick_diff = VC_ABS_MAX( check_dev_tick[0], check_dev_tick[1], 0xFFFF );
	gap_time_diff = (float)cpu_tick_diff/(float)VC921x_CFG_MCU_TICK_FREQUENCY;
	calc_freq[1] = calc_freq[0];
	calc_freq[0] = (float)dev_tick_diff/gap_time_diff;
	if( calc_freq[0]&& calc_freq[1] && VC_ABS( calc_freq[0], calc_freq[1] )<=100 )
	{
		VCARE_DBG_LOG("check temp freq=[%d][%d](%d,%d)", calc_freq[0],calc_freq[1], cpu_tick_diff, dev_tick_diff );
		if( 20000>=calc_freq[0] && (20000-calc_freq[0])/40 >= 60 ) /* 相较于上电时的频率温升60即返回出错 */
		{
			check_cpu_tick[0]=0,check_cpu_tick[1]=0;
			check_dev_tick[0]=0,check_dev_tick[1]=0;
			return 1;
		}
	}
	return 0;
}
#define CHECK_BUFF_SIZE 20
int vc921x_drv_read_check_temperature_abnormal( void *pdevice, unsigned char *p_freq_ret, unsigned char *p_temp_ret, unsigned short *pdev_cnt1, unsigned short *pdev_cnt2 )
{
	static unsigned char  fill_mark=0;
	static unsigned char  fill_index=0;
	static unsigned short check_innbio_buff[CHECK_BUFF_SIZE]={0};
	static unsigned short check_extbio_buff[CHECK_BUFF_SIZE]={0};
	static unsigned short check_tick1_buff[CHECK_BUFF_SIZE]={0};
	static unsigned short check_tick2_buff[CHECK_BUFF_SIZE]={0};
	unsigned int check_clk_tick[2]={0};
	unsigned char i=0;
	int check_ret=0;
	*p_freq_ret = 0;
	*p_temp_ret = 0;
	
	drv_read_sample_param( sample_info_handle );
	drv_info_handle->param_read_finished_sync = 0; /* 读取完成之后不置同步标志，该数据仅做异常检测 */
	/****** 进入临界区 ******/
	check_clk_tick[0] = vc921x_get_cputimer_tick();
	core921x_read_rcosc_tick( pdev_cnt1, pdev_cnt2 );
	check_clk_tick[1] = vc921x_get_cputimer_tick();
	/****** 退出临界区 ******/
	check_innbio_buff[fill_index]=sample_info_handle->extra_result.bioinn_data;
	check_extbio_buff[fill_index]=sample_info_handle->extra_result.bioext_data;
	check_tick1_buff[fill_index]=*pdev_cnt1;
	check_tick2_buff[fill_index]=*pdev_cnt2;
	/* 检验频率温度是否正常 */
	*p_freq_ret = vc921x_drv_check_frequency_abnormal( *pdev_cnt1, *pdev_cnt2, check_clk_tick[0], check_clk_tick[1] );
	/* 检验内部温度是否正常 */
#if 0 /* 使用上电时的内部温度和当前的相对温度进行比较 或者是 内部一致就使用绝对比较 */
	if( sample_info_handle->extra_result.temp0_data>0 && startup_inntemperature>sample_info_handle->extra_result.temp0_data && (startup_inntemperature-sample_info_handle->extra_result.temp0_data)>=1000 )
#else
	if( sample_info_handle->extra_result.temp0_data>0 && sample_info_handle->extra_result.temp0_data<=18000 ) /* 如果客户那边内部得温度常温都在19000左右，就可以直接判断绝对值 */
#endif
	{
		*p_temp_ret = 1;
	}
	/* 校验bio/rctick是否卡死且不为0 */
	if( ++fill_index >=CHECK_BUFF_SIZE )
	{
		fill_index=0;
		fill_mark=1;
	}
	if( fill_mark )
	{
		for( i=0; i<CHECK_BUFF_SIZE-1; i++ )
		{
			if( 0==sample_info_handle->extra_result.bioext_enwork||0==sample_info_handle->extra_result.bioinn_enwork )
			{
				check_ret++;break; /* bio未使能，忽略++ */
			}
			if( check_innbio_buff[i]!=check_innbio_buff[i+1]||check_extbio_buff[i]!=check_extbio_buff[i+1] )
			{
				check_ret++;break; /* bio未卡死，通过++ */
			}
		}
		for( i=0; i<CHECK_BUFF_SIZE-1; i++ )
		{
			if( check_tick1_buff[i]!=check_tick1_buff[i+1]||check_tick2_buff[i]!=check_tick2_buff[i+1] )
			{
				check_ret++;break; /* cnt未卡死，通过++ */
			}
		}
		check_ret=(check_ret<2)?1:0; /* 至少一项已经卡死了,结果置1 */
	}
	return check_ret;
}


int vc921x_drv_finished_sync(void *pdevice)
{
	drv_sample_result_memroy_finished(sample_info_handle);
	drv_info_handle->param_read_finished_sync = 0;
	drv_info_handle->fifo_read_finished_sync = 0;
	drv_info_handle->event_read_finished_sync = 0;
	drv_info_handle->fifo_read_data_valid = 0;
	
#if 0
	unsigned char config_debug_reg1[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg2[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg3[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));
	unsigned char config_debug_reg4[I2C_DMA_MIN_BUF_SIZE] __attribute__ ((aligned(32)));

	vc921x_read_register( 0x40, config_debug_reg1, 8 );
	vc921x_read_register( 0x48, config_debug_reg2, 8 );
	vc921x_read_register( 0x50, config_debug_reg3, 8 );
	vc921x_read_register( 0x48, config_debug_reg4, 8 );
	VCARE_DBG_LOG("[0x40]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg1[0], config_debug_reg1[1], config_debug_reg1[2], config_debug_reg1[3],
				  config_debug_reg1[4], config_debug_reg1[5], config_debug_reg1[6], config_debug_reg1[7]);
	VCARE_DBG_LOG("[0x48]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg2[0], config_debug_reg2[1], config_debug_reg2[2], config_debug_reg2[3],
				  config_debug_reg2[4], config_debug_reg2[5], config_debug_reg2[6], config_debug_reg2[7]);
	VCARE_DBG_LOG("[0x50]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg3[0], config_debug_reg3[1], config_debug_reg3[2], config_debug_reg3[3],
				  config_debug_reg3[4], config_debug_reg3[5], config_debug_reg3[6], config_debug_reg3[7]);
	VCARE_DBG_LOG("[0x58]0x%02x,0x%02x,0x%02x,0x%02x 0x%02x,0x%02x,0x%02x,0x%02x", config_debug_reg4[0], config_debug_reg4[1], config_debug_reg4[2], config_debug_reg4[3],
				  config_debug_reg4[4], config_debug_reg4[5], config_debug_reg4[6], config_debug_reg4[7]);
#endif
	return 0;
}
