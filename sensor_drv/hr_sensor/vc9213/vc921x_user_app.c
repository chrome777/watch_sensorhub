/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-09-22 17:39:10
 * @LastEditTime: 2025-01-15 09:58:31
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/
/* 驱动头文件 */
#include "vc921x_driver_com.h"
#include "vc921x_sample_result.h"
#include "vc921x_user_app.h"
/* 算法头文件 */
#include "algo.h"
#include "spo2Algo_16bit.h"
#include "VCHRV.h"

#include "hr_sensor_list.h"
#include "sensor_heartrate_api.h"

/* enable hrv/stress */
#define HRV_Switch_control
extern SensorTag get_working_device(void);

/* vcare_ppg_device */
static vcare_ppg_device_t vc921x_dev = {"vc921x", 0};
/* G-Sensor Data */
static gsensor_axes vc921x_gsensor_data = {0};

static void vc921x_get_board_gsensor_data(unsigned short int *pgsensor_len, unsigned short int ppg_count);
static unsigned int vc921x_gsensor_actuating_quantity(int x_axis, int y_axis, int z_axis);
static int vc921x_heart_rate_calculate(vcare_ppg_device_t *pdev, unsigned char hr_slot );
static int vc921x_spo2_calculate(vcare_ppg_device_t *pdev, unsigned char ir_slot, unsigned char red_slot);

/****************************************************************************
 * @description: 驱动参数保存/读取
 * @param {unsigned int} size
 * @return {*}
 ****************************************************************************/
int vc921x_param_write_flash(unsigned char *pdata, unsigned int size)
{
    return 0;
}
int vc921x_param_read_flash(unsigned char *pdata, unsigned int size)
{
    return 0;
}

/****************************************************************************
 * @description: 内存申请
 * @param {unsigned int} size
 * @return {*}
 ****************************************************************************/
void *vc921x_malloc(unsigned int size)
{
	return malloc(size);
}
/****************************************************************************
 * @description: 内存释放
 * @param {void} *ptr
 * @return {*}
 ****************************************************************************/
void vc921x_free(void *ptr)
{
	if (ptr)
	{
		free(ptr);
	}
}
/****************************************************************************
 * @description:
 * @param {unsigned char} regaddr
 * @param {unsigned char*} pbuf
 * @param {unsigned short int} size
 * @return {*}
 ****************************************************************************/
int vc921x_read_register(unsigned char regaddr, unsigned char *pbuf, unsigned short int size)
{
    /* iic/spi read */
    if (pbuf == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "vc9213 pBuffer is NULL!");
        return 1;
    }

    int ret = sensor_i2c_read(HR_SENSOR_I2C_INDEX, VC9213_SLAVE_ADDR, regaddr, pbuf, size);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error!", __func__);
    }

    return ret;
}
int vc921x_write_register(unsigned char regaddr, unsigned char *pbuf, unsigned short int size)
{
    if (pbuf == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "vc9213 pBuffer is NULL!");
        return 1;
    }

    int ret = sensor_i2c_write(HR_SENSOR_I2C_INDEX, VC9213_SLAVE_ADDR, regaddr, pbuf, size);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error!", __func__);

    }

    return ret;
}
unsigned int vc921x_get_cputimer_tick(void)
{
    return (unsigned int)sensor_get_tick();
}

/*********************************************************************************************************/
/* user gsensor code */
#define ENABLE_GSENSOR 1
//#include "drv_gsensor_module.h"
#if 0
static const unsigned char arry10[] = { 0,  2,  3,  4,  5,  7,  8,  9,  10, 11, 12};
static const unsigned char arry20[] = { 0,  2,  3,  5,  6,  8,  9,  11, 12, 13,  /*14*/
																				15, 16, 17, 19, 20, 21, 23, 25, 26, 27,  /*28*/
																				28, 30, 31, 33, 34, 36, 37, 39, 40, 41,  /*42*/
																				42, 43, 45, 46, 48, 49, 51, 52, 54, 55,  /*56*/ };
#endif
static const unsigned char arry26[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9 };
static const unsigned char arry52[] = { 1, 3, 5, 7, 9, 11, 14, 16, 18, 19};

void drv_gsensor_module_updata_and_get_data(Axes_Raw_t *gsensor_buff, uint32_t *gsensor_len)
{
    uint32_t count = get_gsensor_data_count_from_hr_ring_buf() / 3;
    if (count == 0) {
        *gsensor_len = 0;
        return;
    }
    else if (count > VA9213_GSENSOR_MAX_CNT) {
        uint32_t drop_size = (count - VA9213_GSENSOR_MAX_CNT) * 3 * sizeof(uint16_t);
        drop_gsensor_data_in_hr_ring_buf(drop_size);
        *gsensor_len = VA9213_GSENSOR_MAX_CNT;
    }
    else {
        *gsensor_len = count;
    }

    get_gsensor_data_from_hr_ring_buf((*gsensor_len) * 3, (char *)gsensor_buff);
}

static void vc921x_get_board_gsensor_data(unsigned short int *pgsensor_len, unsigned short int ppg_count)
{
#if 1
    uint32_t odr = get_sensor_sample_rate(TAG_ACCEL);
    if (!odr) {
        VCARE_DBG_ERR("gsensor is NULL!\n");
        return;
    }
	int i = 0;
	Axes_Raw_t gsensor_buff[VA9213_GSENSOR_MAX_CNT] = {0};
	uint32_t gsensor_len = 0;
	memset(&vc921x_gsensor_data, 0, sizeof(vc921x_gsensor_data));

#if ENABLE_GSENSOR
	/* Gsensor精度要求 ReadGsensorFIFO(+-4G11bit or +-8G12bit 256/g) 例如一个fifo周期为1sec,25组ppg数据，需要获取1sec内25组gsensor数据(40ms*25)，用于匹配25组ppg信号。
	如果ppg频率高于ppg频率则对进行抽样处理，以下代码仅参考 */
	#if 0
	drv_gsensor_module_get_fifodata( &gsensor_len, gsensor_buff, sizeof(gsensor_buff)/sizeof(Axes_Raw_t) );
	#else
	drv_gsensor_module_updata_and_get_data( gsensor_buff, &gsensor_len );
	#endif
	VCARE_DBG_LOG("gsensor_len[%d]-ppgsize[%d]", gsensor_len, ppg_count);
	if (0 == ppg_count)
	{
		/* 不抽样 */
		*pgsensor_len = gsensor_len > 40 ? 40 : gsensor_len;
		for (i = 0; i < *pgsensor_len; i++)
		{
            vc921x_gsensor_data.xData[i] = gsensor_buff[i].AXIS_X;
            vc921x_gsensor_data.yData[i] = gsensor_buff[i].AXIS_Y;
            vc921x_gsensor_data.zData[i] = gsensor_buff[i].AXIS_Z;
		}
	}
	/* 此demo中gsensor的采样频率高于ppg采样，所以正常情况下，gsensor的数量一定是大于ppg的数据。特殊情况需要考虑ppg数量大于gsensor数量。需要对gsensor数据进行补长 */
	if ((gsensor_len >= ppg_count) && (ppg_count != 0))
	{
		*pgsensor_len = ppg_count;
		/* odr = 26 抽样 */
		if (SENSOR_SAMPLING_FREQUENCY_25HZ == odr)
		{
			for (i = 0; i < ppg_count; i++)
			{
				vc921x_gsensor_data.xData[i] = gsensor_buff[arry26[i]].AXIS_X;
				vc921x_gsensor_data.yData[i] = gsensor_buff[arry26[i]].AXIS_Y;
				vc921x_gsensor_data.zData[i] = gsensor_buff[arry26[i]].AXIS_Z;
			}
		}
		else if (SENSOR_SAMPLING_FREQUENCY_50HZ == odr)
		{
			for (i = 0; i < ppg_count; i++)
			{
				vc921x_gsensor_data.xData[i] = gsensor_buff[arry52[i]].AXIS_X;
				vc921x_gsensor_data.yData[i] = gsensor_buff[arry52[i]].AXIS_Y;
				vc921x_gsensor_data.zData[i] = gsensor_buff[arry52[i]].AXIS_Z;
			}
		}
        else {
            VCARE_DBG_ERR("gsensor odr [%d] is not match!\n", odr);
        }
	}
	else if ((gsensor_len < ppg_count) && (gsensor_len != 0)) /* gsensor不足补全 */
	{
		*pgsensor_len = ppg_count;
		for (i = 0; i < gsensor_len; i++)
		{
			vc921x_gsensor_data.xData[i] = gsensor_buff[i].AXIS_X;
			vc921x_gsensor_data.yData[i] = gsensor_buff[i].AXIS_Y;
			vc921x_gsensor_data.zData[i] = gsensor_buff[i].AXIS_Z;
		}
		for (i = gsensor_len; i < ppg_count; i++)
		{
			vc921x_gsensor_data.xData[i] = gsensor_buff[gsensor_len - 1].AXIS_X;
			vc921x_gsensor_data.yData[i] = gsensor_buff[gsensor_len - 1].AXIS_Y;
			vc921x_gsensor_data.zData[i] = gsensor_buff[gsensor_len - 1].AXIS_Z;
		}
	}
#endif
#endif
}

/****************************************************************************
 * @description: gsensor判断是否存在运动
 * @param {int} x_axis
 * @param {int} y_axis
 * @param {int} z_axis
 * @return {*}
 ****************************************************************************/
#define VC921x_ACTIVE_STATUS_THH 40
#define VC921x_ACTIVE_ABS(dat) (((dat)<0)?(-(dat)):(dat))
static unsigned int vc921x_gsensor_actuating_quantity(int x_axis, int y_axis, int z_axis)
{
	static unsigned int abs_sum_last = 0;
	unsigned int ret_atc = 0;
	unsigned int abs_sum_current = 0;
	abs_sum_current = VC921x_ACTIVE_ABS(x_axis) + VC921x_ACTIVE_ABS(y_axis) + VC921x_ACTIVE_ABS(z_axis);
	if (abs_sum_last && abs_sum_current)
	{
		if (((abs_sum_last > abs_sum_current) ? (abs_sum_last - abs_sum_current) : (abs_sum_current - abs_sum_last)) >= VC921x_ACTIVE_STATUS_THH)
		{
			ret_atc = 1;
		}
	}
	abs_sum_last = abs_sum_current;
	vc921x_drv_set_acce_wear_status(&vc921x_dev, ret_atc);
	return ret_atc;
}

/****************************************************************************
 * @description: ppg数据加入心率算法
 * @param {vcare_ppg_device_t} *pdev
 * @return {*}
 ****************************************************************************/
static int vc921x_heart_rate_calculate(vcare_ppg_device_t *pdev, unsigned char hr_slot )
{
	int heartRate = 0;
	unsigned char reliability = 0;
	AlgoInputData_t algoInputData_t = {0};
	AlgoOutputData_t algoOutputData = {0};
#ifdef HRV_Switch_control
	AlgoInputData_t  HRVInputData = {0};
	AlgoOutputData_t hrAlgooutput = {0};
	HRVResult_HRV HRV_value;
#endif
	vc921x_sample_info_t *result_info = NULL;
	vc921x_sample_slot_t *result = NULL;
	unsigned char adc_param = 0;
	int i = 0;
	if (!pdev)
	{
		return -1;
	}
	heartRate = pdev->heart_rate;
	result_info = (vc921x_sample_info_t *)pdev->result;
	result = &result_info->slot_result[hr_slot]; /* 驱动中初始化slot0为心率绿光ppg */
	adc_param = (result_info->adc_resolution-16)/2;
	for (i = 0; i < result->ppg_num; i++)
	{
		algoInputData_t.axes.x = vc921x_gsensor_data.xData[i];
		algoInputData_t.axes.y = vc921x_gsensor_data.yData[i];
		algoInputData_t.axes.z = vc921x_gsensor_data.zData[i];
		algoInputData_t.envSample = result->env_data;
		algoInputData_t.ppgSample = (adc_param<<24)|VC921x_GET_SLOT_SAMPLE_DATA(result_info, hr_slot, i ); /* 驱动中初始化slot0为心率绿光ppg */
		Algo_Input(&algoInputData_t, 1000 / 25, (AlgoSportMode)pdev->heart_algo_mode, 0, 0);
#ifdef HRV_Switch_control
		if (get_working_device() == TAG_HRV || get_working_device() == TAG_PRESSURE || get_working_device() == TAG_RRI) {
			HRVInputData.axes.x    = algoInputData_t.axes.x;
			HRVInputData.axes.y    = algoInputData_t.axes.y;
			HRVInputData.axes.z    = algoInputData_t.axes.z;
			HRVInputData.ppgSample = result->ppg_buffer[i];
			HRVInputData.envSample = 0;
			hrAlgooutput.hrData = heartRate ? heartRate : 80;
			hrAlgooutput.reliability = 100;

			HRV_value = VCHRVProcess(&HRVInputData, &hrAlgooutput, 3);
			if (HRV_value.RRI) {
				set_rri_result(HRV_value.RRI);
			}
			if (HRV_value.STRESS) {
				set_hrv_stress_result(HRV_value.STRESS);
			}
			if (HRV_value.SDNN) {
				set_sdnn_result(HRV_value.SDNN);
			}
			if (HRV_value.RRI || HRV_value.SDNN || HRV_value.STRESS) {
				VCARE_DBG_LOG("[22222HRV_RRI.RRI = [%d] SDNN = %d STRESS = %d ",
								HRV_value.RRI, HRV_value.SDNN, HRV_value.STRESS);
			}
		}
#endif
		#if VC921x_PPGADJ_REAL_EN
		VCARE_DBG_LOG("mode[%d]-[%d] (%d)ppg=%d, x=%d, y=%d, z=%d(flag=%d,i=%d,r=%d)", pdev->heart_algo_mode, i, adc_param, algoInputData_t.ppgSample&0xffffff, \
					  algoInputData_t.axes.x, algoInputData_t.axes.y, algoInputData_t.axes.z, 
						result->ppg_infomation[i].flag,result->ppg_infomation[i].ppg_cur,result->ppg_infomation[i].ppg_res );
		#else
		VCARE_DBG_LOG("mode[%d]-[%d] (%d)ppg=%d, x=%d, y=%d, z=%d", pdev->heart_algo_mode, i, adc_param, algoInputData_t.ppgSample&0xffffff, \
					  algoInputData_t.axes.x, algoInputData_t.axes.y, algoInputData_t.axes.z );
		#endif
	}
	Algo_Output(&algoOutputData);
	heartRate = algoOutputData.hrData;
	reliability = algoOutputData.reliability;
	if (1==algoOutputData.surfaceDetect ) /* 注：适用于新版心率算法结构体，不再用-1处理 */
	{
		Algo_Init();
		/* call heart algo wear status check,[-1] */
		vc921x_drv_set_algo_wear_status(pdev, -1);
		VCARE_DBG_LOG("ALGO_STA=-1");
	}
	VCARE_DBG_LOG("ALGO-HR[%d][%d]", heartRate, reliability);
	return heartRate;
}

/****************************************************************************
 * @description: 血氧PPG数据加入血氧算法
 * @param {vcare_ppg_device_t} *pdev
 * @return {*}
 ****************************************************************************/
static int vc921x_spo2_calculate(vcare_ppg_device_t *pdev, unsigned char red_slot, unsigned char ir_slot)
{
	vc921x_sample_info_t *result_info = NULL;
	float spo2CalValue = -1.0f;
	int spo2Value = 0;
	unsigned char sportFlag = 0;
	unsigned char adc_param = 0;
	unsigned int ir_ppg_data = 0, red_ppg_data = 0;
	if (!pdev)
	{
		return -1;
	}
	spo2Value = pdev->spo2;
	result_info = (vc921x_sample_info_t *)pdev->result;
	adc_param = (result_info->adc_resolution-16)/2;
	for (int i = 0; i < result_info->slot_result[ir_slot].ppg_num; i++)
	{
		red_ppg_data= (adc_param<<24)|VC921x_GET_SLOT_SAMPLE_DATA(result_info, red_slot, i );
		ir_ppg_data = (adc_param<<24)|VC921x_GET_SLOT_SAMPLE_DATA(result_info, ir_slot, i );
		spo2CalValue = spo2Algo_16bit( red_ppg_data, ir_ppg_data, 1);
		sportFlag = vc921x_gsensor_actuating_quantity(vc921x_gsensor_data.xData[i], vc921x_gsensor_data.yData[i], vc921x_gsensor_data.zData[i]);
		if (-1 != (int)spo2CalValue && spo2CalValue <= 100 && 0 == sportFlag)
		{
			spo2Value = (int)spo2CalValue;
		}
		VCARE_DBG_LOG("[%d](%d) ppg_ir=%d, ppg_red=%d, x=%d, y=%d, z=%d", i, adc_param, \
					  ir_ppg_data&0xffffff, red_ppg_data&0xffffff, \
					  vc921x_gsensor_data.xData[i], vc921x_gsensor_data.yData[i], vc921x_gsensor_data.zData[i]);
	}
	VCARE_DBG_LOG("ALGO-SPO2[%d][%f]", (unsigned short int)spo2Value, spo2CalValue);
	return spo2Value;
}

/********************************************************************************************************
 * 温度功能部分，需要进行对数运算，必须包含math库
 ********************************************************************************************************/
#include "math.h"
/* fix Rref = 10K R */
#define REF_R 10
/* NTC parameter */
#define NTC_B 3380
#define NTC_T (273.15f + 25) /* 25摄氏度下的绝对温度 */
#define NTC_R 10			 /* 10K */
/* vc921x parameter */
const unsigned char vc921x_temperature_current[] = {0, 2, 4, 8, 12, 16, 20, 24};
static signed short int get_ntc_temperature(float ntc_value)
{
	signed short int temperature = 0;
	float tmp = 0.0f;
	tmp = 1 / (1 / NTC_T + (log(ntc_value / NTC_R) / NTC_B)) - 273.15f;
	temperature = (signed short int)(tmp * 10);
	VCARE_DBG_LOG("[CALC_TMP]=%d(%4.2f)", temperature, tmp);
	return temperature;
}
static void vc921x_temperature_ntc_calculate(vcare_ppg_device_t *pdev)
{
	unsigned char ext_I = 0;
	float ext_R = 0.0f;
	vc921x_sample_info_t *presult_t = (vc921x_sample_info_t *)pdev->result;
	if(presult_t->extra_result.tempslot1_enwork && presult_t->extra_result.temp1_data && presult_t->extra_result.tempref_data )
	{
		/* 采样值转换为电阻值 */
		ext_I = vc921x_temperature_current[presult_t->extra_result.tempslot1_setcur];
		if (0 != ext_I)
		{
			ext_R = (float)(20 * REF_R * presult_t->extra_result.temp1_data) / (float)(presult_t->extra_result.tempref_data * ext_I);
			VCARE_DBG_LOG("ext_R=%f", ext_R);
			pdev->temperature1 = get_ntc_temperature(ext_R);
		}
	}
}

/*********************************************************************************************************
 * USER_API
 ********************************************************************************************************/
/*
!!!只针对[心率/摘配带]模式，其他模式均为自适应固定时间fifo时间，注意修改之前需要确认在使用的配置模式下，fifo不会溢出，否则将无法正确获取数据
if( vc921x_PS_WORK_FAST_FREQUENCY==1 ) (ms)
{ps=12.5hz: fifotime=800,720,640,560...80}
else
{ps=5hz:    fifotime=1000,800,600,400,200}
*/
/****************************************************************************
 * @description: 初始化IC并启动工作
 * @param {InitParamTypeDef} *pinitconfig
 * @return {*}
 ****************************************************************************/
void vc921x_usr_device_init( InitParamTypeDef *pinitconfig )
{
	int algo_confirm_ret=0;
	unsigned short int ppgdiv = 0;
	unsigned char psdiv = 0;
	unsigned char fifodiv = 0;
	unsigned char dropdiv =20; /* drop_sta:ps_freq = ppg_hz/drop_div */
	unsigned char frequency=25; /* default frequency=25hz */
	/* ppg_freq=20K/ppgdiv, ps_freq=ppg_freq/psdiv, fifodiv=psfreq/fifodiv
	 *  fifo_max=192byte. The amount of byte by once sampling must not be greater than fifo_max(192bytes).
	 */
	extern unsigned short int VC921x_CFG_MCU_TICK_FREQUENCY; /* mcu tick frequency parameter */
	extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_HOLD; /* factory calibration parameter-hold */
	extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_DROP; /* factory calibration parameter-drop */
	VC921x_CFG_MCU_TICK_FREQUENCY=32768;
	VC921x_WEAR_PARAM_BIO_ABS_HOLD=150; /* save_diff*8/10 */
	VC921x_WEAR_PARAM_BIO_ABS_DROP=100; /* save_diff*5/10 */

	switch (pinitconfig->work_mode)
	{
	case WORK_MODE_HR:
	case WORK_MODE_SPO2:
	case WORK_MODE_WEAR:
	case WORK_MODE_FACTORY0:
	case WORK_MODE_FACTORY1:
	case WORK_MODE_UNDEFINED:
	case WORK_MODE_HRSPO2:
		frequency=25;
		break;
	case WORK_MODE_STRESS:
		frequency=50;
		break;
	case WORK_MODE_HRV:
	case WORK_MODE_BLOODPRESSURE:
		frequency=100;
		break;
	default:
		break;
	}
	ppgdiv = 20000 / frequency; /* ppg_freq = frequency */
#if (VC921x_PS_WORK_FREQUENCY_CONFIG==1)
	psdiv = pinitconfig->sampling_gap_time*25/1000; /* 520ms ~ ps_div=13, fifo_div=1, 注意设置初始化参数的时间时，要估算一次fifo长度和fifo总长度的关系 */
	fifodiv = 1;
	if( WORK_MODE_FACTORY0==pinitconfig->work_mode || WORK_MODE_FACTORY1==pinitconfig->work_mode )
	{
		frequency=50;
		ppgdiv = 20000 / frequency;
		psdiv = pinitconfig->sampling_gap_time*25/1000; /* 注意：别修改psdiv，在有活体的配置里面，会影响活体的时间参数.所以此处通过提高一倍ppg频率，进而加快FAT模式的中断数据更新 */
		fifodiv=1; 
	}
#elif( VC921x_PS_WORK_FREQUENCY_CONFIG==0 ) /* ps=5hz */
	dropdiv =20;
	if (frequency == 25)
	{
		psdiv = 5;
		fifodiv = 4; /* ppg=25hz, psbio=5hz, fifo=1.25hz,fifotime=800ms */
		if( WORK_MODE_SPO2==pinitconfig->work_mode ) 
		{
			fifodiv=2;
		}
	}
	else if (frequency == 50)
	{
		psdiv = 10;
		fifodiv = 2; /* ppg=50hz, psbio=5hz, fifo=2.5hz,fifotime=400ms */
	}
	else if (frequency == 100)
	{
		psdiv = 20;
		fifodiv = 1; /* ppg=100hz, psbio=5hz, fifo=5hz, fifotime=200ms */
	}
	if( WORK_MODE_HR==pinitconfig->work_mode || WORK_MODE_WEAR==pinitconfig->work_mode )
	{
		fifodiv = pinitconfig->sampling_gap_time*50/10000;
	}
	if( WORK_MODE_HRSPO2==pinitconfig->work_mode ) 
	{
		fifodiv=2;
	}
	if( WORK_MODE_FACTORY0==pinitconfig->work_mode || WORK_MODE_FACTORY1==pinitconfig->work_mode )
	{
		dropdiv = psdiv;
		fifodiv=1; 
	}
#endif
	/* 先初始化启动心率芯片 */
	if( vc921x_dev.workmode != (work_mode)pinitconfig->work_mode || vc921x_dev.heart_algo_mode != pinitconfig->hr_algo_mode ) /* 切换模式时清除测试结果 */
	{
		vc921x_dev.workmode = (work_mode)pinitconfig->work_mode;
		vc921x_dev.heart_algo_mode = pinitconfig->hr_algo_mode;
		/* 如果需要保持测试值，比如24h的心率模式，初始化时则不清除记录值心率值，避免初始化后出现一段为0的情况 */
		vc921x_dev.heart_rate = 0;
		vc921x_dev.stress=0;
		vc921x_dev.hrv = 0;
		vc921x_dev.spo2 = 0;
		vc921x_dev.blood_pressure=0;
		vc921x_dev.ecg=0;
	}
	vc921x_drv_init_start_work(&vc921x_dev, pinitconfig->work_mode, ppgdiv, psdiv, fifodiv, dropdiv);
	vc921x_dev.dev_work_status = 1;
	/****** algo_identify_init ******/
	//algo_confirm_ret = Algo_Confirm_init( RtkWristbandSys.SecondCountRTC ); //1704038400
#ifdef HRV_Switch_control
	if (get_working_device() == TAG_HRV || get_working_device() == TAG_PRESSURE || get_working_device() == TAG_RRI) {
		HRVStartInit();
	}
#endif
	Algo_Init();
	spo2AlgoInit_16bit();
	/* timer */
	#if 0
	extern void simulate_timer_reset(unsigned int set_time_ms);
	unsigned short timer_set_ms=(1000/frequency)*psdiv*fifodiv;
	simulate_timer_reset( timer_set_ms );
	#endif
	VCARE_DBG_LOG("work_mode=%d,algo_confirm=%d", pinitconfig->work_mode, algo_confirm_ret );
}

/****************************************************************************
 * @description: 获取IC及驱动相关参数
 * @param {unsigned char} *pchip_id
 * @param {unsigned char} *pvers_id
 * @param {char} *
 * @param {char} *
 * @return {*}
 ****************************************************************************/
void vc921x_usr_get_dev_info(unsigned char *pchip_id, unsigned char *pvers_id, char **drv_name, char **dev_name)
{
	/* pchip_id=0x24, pvers_id=0x10... */
	vc921x_drv_get_hwsw_infomation(drv_name, pchip_id, pvers_id);
}
/****************************************************************************
 * @description: 开始工作
 * @return {*}
 ****************************************************************************/
void vc921x_usr_start_work(void)
{
	vc921x_drv_wakeup_work(&vc921x_dev);
	vc921x_dev.dev_work_status = 1;
}
/****************************************************************************
 * @description: 停止工作
 * @return {*}
 ****************************************************************************/
void vc921x_usr_stop_work(void)
{
	vc921x_drv_sleep_work(&vc921x_dev);
	vc921x_dev.dev_work_status = 0;
}
/****************************************************************************
 * @description: 软复位
 * @return {*}
 ****************************************************************************/
void vc921x_usr_soft_reset(void)
{
	vc921x_drv_software_reset(&vc921x_dev);
	vc921x_dev.dev_work_status = 0;
}
/****************************************************************************
 * @description: 活体IC参数重置校准
 * @return {*}
 ****************************************************************************/
void vc921x_usr_reset_bio_param(void)
{
	vc921x_drv_clear_reset_bio_param(&vc921x_dev);
}
/****************************************************************************
 * @description: 获取佩戴状态
 * @return {*}
 ****************************************************************************/
int vc921x_usr_get_wear_status(void)
{
	if (WEAR_STA_HOLD == vc921x_dev.wear)
	{
		return 1;
	}
	return 0;
}
/****************************************************************************
 * @description: 定时器校验当前IC状态,如果发生异常，则重启LDO后初始化
 * @return {*}
 ****************************************************************************/
void vc921x_usr_check_temperature_abnormal(void)
{
	unsigned char check_same_ret = 0, check_freq_ret = 0, check_temp_ret = 0;
	unsigned short check_cnt1 = 0, check_cnt2 = 0;
	check_same_ret = vc921x_drv_read_check_temperature_abnormal(&vc921x_dev, &check_freq_ret, &check_temp_ret, &check_cnt1, &check_cnt2);
	vc921x_temperature_ntc_calculate(&vc921x_dev);
	vc921x_sample_info_t *result_info = (vc921x_sample_info_t *)vc921x_dev.result;
	VCARE_DBG_LOG("status(%d),psbio_0(%d,%d),cnt=%d,%d,same_ret=%d,freq_ret=%d,temp_ret=%d, temp_ext=%d",vc921x_dev.dev_work_status, 
	result_info->slot_result[2].u.ps_data, result_info->extra_result.bioext_data, check_cnt1, check_cnt2, 
	check_same_ret, check_freq_ret, check_temp_ret, vc921x_dev.temperature1);
	
	if (1 == vc921x_dev.dev_work_status &&															/* IC处于工作状态 */
		((result_info->slot_result[2].u.ps_data==0 && (result_info->extra_result.bioext_data==0&&result_info->extra_result.bioext_enwork)) /* ps和bio同时异常，或者RCOSC异常 */
		 || (check_cnt1 == 0 && check_cnt2 == 0) 
		 || (1 == check_same_ret)							/* bio-cnt其中之一已经不再变化 */
		 || (1 == check_freq_ret)																	/* 频率温度异常 */
		 || (1 == check_temp_ret)																	/* 内部温度异常 */
		 || vc921x_dev.temperature1 >= 600))														/* NTC温度异常，如果硬件NC则会固定250 */
	{
		/* 1.close ldo, 2.delay(200ms), 3.open ldo, 4.delay(10ms), 5.init_dev */
		//extern void vcare_ldo_power_ctrl(unsigned char onoff);
		//vcare_ldo_power_ctrl(0);
		//platform_delay_ms(200);
		//vcare_ldo_power_ctrl(1);
		//platform_delay_ms(10);
		//vc921x_drv_init_start_work(&vc921x_dev, vc921x_dev.workmode, result_info->ppg_div, result_info->ps_div, result_info->fifo_div, result_info->drop_div);
	}
}

void vc921x_usr_get_sample_data(Vc921xAlgoDataTypeDef *data, unsigned char heart_algo_mode, unsigned char spo2_algo_mode)
{
	unsigned short int ppg_num = 0;
	unsigned short int gsensor_num = 0;
	vc921x_sample_info_t *sample_result_info_ptr = (vc921x_sample_info_t *)vc921x_dev.result;
	if( !vc921x_dev.dev_work_status ) return;
	VCARE_DBG_LOG("------------------");
	vc921x_dev.heart_algo_mode = heart_algo_mode;
	vc921x_dev.spo2_algo_mode = spo2_algo_mode;
	vc921x_drv_get_result_handler(&vc921x_dev);
	vc921x_dev.wear = vc921x_drv_get_wear_status(&vc921x_dev);
	set_touch_result(vc921x_dev.wear == WEAR_STA_HOLD ? 1 : 0);
	data->ppg_data = (void *)&vc921x_dev;

	if (vc921x_drv_is_ps_event(&vc921x_dev) || vc921x_drv_is_fifo_event(&vc921x_dev))
	{
		//disp_data.wear_sta = vc921x_dev.wear;
		//disp_data.disp_bio_val = sample_result_info_ptr->extra_result.bioext_data;
		//disp_data.disp_bio_abs = sample_result_info_ptr->extra_result.bioabs_calc;
		//VCARE_DBG_LOG("bio_absgap=%d, bioext=%d", disp_data.disp_bio_abs, disp_data.disp_bio_val );
	}
	switch (vc921x_dev.workmode)
	{
	case WORK_MODE_HR:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			data->gsensor_data = (void *)&vc921x_gsensor_data;
			data->gsensor_num = gsensor_num;

			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_SPO2:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[1].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			data->gsensor_data = (void *)&vc921x_gsensor_data;
			data->gsensor_num = gsensor_num;
			//disp_data.spo2_val = vc921x_dev.spo2;
		}
		break;
	case WORK_MODE_HRV:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			data->gsensor_data = (void *)&vc921x_gsensor_data;
			data->gsensor_num = gsensor_num;
		}
		break;
	case WORK_MODE_STRESS:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			data->gsensor_data = (void *)&vc921x_gsensor_data;
			data->gsensor_num = gsensor_num;
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_BLOODPRESSURE:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			data->gsensor_data = (void *)&vc921x_gsensor_data;
			data->gsensor_num = gsensor_num;
		}
		break;
	case WORK_MODE_WEAR:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			data->gsensor_data = (void *)&vc921x_gsensor_data;
			data->gsensor_num = gsensor_num;

			//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, sample_result_info_ptr->slot_result[2].ppg_num);
		}
		break;
	case WORK_MODE_TEMPERATURE:
		vc921x_temperature_ntc_calculate(&vc921x_dev);
		//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, 1);
		//disp_data.temperature_value0 = vc921x_dev.temperature0;
		//disp_data.temperature_value1 = vc921x_dev.temperature1;
		break;
	case WORK_MODE_FACTORY0:
        VCARE_DBG_LOG("workmode:%d, gImx:%d, gPre:%d, rImx:%d, rPre:%d, ps:%d..\n", vc921x_dev.workmode, \
                                sample_result_info_ptr->slot_result[0].slot_current, \
                                sample_result_info_ptr->slot_result[0].u.pre_data, \
                                sample_result_info_ptr->slot_result[1].slot_current, \
                                sample_result_info_ptr->slot_result[1].u.pre_data, \
                                sample_result_info_ptr->slot_result[2].u.ps_data);
        VCARE_DBG_LOG("workmode:%d, bioext_data:%d, ps:%d, pre:%d, imx:%d.\n", vc921x_dev.workmode, \
                                sample_result_info_ptr->extra_result.bioext_data, \
                                sample_result_info_ptr->slot_result[2].u.ps_data, \
                                sample_result_info_ptr->slot_result[0].u.pre_data, \
                                sample_result_info_ptr->slot_result[0].slot_current);
        hr_sensor_result[0] = (uint8_t)(sample_result_info_ptr->slot_result[0].u.pre_data);    //绿灯漏光
        hr_sensor_result[1] = (uint8_t)(sample_result_info_ptr->slot_result[0].slot_current);  //绿灯电流
        hr_sensor_result[2] = (uint8_t)(sample_result_info_ptr->slot_result[2].u.ps_data);     //红外
        hr_sensor_result[3] = (uint8_t)(sample_result_info_ptr->extra_result.bioext_data);
        hr_sensor_result[4] = (uint8_t)(sample_result_info_ptr->extra_result.bioext_data >> 8);
		//disp_data.gImx = sample_result_info_ptr->slot_result[0].slot_current;
		//disp_data.gPre = sample_result_info_ptr->slot_result[0].u.pre_data;
		//disp_data.rImx = sample_result_info_ptr->slot_result[1].slot_current;
		//disp_data.rPre = sample_result_info_ptr->slot_result[1].u.pre_data;
		//disp_data.ps = sample_result_info_ptr->slot_result[2].u.ps_data;
		break;
	case WORK_MODE_FACTORY1:
		//disp_data.iImx = sample_result_info_ptr->slot_result[0].slot_current;
		//disp_data.iPre = sample_result_info_ptr->slot_result[0].u.pre_data;
		//disp_data.rImx = sample_result_info_ptr->slot_result[1].slot_current;
		//disp_data.rPre = sample_result_info_ptr->slot_result[1].u.pre_data;
		break;
	case WORK_MODE_HRSPO2:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			data->gsensor_data = (void *)&vc921x_gsensor_data;
			data->gsensor_num = gsensor_num;
			//disp_data.spo2_val = vc921x_dev.spo2;
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_UNDEFINED:
		break;
	default:
		break;
	}
#if 0
	/* 同步处理数据，清理fifo_buffer内存，为下次采样做准备 */
	vc921x_drv_finished_sync(&vc921x_dev);
#endif
}

extern void vc921x_send_orginal_data(vcare_ppg_device_t *pdev, gsensor_axes *pgsensor, unsigned char ppgsize);

/****************************************************************************
 * @description: 中断事件处理事件
 * @param {unsigned char} heart_algo_mode
 * @param {unsigned char} spo2_algo_mode
 * @return {*}
 ****************************************************************************/
void vc921x_usr_process_device_handler(Vc921xAlgoDataTypeDef *data)
{
	vc921x_sample_info_t *sample_result_info_ptr = (vc921x_sample_info_t *)vc921x_dev.result;
	unsigned short int ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
	unsigned short int gsensor_num = data->gsensor_num;

	switch (vc921x_dev.workmode)
	{
	case WORK_MODE_HR:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			if (gsensor_num)
			{
				vc921x_gsensor_actuating_quantity(vc921x_gsensor_data.xData[0], vc921x_gsensor_data.yData[0], vc921x_gsensor_data.zData[0]);
			}
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{
				vc921x_dev.heart_rate = vc921x_heart_rate_calculate(&vc921x_dev, 0);
				set_hr_result(vc921x_dev.heart_rate);
				vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{
				vc921x_dev.heart_rate = 0;
				vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, (ppg_num?ppg_num:1) );
				Algo_Init();
#ifdef HRV_Switch_control
				if (get_working_device() == TAG_HRV || get_working_device() == TAG_PRESSURE || get_working_device() == TAG_RRI) {
					HRVStartInit();
				}
#endif
			}
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_SPO2:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{
				vc921x_dev.spo2 = vc921x_spo2_calculate(&vc921x_dev, 1, 0);
				set_spo2_result(vc921x_dev.spo2);
				vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{
				vc921x_dev.spo2 = 0;
				spo2AlgoInit_16bit();
			}
			//disp_data.spo2_val = vc921x_dev.spo2;
		}
		break;
	case WORK_MODE_HRV:
	case WORK_MODE_STRESS:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			if (gsensor_num)
			{
				vc921x_gsensor_actuating_quantity(vc921x_gsensor_data.xData[0], vc921x_gsensor_data.yData[0], vc921x_gsensor_data.zData[0]);
			}
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{
				vc921x_dev.heart_rate = vc921x_heart_rate_calculate(&vc921x_dev, 0);
				set_hr_result(vc921x_dev.heart_rate);
				vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{
				vc921x_dev.heart_rate = 0;
				vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, (ppg_num?ppg_num:1) );
				Algo_Init();
#ifdef HRV_Switch_control
				HRVStartInit();
#endif
			}
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
#if 0
	case WORK_MODE_HRV:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{ /*wear is hold,call_algo_func*/
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{ /*wear is drop,clear_algo_data*/
			}
		}
		break;
	case WORK_MODE_STRESS:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{ /*wear is hold,call_algo_func*/
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{ /*wear is drop,clear_algo_data*/
			}
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
#endif
	case WORK_MODE_BLOODPRESSURE:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{ /*wear is hold,call_algo_func*/
				vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{ /*wear is drop,clear_algo_data*/
			}
		}
		break;
	case WORK_MODE_WEAR:
		if (gsensor_num)
		{
			vc921x_gsensor_actuating_quantity(vc921x_gsensor_data.xData[0], vc921x_gsensor_data.yData[0], vc921x_gsensor_data.zData[0]);
		}
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, sample_result_info_ptr->slot_result[2].ppg_num);
		}
		break;
	case WORK_MODE_TEMPERATURE:
		vc921x_temperature_ntc_calculate(&vc921x_dev);
		//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, 1);
		//disp_data.temperature_value0 = vc921x_dev.temperature0;
		//disp_data.temperature_value1 = vc921x_dev.temperature1;
		break;
	case WORK_MODE_FACTORY0:
		//disp_data.gImx = sample_result_info_ptr->slot_result[0].slot_current;
		//disp_data.gPre = sample_result_info_ptr->slot_result[0].u.pre_data;
		//disp_data.rImx = sample_result_info_ptr->slot_result[1].slot_current;
		//disp_data.rPre = sample_result_info_ptr->slot_result[1].u.pre_data;
		//disp_data.ps = sample_result_info_ptr->slot_result[2].u.ps_data;
		break;
	case WORK_MODE_FACTORY1:
		//disp_data.iImx = sample_result_info_ptr->slot_result[0].slot_current;
		//disp_data.iPre = sample_result_info_ptr->slot_result[0].u.pre_data;
		//disp_data.rImx = sample_result_info_ptr->slot_result[1].slot_current;
		//disp_data.rPre = sample_result_info_ptr->slot_result[1].u.pre_data;
		break;
	case WORK_MODE_HRSPO2:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{
				vc921x_dev.heart_rate = vc921x_heart_rate_calculate(&vc921x_dev, 0);
				vc921x_dev.spo2 = vc921x_spo2_calculate(&vc921x_dev, 1, 2);
				vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{
				vc921x_dev.spo2 = 0;
				spo2AlgoInit_16bit();
				vc921x_dev.heart_rate = 0;
				Algo_Init();
			}
			//disp_data.spo2_val = vc921x_dev.spo2;
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_UNDEFINED:
		break;
	default:
		break;
	}
	/* 同步处理数据，清理fifo_buffer内存，为下次采样做准备 */
	vc921x_drv_finished_sync(&vc921x_dev);
}

int vc921x_usr_set_calibration_data(void *data)
{
    if (!data) {
        return -1;
    }

    Hr_Sensor_Calibration_Data *cal_data = (Hr_Sensor_Calibration_Data *)data;

    return vc921x_drv_calc_wear_param_bio_delta(cal_data->difdata, cal_data->difdata2);
}

#if 0
/****************************************************************************
 * @description: 中断事件处理事件
 * @param {unsigned char} heart_algo_mode
 * @param {unsigned char} spo2_algo_mode
 * @return {*}
 ****************************************************************************/
void vc921x_usr_device_handler( unsigned char heart_algo_mode, unsigned char spo2_algo_mode )
{
	unsigned short int ppg_num = 0;
	unsigned short int gsensor_num = 0;
	vc921x_sample_info_t *sample_result_info_ptr = (vc921x_sample_info_t *)vc921x_dev.result;
	if( !vc921x_dev.dev_work_status ) return;
	VCARE_DBG_LOG("------------------");
	vc921x_dev.heart_algo_mode = heart_algo_mode;
	vc921x_dev.spo2_algo_mode = spo2_algo_mode;
	vc921x_drv_get_result_handler(&vc921x_dev);
	vc921x_dev.wear = vc921x_drv_get_wear_status(&vc921x_dev);
	if (vc921x_drv_is_ps_event(&vc921x_dev) || vc921x_drv_is_fifo_event(&vc921x_dev))
	{
		//disp_data.wear_sta = vc921x_dev.wear;
		//disp_data.disp_bio_val = sample_result_info_ptr->extra_result.bioext_data;
		//disp_data.disp_bio_abs = sample_result_info_ptr->extra_result.bioabs_calc;
		//VCARE_DBG_LOG("bio_absgap=%d, bioext=%d", disp_data.disp_bio_abs, disp_data.disp_bio_val );
	}
	switch (vc921x_dev.workmode)
	{
	case WORK_MODE_HR:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			if (gsensor_num)
			{
				vc921x_gsensor_actuating_quantity(vc921x_gsensor_data.xData[0], vc921x_gsensor_data.yData[0], vc921x_gsensor_data.zData[0]);
			}
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{
				vc921x_dev.heart_rate = vc921x_heart_rate_calculate(&vc921x_dev, 0);
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{
				vc921x_dev.heart_rate = 0;
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, (ppg_num?ppg_num:1) );
				Algo_Init();
			}
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_SPO2:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[1].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{
				vc921x_dev.spo2 = vc921x_spo2_calculate(&vc921x_dev, 1, 0);
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{
				vc921x_dev.spo2 = 0;
				spo2AlgoInit_16bit();
			}
			//disp_data.spo2_val = vc921x_dev.spo2;
		}
		break;
	case WORK_MODE_HRV:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{ /*wear is hold,call_algo_func*/
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{ /*wear is drop,clear_algo_data*/
			}
		}
		break;
	case WORK_MODE_STRESS:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{ /*wear is hold,call_algo_func*/
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{ /*wear is drop,clear_algo_data*/
			}
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_BLOODPRESSURE:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{ /*wear is hold,call_algo_func*/
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{ /*wear is drop,clear_algo_data*/
			}
		}
		break;
	case WORK_MODE_WEAR:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			if (gsensor_num)
			{
				vc921x_gsensor_actuating_quantity(vc921x_gsensor_data.xData[0], vc921x_gsensor_data.yData[0], vc921x_gsensor_data.zData[0]);
			}
			//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, sample_result_info_ptr->slot_result[2].ppg_num);
		}
		break;
	case WORK_MODE_TEMPERATURE:
		vc921x_temperature_ntc_calculate(&vc921x_dev);
		//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, 1);
		//disp_data.temperature_value0 = vc921x_dev.temperature0;
		//disp_data.temperature_value1 = vc921x_dev.temperature1;
		break;
	case WORK_MODE_FACTORY0:
		//disp_data.gImx = sample_result_info_ptr->slot_result[0].slot_current;
		//disp_data.gPre = sample_result_info_ptr->slot_result[0].u.pre_data;
		//disp_data.rImx = sample_result_info_ptr->slot_result[1].slot_current;
		//disp_data.rPre = sample_result_info_ptr->slot_result[1].u.pre_data;
		//disp_data.ps = sample_result_info_ptr->slot_result[2].u.ps_data;
		break;
	case WORK_MODE_FACTORY1:
		//disp_data.iImx = sample_result_info_ptr->slot_result[0].slot_current;
		//disp_data.iPre = sample_result_info_ptr->slot_result[0].u.pre_data;
		//disp_data.rImx = sample_result_info_ptr->slot_result[1].slot_current;
		//disp_data.rPre = sample_result_info_ptr->slot_result[1].u.pre_data;
		break;
	case WORK_MODE_HRSPO2:
		if (vc921x_drv_is_fifo_event(&vc921x_dev))
		{
			ppg_num = sample_result_info_ptr->slot_result[0].ppg_num;
			if (ppg_num > 40)
				break;
			vc921x_get_board_gsensor_data(&gsensor_num, ppg_num);
			if (WEAR_STA_HOLD == vc921x_dev.wear)
			{
				vc921x_dev.heart_rate = vc921x_heart_rate_calculate(&vc921x_dev, 0);
				vc921x_dev.spo2 = vc921x_spo2_calculate(&vc921x_dev, 1, 2);
				//vc921x_send_orginal_data(&vc921x_dev, &vc921x_gsensor_data, ppg_num);
			}
			else
			{
				vc921x_dev.spo2 = 0;
				spo2AlgoInit_16bit();
				vc921x_dev.heart_rate = 0;
				Algo_Init();
			}
			//disp_data.spo2_val = vc921x_dev.spo2;
			//disp_data.hr_rate = vc921x_dev.heart_rate;
		}
		break;
	case WORK_MODE_UNDEFINED:
		break;
	default:
		break;
	}
	/* 同步处理数据，清理fifo_buffer内存，为下次采样做准备 */
	vc921x_drv_finished_sync(&vc921x_dev);
}
#endif
static const dev_ops vc921x_ops =
	{
		.dev_init = vc921x_usr_device_init,
		.get_dev_info = vc921x_usr_get_dev_info,
		.start_work = vc921x_usr_start_work,
		.stop_work = vc921x_usr_stop_work,
		.soft_reset = vc921x_usr_soft_reset,
		.get_events = NULL,
		.set_slot_enable = NULL,
		.reset_bio_param = vc921x_usr_reset_bio_param,
		.get_wear_status = vc921x_usr_get_wear_status,
//		.dev_irq_handler = vc921x_usr_device_handler,
		.dev_check_temp_error = vc921x_usr_check_temperature_abnormal,
};

vcare_ppg_device_t *get_vc921x_device(void)
{
	vc921x_dev.ops = &vc921x_ops;
	if (vc921x_drv_memroy_alloc())
	{
		return NULL;
	}
	return &vc921x_dev;
}

/************************************************************************
 * 以下为MCU外设初始化，任务调用
 *  example function task_demo_application
 ***********************************************************************/
#if 0
/* 系统头文件 */
#include "os_task.h"
//.....
/* 驱动头文件 */
#include "task_vcare_demo.h"
#include "vc921x_user_app.h"
/* 心率算法头文件 */
#include "algo.h"

#define DEMO_TASK_PRIORITY 2		  //!< Task priorities
#define DEMO_TASK_STACK_SIZE 1024 * 3 //!< Task stack size
void *demo_task_handle;				  //!< APP Task handle
void *demo_queue_handle;
static void board_init(void);
void task_demo_application(void *pvParameters)
{
	T_IO_MSG demo_msg;
	AlgoSportMode demo_heart_algo_mode = SPORT_TYPE_NORMAL;
	unsigned char demo_spo2_algo_mode = 0;
	InitParamTypeDef init_config={ 800, WORK_MODE_HR };
	vcare_ppg_device_t *ppg_dev = NULL;
	os_msg_queue_create(&demo_queue_handle, 0x10, sizeof(T_IO_MSG));
	/* 通过芯片固定的id寄存器去获取ID，辨别不同的ppg设备，并且获取对应的设备对象 */
	unsigned char id0=0,id1=0;
	i2c_read(0x00,&id0,1);
	i2c_read(0x01,&id1,1);
	if( id0==0x24)	/* id0=0x24 */
	{
		ppg_dev = get_vc921x_device();
	}
	if( ppg_dev )
	{
		board_init();
		init_config.work_mode = WORK_MODE_HR;
		//init_config.work_mode = WORK_MODE_SPO2;
		//init_config.work_mode = WORK_MODE_HRV;
		//init_config.work_mode = WORK_MODE_BLOODPRESSURE;
		//init_config.work_mode = WORK_MODE_WEAR;
		//init_config.work_mode = WORK_MODE_TEMPERATURE;
		//init_config.work_mode = WORK_MODE_FACTORY0;
		//init_config.work_mode = WORK_MODE_FACTORY1;
		ppg_dev->ops->dev_init( &init_config );
	}
	while (1)
	{
		if (os_msg_recv(demo_queue_handle, &demo_msg, 0xFFFFFFFF) == true)
		{
			switch (demo_msg.subtype)
			{
			case DEMO_MSG_VC_IRQ_EVENT:
				ppg_dev->ops->dev_irq_handler( demo_heart_algo_mode, demo_spo2_algo_mode );
				break;
			case DEMO_MSG_KEY_IRQ_EVENT:
				//调用初始化切换工作模式,调用ppg_dev->ops->dev_init(...)进行模式切换
				//demo_work_mode_switch();
				break;
			case DEMO_MSG_ERR_IRQ:
				ppg_device->ops->dev_check_temp_error(); /* 定时校验IC工作状态，并处理异常 */
				break;
			default:
				break;
			}
		}
	} /* while(1) */
}

void task_demo_creat(void)
{	
	//example app creat
	if (os_task_create(&demo_task_handle, "demo", task_demo_application, NULL, DEMO_TASK_STACK_SIZE, DEMO_TASK_PRIORITY) != true)
	{
		VCARE_DBG_ERR(" demo_task creat is failed\r\n ");
	}
}

#endif /* end of example function */
