#include "../hr_sensor_list.h"
#include "vc9202_common.h"
#include "vc9202_user.h"

#ifdef GSENSER_DATA
#include "da215s/da21x_gsensor.h"
#endif

#ifdef USE_HR_SENSOR_VC9202

static uint8_t vc9202_init_flag = 0;

static SensorTag vc9202_last_device = TAG_UNKNOW;

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;

static int heartrate_algo_result_register(void *cb)
{
    heartrate_algo_result_cb = (HeartRateAlgoResult_FUNC)cb;
    return 0;
}

static int32_t vc9202_get_raw_data(SensorDevice *dev)
{
    if (hr_sensor_power_flag & (1 << dev->tag)) {

        static AlgoDataTypeDef data;

        vc9202_drv_get_sampling_data(&data.ppg_data, &data.ppg_size);
        get_gsensor_data(&data.gsensor_data, &data.gsensor_size, data.ppg_size);

        dev->data_buf = (void *)&data;

        return 0;
    }

    return -1;
}

static void vc9202_algo_process(SensorType type, SensorDevice *dev)
{
    if (hr_sensor_power_flag & (1 << dev->tag)) {
        AlgoSportMode hr_alg_mode;
        unsigned char spo2_alg_mode = get_is_monitoring() ? 1 : 2;

        if (!sport_is_running()) {
            hr_alg_mode = SPORT_TYPE_NORMAL;
        }
        else {
            data_manager_sport_type_t sport_type = wt_get_sport_type();
            switch (sport_type) {
                case DATA_MANAGER_SPORT_TYPE_OUTDOOR_RUNNING:
                case DATA_MANAGER_SPORT_TYPE_INDOOR_RUNNING:
                case DATA_MANAGER_SPORT_TYPE_AUTO_RUNNING:
                    hr_alg_mode = SPORT_TYPE_RUNNING;
                    break;
                case DATA_MANAGER_SPORT_TYPE_OUTDOOR_BIKE:
                case DATA_MANAGER_SPORT_TYPE_AUTO_CYCLING:
                case DATA_MANAGER_SPORT_TYPE_INDOOR_CYCLING:
                    hr_alg_mode = SPORT_TYPE_RIDE_BIKE;
                    break;
                case DATA_MANAGER_SPORT_TYPE_ROPE_SKIPPING:
                    hr_alg_mode = SPORT_TYPE_JUMP_ROPE;
                    break;
                case DATA_MANAGER_SPORT_TYPE_AUTO_SWIMMING:
                case DATA_MANAGER_SPORT_TYPE_SWIMMING:
                    hr_alg_mode = SPORT_TYPE_SWIMMING;
                    break;
                case DATA_MANAGER_SPORT_TYPE_BADMINTON:
                    hr_alg_mode = SPORT_TYPE_BADMINTON;
                    break;
                case DATA_MANAGER_SPORT_TYPE_TABLETENNIS:
                    hr_alg_mode = SPORT_TYPE_TABLE_TENNIS;
                    break;
                case DATA_MANAGER_SPORT_TYPE_TENNIS:
                    hr_alg_mode = SPORT_TYPE_TENNIS;
                    break;
                case DATA_MANAGER_SPORT_TYPE_CLIMBING:
                    hr_alg_mode = SPORT_TYPE_CLIMBING;
                    break;
                case DATA_MANAGER_SPORT_TYPE_OUTDOOR_WALK:
                case DATA_MANAGER_SPORT_TYPE_AUTO_WALKING:
                    hr_alg_mode = SPORT_TYPE_WALKING;
                    break;
                case DATA_MANAGER_SPORT_TYPE_BASKETBALL:
                    hr_alg_mode = SPORT_TYPE_BASKETBALL;
                    break;
                case DATA_MANAGER_SPORT_TYPE_FOOTBALL:
                    hr_alg_mode = SPORT_TYPE_FOOTBALL;
                    break;
                case DATA_MANAGER_SPORT_TYPE_BASEBALL:
                    hr_alg_mode = SPORT_TYPE_BASEBALL;
                    break;
                case DATA_MANAGER_SPORT_TYPE_VOLLEYBALL:
                    hr_alg_mode = SPORT_TYPE_VOLLEYBALL;
                    break;
                case DATA_MANAGER_SPORT_TYPE_CRICKET:
                    hr_alg_mode = SPORT_TYPE_CRICKET;
                    break;
                case DATA_MANAGER_SPORT_TYPE_RUGBY:
                    hr_alg_mode = SPORT_TYPE_RUGBY;
                    break;
                case DATA_MANAGER_SPORT_TYPE_HOCKEY:
                    hr_alg_mode = SPORT_TYPE_HOCKEY;
                    break;
                case DATA_MANAGER_SPORT_TYPE_DANCE:
                    hr_alg_mode = SPORT_TYPE_DANCE;
                    break;
                case DATA_MANAGER_SPORT_TYPE_SPINNING:
                    hr_alg_mode = SPORT_TYPE_SPINNING;
                    break;
                case DATA_MANAGER_SPORT_TYPE_YOGA:
                    hr_alg_mode = SPORT_TYPE_YOGA;
                    break;
                case DATA_MANAGER_SPORT_TYPE_SITTINGPULLWODN:
                    hr_alg_mode = SPORT_TYPE_SIT_UP;
                    break;
                case DATA_MANAGER_SPORT_TYPE_TREASMILLRUNNING:
                    hr_alg_mode = SPORT_TYPE_TREADMILL;
                    break;
                case DATA_MANAGER_SPORT_TYPE_GYMNASTICS:
                    hr_alg_mode = SPORT_TYPE_GYMNASTICS;
                    break;
                case DATA_MANAGER_SPORT_TYPE_SAIBOAT:
                    hr_alg_mode = SPORT_TYPE_BOATING;
                    break;
                case DATA_MANAGER_SPORT_TYPE_JUMPING_JACK:
                    hr_alg_mode = SPORT_TYPE_JUMPING_JACK;
                    break;
                case DATA_MANAGER_SPORT_TYPE_FREE_WORKOUT:
                    hr_alg_mode = SPORT_TYPE_FREE_TRAINING;
                    break;
                default:
                    hr_alg_mode = SPORT_TYPE_RUNNING;
                    break;
            }
        }

        vc9202_usr_interrupt_handler(hr_alg_mode, spo2_alg_mode, dev);

        if (heartrate_algo_result_cb != NULL) {
            if (dev->tag == TAG_OFFBODY || is_valid_hr_result()) {
                heartrate_algo_result_cb(type, (void *)hr_sensor_result);
            }
        }
    }
}

static void vc9202_algo_stop(SensorType type)
{
    return;
}

static int32_t vc9202Close(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    vc9202_usr_stop_sampling();

    hr_sensor_power_flag &= ~(1 << dev->tag);

    vc9202_last_device = TAG_UNKNOW;

    return IOT_ERR_SUCCESS;
}

static int32_t vc9202Open(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    memset(hr_sensor_result, 0, sizeof(hr_sensor_result));

    //avoid no call close() when app exit.
    if (hr_sensor_power_flag && vc9202_last_device != dev->tag) {
        hr_sensor_power_flag |= (1 << dev->tag);
        vc9202Close(get_sensor_device(vc9202_last_device));
    }
    else if (hr_sensor_power_flag && vc9202_last_device == dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    InitParamTypeDef init_param;

    switch (dev->tag) {
        case TAG_HEART:
            init_param.work_mode = WORK_MODE_HR;
            break;
        case TAG_SPO2:
            init_param.work_mode = WORK_MODE_SPO2;
            break;
        case TAG_RRI:
            init_param.work_mode = WORK_MODE_HRV;
            break;
        default:
            init_param.work_mode = WORK_MODE_NONE;
            break;
    }

    if (init_param.work_mode == WORK_MODE_HRV) {
        init_param.sampling_gap_time = 10;    //rri 100Hz
    }
    else if (init_param.work_mode == WORK_MODE_STRESS) {
        init_param.sampling_gap_time = 1000;  //stress, 1s
    }
    else {
        init_param.sampling_gap_time = 400;
    }

    vc9202_usr_init(&init_param);

    set_cur_heart_rate_sensor(dev->tag);

    hr_sensor_power_flag |= (1 << dev->tag);
    vc9202_last_device = dev->tag;

    return IOT_ERR_SUCCESS;
}

static int32_t vc9202Init(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (vc9202_init_flag == 0) {
        unsigned char pchip_id, pvers_id;

        vc9202_usr_get_chip_id(&pchip_id, &pvers_id);

        if (pchip_id != VC9202_CHIP_ID) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "vc9002 read chip id[0x%x] error!", pchip_id);
            return IOT_ERR_S_FAILURE;
        }

        vc9202_init_flag = 1;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t vc9202Control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    uint32_t *param = (uint32_t *)arg;

    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_ODR:

            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_POWER:
            if (*param) {
                ret = vc9202Open(dev);
            }
            else {
                ret = vc9202Close(dev);
            }

            break;
        case SENSOR_CTRL_SELF_TEST:

            break;
        case SENSOR_CTRL_GET_INT_STATUS:

            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:

            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_ALGO_INIT:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            heartrate_algo_result_register(arg);
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            vc9202_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            vc9202_algo_stop(*(SensorType *)arg);
            break;
        case SENSOR_CTRL_GET_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            *((uint32_t *)arg) = dev->info->sensor_support_info;
            break;
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            get_hr_sensror_power_info(arg, hr_sensor_power_flag, dev->tag);
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps vc9202_ops = {
    .init = vc9202Init,
    .io_read_data = vc9202_get_raw_data,
    .control = vc9202Control,
};

static const SensorHardWareInfo vc9202_hw_info = {
    .i2c_dev = HR_SENSOR_I2C_INDEX,
    .slave_addr = VC9202_SLAVE_ADDR,
    .fifo_max = 0,
    .chip_id = VC9202_CHIP_ID,
    .pin_conf_index = 1,
    .gpio_irq_1 = HR_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
};

static SensorInfo vc9202_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_ANYMOTION_INT,
    .hardware_info = &vc9202_hw_info,
    .sensor_support_info = 0X0C3,    //bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode.
};

SensorDevice vc9202_hr = {
    .ops = &vc9202_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "vc9202",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRD_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9202_info,
};

SensorDevice vc9202_spo2 = {
    .ops = &vc9202_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_SPO2,
    .name = "vc9202",
    .irq_cb_flag = SENSOR_HR_SENSOR_SPO2_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9202_info,
};

SensorDevice vc9202_rri = {
    .ops = &vc9202_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_RRI,
    .name = "vc9202",
    .irq_cb_flag = SENSOR_HR_SENSOR_RRI_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9202_info,
};

SensorDevice vc9202_offbody = {
    .ops = &vc9202_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "vc9202",
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9202_info,
    .polling_timer = NULL,
};

#endif
