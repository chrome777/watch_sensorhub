#include "ct7117.h"
#include "temperature_sensor_list.h"

#ifdef USE_TPS_SENSOR_CT7117

#define CONFIG_16BIT 1

unsigned char zero_flag;
float ct7117_dot_value;

/*Size: 8 bytes for 24c02,16 bytes for 4K, 8K and 16K devices*/
int i2c_write_to_ct7117(unsigned char deviceaddr, unsigned char wordaddr, unsigned char *buf, unsigned char size)
{
    return sensor_i2c_write(ct7117_tpsensor.info->hardware_info->i2c_dev, deviceaddr, wordaddr, buf, size);
}

int i2c_read_from_ct7117(unsigned char deviceaddr, unsigned char word_addr, unsigned char *buf, unsigned char size)
{
    return sensor_i2c_read(ct7117_tpsensor.info->hardware_info->i2c_dev, deviceaddr, word_addr, buf, size);
}

unsigned char ct7117_crc(unsigned char *crcdata, unsigned char nbrOfBytes)
{
    unsigned char i = 0;
    unsigned char crc = 0;

    while (nbrOfBytes-- != 0) {
        for (i = 0x80; i != 0; i /= 2) {
            if ((crc & 0x80) != 0) {
                crc *= 2; crc ^= 0x07;
            }
            else {
                crc *= 2;
            }
            if ((*crcdata & i) != 0) {
                crc ^= 0x07;
            }
        }
        crcdata++;
    }

    return crc;
}

void ct7117_config_shutdown_mode(void)
{
    unsigned char Check_sum = 0;
    unsigned char CRC_Rdata[6] = { 0 };
    unsigned char CT7117_ID[3];

#ifdef CONFIG_16BIT
    i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 2);
    CT7117_ID[0] = 0x0;
    CT7117_ID[1] = 0x0;
    CT7117_ID[2] |= 0x01; /* shutdown mode*/

    CRC_Rdata[0] = CT7117_I2C_ADDR;
    CRC_Rdata[1] = 1;
    CRC_Rdata[2] = CT7117_ID[0];
    CRC_Rdata[3] = CT7117_ID[1];
    CRC_Rdata[4] = CT7117_ID[2];
    Check_sum = ct7117_crc(&CRC_Rdata[0], 5);
    CT7117_ID[2] = Check_sum;
    i2c_write_to_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 3);
    //I2C_Read_from_CT7117(CT7117_I2C_ADDR,0x01,&CT7117_ID[0],3);
#else
    i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 2);
    CT7117_ID[0] = 0x0;
    CT7117_ID[1] = 0x0;
    CT7117_ID[2] |= 0x01;   /* shutdown mode*/

    CT7117_ID[1] &= 0x7f;   /////   15 BIT

    CRC_Rdata[0] = CT7117_I2C_ADDR;
    CRC_Rdata[1] = 1;
    CRC_Rdata[2] = CT7117_ID[0];
    CRC_Rdata[3] = CT7117_ID[1];
    CRC_Rdata[4] = CT7117_ID[2];
    Check_sum = ct7117_crc(&CRC_Rdata[0], 5);
    CT7117_ID[2] = Check_sum;
    i2c_write_to_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 3);
#endif
}

/******************************************************************************************************/
/******************************************************************************************************/
void ct7117_config_pec(void)
{
    unsigned char Check_sum = 0;
    unsigned char CT7117_ID[3];
    unsigned char CRC_Rdata[6] = { 0 };

#ifdef CONFIG_16BIT
    i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 2);
    CT7117_ID[0] = 0x0;
    CT7117_ID[1] |= 0x08;//////16 BIT   WITH PEC

    CRC_Rdata[0] = CT7117_I2C_ADDR;
    CRC_Rdata[1] = 1;
    CRC_Rdata[2] = CT7117_ID[0];
    CRC_Rdata[3] = CT7117_ID[1];
    Check_sum = ct7117_crc(&CRC_Rdata[0], 4);
    CT7117_ID[2] = Check_sum;
    i2c_write_to_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 3);
    //I2C_Read_from_CT7117(CT7117_I2C_ADDR,0x01,&CT7117_ID[0],3);
#else
    i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 2);
    CT7117_ID[0] = 0x0;
    CT7117_ID[1] |= 0x08;   //////  PEC BIT

    CT7117_ID[1] &= 0x7f;   /////   15 BIT

    CRC_Rdata[0] = CT7117_I2C_ADDR;
    CRC_Rdata[1] = 1;
    CRC_Rdata[2] = CT7117_ID[0];
    CRC_Rdata[3] = CT7117_ID[1];
    Check_sum = ct7117_crc(&CRC_Rdata[0], 4);
    CT7117_ID[2] = Check_sum;
    i2c_write_to_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 3);
#endif
    //Delay_n_ms(1);
}

__attribute__ ((unused)) void read_ct7117_function_16bit_with_check(void)
{
    unsigned int temp_ct7117 = 0;
    unsigned char Check_PEC = 0;
    unsigned char CT7117_ARRAY[3];
    unsigned char CRC_Rdata[6] = { 0 };

    CRC_Rdata[0] = CT7117_I2C_ADDR;
    CRC_Rdata[1] = 0;
    CRC_Rdata[2] = CT7117_I2C_ADDR | 0x01;

    i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x0, &CT7117_ARRAY[0], 3);

    CRC_Rdata[3] = CT7117_ARRAY[0];
    CRC_Rdata[4] = CT7117_ARRAY[1];
    Check_PEC = ct7117_crc(&CRC_Rdata[0], 5);

    if (Check_PEC == CT7117_ARRAY[2]) {
        if (CT7117_ARRAY[0] & 0x80) {
            zero_flag = 1;
            temp_ct7117 = CT7117_ARRAY[0];
            temp_ct7117 <<= 8;
            temp_ct7117 += CT7117_ARRAY[1];
            temp_ct7117 = ~temp_ct7117;
            temp_ct7117 += 1;

            ct7117_dot_value = -(temp_ct7117 * 0.0078125);
        }
        else {
            temp_ct7117 = CT7117_ARRAY[0];
            temp_ct7117 <<= 8;
            temp_ct7117 += CT7117_ARRAY[1];
            ct7117_dot_value = temp_ct7117 * 0.0078125;
            zero_flag = 0;
        }
    }
    //Delay_n_ms(1);
}

__attribute__ ((unused)) void read_ct7117_function_15bit_with_check(void)
{
    unsigned int temp_ct7117 = 0;
    unsigned char high_byte, low_byte;
    unsigned char Check_PEC = 0;
    unsigned char CT7117_ARRAY[3];
    unsigned char CRC_Rdata[6] = { 0 };

    CRC_Rdata[0] = CT7117_I2C_ADDR;
    CRC_Rdata[1] = 0;
    CRC_Rdata[2] = CT7117_I2C_ADDR | 0x01;

    i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x0, &CT7117_ARRAY[0], 3);

    CRC_Rdata[3] = CT7117_ARRAY[0];
    CRC_Rdata[4] = CT7117_ARRAY[1];
    Check_PEC = ct7117_crc(&CRC_Rdata[0], 5);

    if (Check_PEC == CT7117_ARRAY[2]) {
        if (CT7117_ARRAY[0] & 0x80) {
            zero_flag = 1;
            temp_ct7117 = CT7117_ARRAY[0];
            temp_ct7117 <<= 8;
            temp_ct7117 += CT7117_ARRAY[1];
            temp_ct7117 = ~temp_ct7117;
            temp_ct7117 += 1;
            high_byte = (temp_ct7117 & 0xff00) >> 8;
            low_byte = (temp_ct7117 & 0x00ff);
            ct7117_dot_value = high_byte;
            ct7117_dot_value += (low_byte * 0.00390625);
            ct7117_dot_value = -ct7117_dot_value;
        }
        else {
            ct7117_dot_value = CT7117_ARRAY[0];
            ct7117_dot_value += ((CT7117_ARRAY[1]) >> 1) * 0.0078125;
            zero_flag = 0;
        }
    }
    //Delay_n_ms(1);
}

int read_ct7117_function_16bit(void)
{
    int ret = 0;
    unsigned int temp_ct7117 = 0;
    unsigned char CT7117_ARRAY[3];

    ret = i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x0, &CT7117_ARRAY[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read 0x0 error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    if (CT7117_ARRAY[0] & 0x80) {
        zero_flag = 1;
        temp_ct7117 = CT7117_ARRAY[0];
        temp_ct7117 <<= 8;
        temp_ct7117 += CT7117_ARRAY[1];
        temp_ct7117 = ~temp_ct7117;
        temp_ct7117 += 1;

        ct7117_dot_value = -(temp_ct7117 * 0.0078125);
    }
    else {
        temp_ct7117 = CT7117_ARRAY[0];
        temp_ct7117 <<= 8;
        temp_ct7117 += CT7117_ARRAY[1];
        ct7117_dot_value = temp_ct7117 * 0.0078125;
        zero_flag = 0;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "TEMP_raw: 0x%x, 0x%x, temp_ct7117: 0x%x, ct7117_dot_value:%f", CT7117_ARRAY[0], CT7117_ARRAY[1], temp_ct7117, ct7117_dot_value);

    return ret;
}

int read_ct7117_function_15bit(void)
{
    int16_t temp_ct7117 = 0;
    uint8_t high_byte, low_byte;
    int ret = 0;
    unsigned char CT7117_ARRAY[3];

    //I2C_Read_from_CT7117(CT7117_I2C_ADDR,0x07,&CT7117_ID[0],1);
    //I2C_Read_from_CT7117(CT7117_I2C_ADDR,0x02,&CT7117_ARRAY[0],2);

    ret = i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x0, &CT7117_ARRAY[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read 0x0 error ret = 0x%x", __func__, ret);

        return ret;
    }

    if (CT7117_ARRAY[0] & 0x80) {
        zero_flag = 1;
        temp_ct7117 = CT7117_ARRAY[0];
        temp_ct7117 <<= 8;
        temp_ct7117 += CT7117_ARRAY[1];
        temp_ct7117 = ~temp_ct7117;
        temp_ct7117 += 1;
        high_byte = (temp_ct7117 & 0xff00) >> 8;
        low_byte = (temp_ct7117 & 0x00ff);
        ct7117_dot_value = high_byte;
        ct7117_dot_value += (low_byte > 1) * 0.0078125;
        ct7117_dot_value = -ct7117_dot_value;
    }
    else {
        high_byte = CT7117_ARRAY[0];
        low_byte = CT7117_ARRAY[1];
        temp_ct7117 = high_byte << 8;
        temp_ct7117 += low_byte;
        temp_ct7117 >>= 1;
        ct7117_dot_value = temp_ct7117 * 0.0078125 * 2;
        zero_flag = 0;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "TEMP_raw: 0x%x, 0x%x, temp_ct7117: 0x%x, ct7117_dot_value:%.2f", CT7117_ARRAY[0], CT7117_ARRAY[1], temp_ct7117, ct7117_dot_value);
    //Delay_n_ms(1);
    return IOT_ERR_SUCCESS;
}

void ct7117_config_15bit(void)
{
    int ret = 0;
    unsigned char CT7117_ID[3];

    ret = i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read 0x01 error ret=0x%x", __func__, ret);

        return;
    }

    CT7117_ID[1] &= 0x7f;
    ret = i2c_write_to_ct7117(CT7117_I2C_ADDR, 0x01, &CT7117_ID[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write 0x01 error ret=0x%x", __func__, ret);

        return;
    }
    //I2C_Read_from_CT7117(CT7117_I2C_ADDR,0x07,&CT7117_ID[0],1); Read ID
    //Delay_n_ms(1);
}

static int ct7117_config_data_rate(uint8_t cr)
{
    uint8_t CT7117_CONF[2];
    int8_t ret = 0;

    ret = i2c_read_from_ct7117(CT7117_I2C_ADDR, CT7117_REG_CONFIG, CT7117_CONF, 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read CT7117_REG_CONFIG error ret=0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }
    CT7117_CONF[1] &= ~0x6;                         //Bit [2:1]
    CT7117_CONF[1] |= (cr << 1);
    ret = i2c_write_to_ct7117(CT7117_I2C_ADDR, CT7117_REG_CONFIG, CT7117_CONF, 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write CT7117_REG_CONFIG error ret=0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

/******************************************************************************************************/
/******************************************************************************************************/

static int32_t ct7117_read_data(SensorDevice *dev)
{
    int ret = 0;
    struct sensor_dat_point_t *dst_buf = NULL;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);
    dev->data_len = 0;

#ifdef CONFIG_16BIT
    ret = read_ct7117_function_16bit();
#else
    ct7117_config_15bit();
    ret = read_ct7117_function_15bit();
#endif
    if (ret) {
        return ret;
    }

    dst_buf->axis = SingleAxisSensorEvent;
#ifdef CONFIG_16BIT
    dst_buf->fdata = ct7117_dot_value;
#else
    dst_buf->fdata = ct7117_dot_value / 2;
#endif

    dev->data_len = 1;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "ct7117 ReadData,data = %f\n", dst_buf->fdata);

    return IOT_ERR_SUCCESS;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t ct7117_init(SensorDevice *dev)
{
    uint8_t PID;
    uint8_t count = 0;

    if (!dev) {
        goto error;
    }
    temperature_sensor_power_on(1);

retry:
    i2c_read_from_ct7117(CT7117_I2C_ADDR, 0x07, &PID, 1);

    if (PID != CT7117_CHIP_ID) {
        count++;

        if (count < 2) {
            goto retry;
        }

        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Chip ID: 0x%02X", PID);

    return IOT_ERR_SUCCESS;

error:
    temperature_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t ct7117_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = ct7117_read_data(dev);
            break;
        case SENSOR_FIFO_MODE:

            break;
        case SENSOR_ANYMOTION_INT:
            break;
        default:
            break;
    }

    return ret;
error:

    return ret;
}

static int32_t ct7117_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    //uint32_t max_odr = 0;
    //SensorItemInfo *node = NULL;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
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
            (void)arg;
#if 0
            SENSOR_LL_READ(dev->algo_list, node) {
                if ((node) && (node->odr > max_odr)) {
                    max_odr = node->odr;
                }
            }
            dev->info->odr = max_odr;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s set max odr = %d\n", __func__, max_odr);
#endif
            ret = ct7117_config_data_rate(CT7117_CR_08_00);

            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            ct7117_config_pec();
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            if (*(uint8_t *)arg) {
                temperature_sensor_power_on(1);
            }
            else {
                ct7117_config_shutdown_mode();
                temperature_sensor_power_on(0);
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
        case SENSOR_CTRL_EXEC_CALIBRATION:
            break;
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            temp_sensor_get_power_info(arg);
            break;
        default:
            break;
    }

    return ret;
}

static void ct7117_drv_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_irq_cb_set_flag(&ct7117_tpsensor);
}

static const SensorOps ct7117_ops = {
    .init = ct7117_init,
    .io_read_data = ct7117_io_read_data,
    .control = ct7117_control,
};

static const SensorHardWareInfo ct7117_hw_info = {
    .fifo_max = 10,
    .i2c_dev = TEMP_SENSOR_I2C_INDEX,
    .slave_addr = CT7117_I2C_ADDR,
    .chip_id = CT7117_CHIP_ID,
};

static SensorInfo ct7117_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &ct7117_hw_info,
};

SensorDevice ct7117_tpsensor = {
    .ops = &ct7117_ops,
    .name = "ct7117",
    .tag = TAG_TEMPERATURE,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_TEMPERATURE_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &ct7117_info,
    .polling_timer = NULL,
    .polling_period = 100,//ms
    .polling_timer_callback = ct7117_drv_timer_callback,
};

#endif
