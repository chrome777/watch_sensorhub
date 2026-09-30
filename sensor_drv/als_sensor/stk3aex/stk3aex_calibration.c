#include "stk3aex_reg.h"

#ifdef USE_ALS_SENSOR_STK3AEX

#ifdef STK_ALS_CALI

static unsigned int STK_REG_WRITE(struct stk3aex_data *alps_data, unsigned char reg_addr, unsigned char data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_write(ALS_SENSOR_I2C_INDEX, alps_data->i2c_addr, reg_addr, &data, 1);

    return ret;
}

static unsigned int STK_REG_READ_BLOCK(struct stk3aex_data *alps_data, unsigned char reg_addr, unsigned int len, unsigned char *data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_read(ALS_SENSOR_I2C_INDEX, alps_data->i2c_addr, reg_addr, data, len);

    return ret;
}

int stk3aex_cali_als(struct stk3aex_data *alps_data, uint8_t *data)
{
    int ret = 0;

    switch (alps_data->cali_info.cali_status) {
        case STK3AEX_CALI_IDLE:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "idle");
            alps_data->cali_info.cali_failed_count = 0;
            alps_data->cali_info.cali_status = STK3AEX_CALI_RUNNING;

            if (alps_data->alsPowerOn) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "ALS already start skip enable");
                stk3aex_cali_als(alps_data, NULL);
            }
            else {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "ALS Start for Cali");
                STK_REG_WRITE(alps_data, STK_STATE_REG, STK_STATE_EN_ALS_MASK);
            }
            break;
        case STK3AEX_CALI_RUNNING:
            alps_data->cali_info.cali_status = STK3AEX_CALI_POLLING_STATUS;
            stk3aex_read_flag_value(alps_data);
            break;
        case STK3AEX_CALI_POLLING_STATUS:
            if (*data & STK_FLG_ALSDR_MASK) {
                alps_data->cali_info.cali_status = STK3AEX_CALI_AWAITING_SAMPLE;
                STK_REG_READ_BLOCK(alps_data, STK_DATA1_ALS_REG, 4, NULL);
            }
            else {
                alps_data->cali_info.cali_status = STK3AEX_CALI_RUNNING;
                stk3aex_cali_als(alps_data, NULL);
            }
            break;
        case STK3AEX_CALI_AWAITING_SAMPLE:
            alps_data->als_cali_data[0] = (data[0] << 8) | data[1];
            alps_data->als_cali_data[1] = (data[2] << 8) | data[3];
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "als_data[0] = %d als_data[1] = %d", alps_data->als_cali_data[0], alps_data->als_cali_data[1]);

            if (alps_data->als_cali_data[0] > 0) {
                alps_data->cali_info.cali_para.als_scale[0] = (uint32_t)(STK3AEX_ALS0_CALI_TARGET_LUX * 1000) / alps_data->als_cali_data[0];
                alps_data->cali_info.cali_para.als_version[0]++;
                alps_data->cali_info.cali_para.als_scale[1] = (uint32_t)(STK3AEX_ALS1_CALI_TARGET_LUX * 1000) / alps_data->als_cali_data[1];
                alps_data->cali_info.cali_para.als_version[1]++;
                alps_data->cali_info.cali_status = STK3AEX_CALI_DONE;
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "ALS0 scale = %d", (int)alps_data->cali_info.cali_para.als_scale[0]);
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "ALS1 scale = %d", (int)alps_data->cali_info.cali_para.als_scale[1]);
                stk3aex_get_alsps_state(alps_data);
            }
            else {
                alps_data->cali_info.cali_status = STK3AEX_CALI_RUNNING;
                alps_data->cali_info.cali_failed_count++;

                if (alps_data->cali_info.cali_failed_count >= 10) {
                    alps_data->cali_info.cali_status = STK3AEX_CALI_DONE;
                    stk3aex_get_alsps_state(alps_data);
                }
            }
            break;
        case STK3AEX_CALI_DONE:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "done");

            if (alps_data->cali_info.cali_failed_count < 10) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "STK3AEX_CALI_DONE: Success");
            }
            else {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "STK3AEX_CALI_DONE: Failed");
            }

            if (alps_data->alsPowerOn) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Exit ALS Cali");
            }
            else {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "ALS Stop from Cali");
                STK_REG_WRITE(alps_data, STK_STATE_REG, 0);
            }

            alps_data->cali_info.cali_status = STK3AEX_CALI_IDLE;
            break;
    }

    return ret;
}

#endif
#endif
