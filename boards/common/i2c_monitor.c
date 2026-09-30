#include "i2c_monitor.h"
#include "sensor_board_api.h"

#ifdef SENSOR_I2C_ERR_STAT_ENABLE
/**********************************************************************************************************************************
 * 结构体中现在有9个成员变量，分别是下一行所示
 * i2c_index | i2c_addr | sensor_name | err_num | fifo_err_r_num | fifo_err_w_num | dma_err_r_num | dma_err_w_num | last_timestamp
 * i2c_index与i2c_addr可以确认具体是哪一个sensor。
 * err_num用来记录出现错误的次数。fifo_err_r_num用来记录fifo模式下的读错误。fifo_err_w_num用来记录fifo模式下的写错误。
 * dma_err_r_num用来记录dma模式下的读错误。dma_err_w_num用来记录dma模式下的写错误。last_timestamp用来记录最后1次出现错误的时间。
 * shell cmd命令显示的log效果如下所示
   i2c_index | sensor_name        |    err_num | fifo_err_r_num | fifo_err_w_num | dma_err_r_num | dma_err_w_num | last_time
   -----------------------------------------------------------------------------------------------------------------------------------
   0        | als_opt3001        |          1 |              1 |              0 |              0 |              0 | 2025- 9- 5 13:33:
   0        | als_stk3aex        |          0 |              0 |              0 |              0 |              0 | 1970- 1- 1 00:00:
   1        | baro_lps22hhtr     |          1 |              1 |              0 |              0 |              0 | 2025- 9- 5 13:33:
   1        | baro_msp110        |          0 |              0 |              0 |              0 |              0 | 1970- 1- 1 00:00:
   1        | temp_nst112        |          0 |              0 |              0 |              0 |              0 | 1970- 1- 1 00:00:
   1        | mag_qmc6308        |          2 |              2 |              0 |              0 |              0 | 2025- 9- 5 13:33:
   2        | hr_pah8151         |          0 |              0 |              0 |              0 |              0 | 1970- 1- 1 00:00:
   3        | ag_lsm6dsox        |          0 |              0 |              0 |              0 |              0 | 1970- 1- 1 00:00:
 ************************************************************************************************************************************/
static sensor_i2c_err_t sensor_i2c_err_map_table[] = {
#ifdef USE_ALS_SENSOR_OPT3001
    { ALS_SENSOR_I2C_INDEX, 0x45, "als_opt3001", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_ALS_SENSOR_STK31860
    { ALS_SENSOR_I2C_INDEX, 0x45, "als_stk31860", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_ALS_SENSOR_STK3AEX
    { ALS_SENSOR_I2C_INDEX, 0x48, "als_stk3aex", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_BARO_SENSOR_LPS22HHTR
    { BARO_SENSOR_I2C_INDEX, 0x5c, "baro_lps22hhtr", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_BARO_SENSOR_MSPC110
    { BARO_SENSOR_I2C_INDEX, 0x64, "baro_msp110", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_TPS_SENSOR_CT7117
    { TEMP_SENSOR_I2C_INDEX, 0x48, "temp_ct7117", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_TPS_SENSOR_NST112
    { TEMP_SENSOR_I2C_INDEX, 0x4A, "temp_nst112", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_MSENSOR_QMC6308
    { MSENSOR_I2C_INDEX, 0x2c, "mag_qmc6308", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_HR_SENSOR_PAH8112
    { HR_SENSOR_I2C_INDEX, 0x15, "hr_pah8112es", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_HR_SENSOR_PAH8151HU
    { HR_SENSOR_I2C_INDEX, 0x15, "hr_pah8151", 0, 0, 0, 0, 0, 0 },
#endif

#ifdef USE_GSENSOR_LSM6DSO
    { G_SENSOR_I2C_INDEX, 0x6A, "ag_lsm6dsox", 0, 0, 0, 0, 0, 0 },
#endif
};

static sensor_i2c_err_t *find_err_sensor(i2c_t i2c_index, uint8_t slave_addr)
{
    for (uint32_t i = 0; i < sizeof(sensor_i2c_err_map_table) / sizeof(sensor_i2c_err_map_table[0]); i++) {
        sensor_i2c_err_t *sensor = &sensor_i2c_err_map_table[i];

        if (sensor->i2c_index == i2c_index && sensor->slave_addr == slave_addr) {
            return sensor;
        }
    }

    return NULL;
}

static void print_time_from_today_sec_offset(uint32_t offset_seconds)
{
    sensor_rtc_time rtc_time;

    seconds_to_time(offset_seconds, &rtc_time);

    printf("%04u-%2u-%2u %02u:%02u:%02u", rtc_time.tm_year, rtc_time.tm_mon, rtc_time.tm_mday, rtc_time.tm_hour, rtc_time.tm_min, rtc_time.tm_sec);
}

void shell_cmd_dump_i2c_err(void)
{
    printf("i2c_index | %-18s | %10s | %s | %s | %s | %s | %s\n", "sensor_name", "err_num", "fifo_err_r_num", "fifo_err_w_num", "dma_err_r_num", "dma_err_w_num", "last_time");
    printf("-----------------------------------------------------------------------------------------------------------------------------------------------------------------\n");

    for (unsigned int i = 0; i < sizeof(sensor_i2c_err_map_table) / sizeof(sensor_i2c_err_map_table[0]); i++) {
        sensor_i2c_err_t *entry = &sensor_i2c_err_map_table[i];
        printf(" %-3d      | %-18s | %10u | %14u | %14u | %14u | %14u | ",
               entry->i2c_index,
               entry->sensor_name,
               entry->i2c_err_cnt,
               entry->fifo_err_read_cnt,
               entry->fifo_err_write_cnt,
               entry->dma_err_read_cnt,
               entry->dma_err_write_cnt);
        print_time_from_today_sec_offset(entry->i2c_err_last_timestamps);
        printf("\n");
    }
}

/*
 * flag = 0 表示i2c写操作
 * flag = 1 表示i2c读操作
 * len <= I2C_TX_FIFO_LEN选择fifo模式
 * len > I2C_TX_FIFO_LEN选择dma模式
 */
i2c_err_type_t get_i2c_err_type(uint8_t flag, uint8_t len)
{
    i2c_err_type_t type = UNKONWN_ERR;

    switch (flag) {
        case 0:
            if (len <= I2C_TX_FIFO_LEN) {
                type = FIFO_MODE_WRITE_ERR;
            }
            else {
                type = DMA_MODE_WRITE_ERR;
            }
            break;
        case 1:
            if (len <= I2C_TX_FIFO_LEN) {
                type = FIFO_MODE_READ_ERR;
            }
            else {
                type = DMA_MODE_READ_ERR;
            }
            break;
        default:
            break;
    }


    return type;
}

void record_i2c_err(i2c_t dev, uint8_t slave_addr, i2c_err_type_t type)
{
    sensor_i2c_err_t *err = find_err_sensor(dev, slave_addr);

    if (!err) {
        return;
    }
    err->i2c_err_cnt++;

    switch (type) {
        case FIFO_MODE_READ_ERR:
            err->fifo_err_read_cnt++;
            break;
        case FIFO_MODE_WRITE_ERR:
            err->fifo_err_write_cnt++;
            break;
        case DMA_MODE_READ_ERR:
            err->dma_err_read_cnt++;
            break;
        case DMA_MODE_WRITE_ERR:
            err->dma_err_write_cnt++;
            break;
        default:
            break;
    }
    err->i2c_err_last_timestamps = get_today_current_sec_timestamps();
}

#endif
