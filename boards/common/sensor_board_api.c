#include "sensor_board_api.h"
#include "i2c_monitor.h"

/* 用于动态设置sensorhub的debug log level */
static uint16_t sensor_log_level = SENSOR_LOG_GLOBAL_LEVEL;

/* set sensorhub的debug log level */
void set_sensor_log_level(uint16_t level)
{
    sensor_log_level = level;
}

/* get sensorhub的debug log level */
uint16_t get_sensor_log_level(void)
{
    return sensor_log_level;
}

/*
 * i2c fifo buffer size, 1 byte data needs 4 bytes buffer
 * the final size is: fifo_buffer_size = (<device write addr> + <register addr> + [device read addr] + <data>) * 4;
 * <device write addr> is required, takes 1 byte
 * <register addr> is required, takes 1 or 2 bytes based on its bit width
 * [device read addr] is optional, required when i2c does read operation, takes 1 byte
 * Shortly, the fifo buffer size greater than max data transmission size + 16bytes is always sufficient.
 * i2c3 is gsensor use lsm6dsox gsensor max fifo wm is 512,per data is 7 bytes, slave_w + reg_addr + slave_r + data = 3 + 512 * 7 = 3587 byte
 * sufficient fifo_buffer_size = (4 + 3584) * 4 = 14352
 */

#define I2C0_FIFO_SIZE  1024 //1024是指1024个u32， 共1024*4个字节。sasos的接口定义的buffer是u32的倍数。
#define I2C1_FIFO_SIZE  1024
#define I2C2_FIFO_SIZE  1024
#define I2C3_FIFO_SIZE  CACHELINE_ALIGN_UP(3600) /* lsm6dsox gsensor max fifo wm is 512,per data is 7 bytes, slave_w + reg_addr + slave_r + data */


//1024是指1024个u32， 是1024*4个字节。sasos的接口定义的buffer是u32的倍数。
#define I2C_FIFO_SIZE_OF_BYTES(size_of_u32)    ((size_of_u32) * 4)

/*
 * i2cX_fifo_buf 存放组包后的数据.
 */
static DECLARE_CACHELINE_BUFFER(i2c0_fifo_buf, I2C_FIFO_SIZE_OF_BYTES(I2C0_FIFO_SIZE));
static DECLARE_CACHELINE_BUFFER(i2c1_fifo_buf, I2C_FIFO_SIZE_OF_BYTES(I2C1_FIFO_SIZE));
static DECLARE_CACHELINE_BUFFER(i2c2_fifo_buf, I2C_FIFO_SIZE_OF_BYTES(I2C2_FIFO_SIZE));
static DECLARE_CACHELINE_BUFFER(i2c3_fifo_buf, I2C_FIFO_SIZE_OF_BYTES(I2C3_FIFO_SIZE));

static uint8_t *i2c_fifo_bufs[] = {
    i2c0_fifo_buf,
    i2c1_fifo_buf,
    i2c2_fifo_buf,
    i2c3_fifo_buf
};

static const size_t i2c_fifo_sizes[] = {
    I2C0_FIFO_SIZE,
    I2C1_FIFO_SIZE,
    I2C2_FIFO_SIZE,
    I2C3_FIFO_SIZE
};

#ifdef CONFIG_SENSOR_USE_SPI
/**********************************************************************************************************************
 * shub总共支持两路SPI，SPI0和SPI1
 * SHUB_GPIO_04  SHUB_SSP1_CLK
 * SHUB_GPIO_05  SHUB_SSP1_FRM
 * SHUB_GPIO_06  SHUB_SSP1_RXD
 * SHUB_GPIO_07  SHUB_SSP1_TXD

 * SHUB_GPIO_08  SHUB_SSP0_CLK
 * SHUB_GPIO_09  SHUB_SSP0_FRM
 * SHUB_GPIO_10  SHUB_SSP0_RXD
 * SHUB_GPIO_11  SHUB_SSP0_TXD
 * 其中三线制的pin组合为 SHUB_SSP0_CLK SHUB_SSP0_FRM CS。
 * 四线制的pin组合为 SHUB_SSP0_CLK SHUB_SSP0_RXD SHUB_SSP0_TXD CS
 ************************************************************************************************************************
 * eg: 在watchone evb的板子上进行SPI通信验证，从设备器件选择A+G sensor使用SPI1进行通信，片选信号CS为SHUB_GPIO_05。
 *     在选择三线模式的时候需要将SHUB_SSPx_FRM作为IO线。SHUB_SSPX_RXD和SHUB_SSPX_TXD将不再使用。
 ***********************************************************************************************************************
 */
void sensor_spi_cs_config(uint8_t tag)
{
    switch (tag) {
        case TAG_ACCEL:
        case TAG_GYRO:
            shub_drv_pin_cfg(SASOS_SHB_GPIO_05, Alt0, PullUp, EdgeNone, DrvStrDefault);  //CS
            sasos_gpio_init(SASOS_SHB_GPIO_05, GPIO_OUT);                                //sasos未将CS初始化的函数export出来
            break;
        default:
            break;
    }
}

void sensor_spi_init(sensor_spi_info_t *info)
{
    if (!info) {
        return;
    }

    switch (info->bus) {
        case SPI_BUS_SSP0:
        case SPI_BUS_SSP0_IRQ:
        case SPI_BUS_SSP0_POLL:
            shub_drv_pin_cfg(SASOS_SHB_GPIO_08, Alt1, PullUp, EdgeNone, DrvStrDefault);//CLK
            switch (info->wire_mode) {
                case SPI_3_WIRE_MODE:
                    shub_drv_pin_cfg(SASOS_SHB_GPIO_09, Alt1, PullUp, EdgeNone, DrvStrDefault);//FRM
                    break;
                case SPI_4_WIRE_MODE:
                    shub_drv_pin_cfg(SASOS_SHB_GPIO_10, Alt1, PullUp, EdgeNone, DrvStrDefault);  //RXD
                    shub_drv_pin_cfg(SASOS_SHB_GPIO_11, Alt1, PullUp, EdgeNone, DrvStrDefault);  //TXD
                    break;
                default:
                    break;
            }
            break;
        case SPI_BUS_SSP1:
        case SPI_BUS_SSP1_IRQ:
        case SPI_BUS_SSP1_POLL:
            shub_drv_pin_cfg(SASOS_SHB_GPIO_04, Alt1, PullUp, EdgeNone, DrvStrDefault);//CLK
            switch (info->wire_mode) {
                case SPI_3_WIRE_MODE:
                    shub_drv_pin_cfg(SASOS_SHB_GPIO_05, Alt1, PullUp, EdgeNone, DrvStrDefault);//FRM
                    break;
                case SPI_4_WIRE_MODE:
                    shub_drv_pin_cfg(SASOS_SHB_GPIO_06, Alt1, PullUp, EdgeNone, DrvStrDefault);  //RXD
                    shub_drv_pin_cfg(SASOS_SHB_GPIO_07, Alt1, PullUp, EdgeNone, DrvStrDefault);  //TXD
                    break;
                default:
                    break;
            }
            break;
        default:
            break;
    }
    sasos_spi_init(info->bus);
}

int sensor_spi_write(sensor_spi_info_t *info, uint8_t reg_addr, uint8_t *data, unsigned int len)
{
    int ret = 0;

    if ((!info) || (!data)) {
        return -1;
    }
    /* 虽然sasos_spi_transfer_regs的函数将cs作为参数传递但函数内部没有使用 */
    sasos_gpio_clear(info->cs);
    sasos_spi_acquire(info->bus, info->cs, info->work_mode, info->clk);
    ret = sasos_spi_transfer_regs(info->bus, info->cs, reg_addr, (void *)data, NULL, len);
    sasos_spi_release(info->bus);
    sasos_gpio_set(info->cs);
    return ret;
}

int sensor_spi_read(sensor_spi_info_t *info, uint8_t reg_addr, uint8_t *data, unsigned int len)
{
    int ret = 0;

    if ((!info) || (!data)) {
        return -1;
    }
    /* 虽然sasos_spi_transfer_regs的函数将cs作为参数传递但函数内部没有使用 */
    sasos_gpio_clear(info->cs);
    sasos_spi_acquire(info->bus, info->cs, info->work_mode, info->clk);
    reg_addr |= 0x80; /* gsensor spi rw bit需求，若后续有其他sensor要求不同，可在sensor_spi_info_t结构体增加成员变量进行区分 */
    ret = sasos_spi_transfer_regs(info->bus, info->cs, reg_addr, NULL, data, len);
    sasos_spi_release(info->bus);
    sasos_gpio_set(info->cs);
    return ret;
}
#endif

/**
 * @brief 复位 Sensor I2C 控制器及引脚配置。
 *
 * 用于 Sensor I2C 异常恢复。复位 I2C 控制器寄存器配置，并将 SCL/SDA
 * 引脚先切换至 Power Down 状态，再重新配置为 Strong Pull-up 状态，
 * 以恢复 I2C 控制器及总线引脚的正常工作状态。
 * gcc和心率不要直接调用这个函数，需要使用sensor_i2c_recovery函数，外面再加了一次sensor的锁
 * 注意：
 * 调用该函数前，外层禁止再次持有同一个 I2C mutex。
 * SASOS mutex 不支持同一任务重复持锁，否则可能导致死锁。
 *
 */
void sensor_i2c_reset(i2c_t dev)
{
    sasos_i2c_acquire(dev);

    sasos_i2c_reset(dev);

    sasos_i2c_release(dev);
}

/**
 * @brief 设置指定 Sensor I2C 的 SCL/SDA 引脚上下拉状态
 *
 * 函数内部会先获取对应 I2C mutex，避免在 I2C 传输过程中修改引脚状态。
 * pin_level = 1 时将 SCL/SDA 配置为 StrongPullUp，
 * pin_level = 0 时将 SCL/SDA 配置为 PullDown。
 * 配置完成后释放 I2C mutex。
 *
 * 注意：
 * 调用该函数前，外层禁止再次持有同一个 I2C mutex。
 * SASOS mutex 不支持同一任务重复持锁，否则可能导致死锁。
 *
 * @param dev:  I2C 控制器索引
 * @param pin_level: 1 表示强上拉，0 表示下拉
 */
void sensor_i2c_pin_set_level(i2c_t dev, uint8_t pin_level)
{
    sasos_i2c_acquire(dev);

    sasos_i2c_pin_set_level(dev, pin_level);

    sasos_i2c_release(dev);
}

/*
 * 函数内部会先获取对应 I2C mutex，
 * 注意：sasos_i2c_set_speed() 仅更新I2C速率配置，
 * 调用 sasos_i2c_reset() 重新初始化硬件，速率配置才会生效。
 * 后续修改I2C速率时，需要在set_speed之后调用reset。
 */
void sensor_i2c_set_speed(sasos_i2c_t dev)
{
    sasos_i2c_speed_t speed = I2C_SPEED_FAST;

    sasos_i2c_acquire(dev);

#ifdef SYS_I2C0_SPEED
    if (dev == SYS_I2C0) {
        speed = SYS_I2C0_SPEED;
    }
#endif

#ifdef SYS_I2C1_SPEED
    if (dev == SYS_I2C1) {
        speed = SYS_I2C1_SPEED;
    }
#endif

#ifdef SYS_I2C2_SPEED
    if (dev == SYS_I2C2) {
        speed = SYS_I2C2_SPEED;
    }
#endif

#ifdef SYS_I2C3_SPEED
    if (dev == SYS_I2C3) {
        speed = SYS_I2C3_SPEED;
    }
#endif

    sasos_i2c_set_speed(dev, speed);
    sasos_i2c_reset(dev);

    sasos_i2c_release(dev);
}

/**
 * @brief 初始化 Sensor I2C 接口。
 *
 * @note 本函数在整个系统运行期间只能调用一次，不允许重复初始化。
 */
void sensor_i2c_init(i2c_t dev, sasos_i2c_pin_reset_callback reset_cb,
                     sasos_i2c_pin_set_level_callback set_level_cb)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)dev;
    return;
#elif defined(USE_CRANEW_SPORT)
    iot_i2c_init(dev, I2C_FAST_MODE);
#elif defined(USE_WATCH_SPORT)
    i2c_initialize(dev);
#else
    sasos_i2c_init(dev, (void *)i2c_fifo_bufs[dev], i2c_fifo_sizes[dev], reset_cb, set_level_cb);

    /* i2c init之后此dev->mutex已经生效, i2c_set_speed期间需要上锁与读写操作进行互斥 */
    sensor_i2c_set_speed(dev);

/*
    sasos_i2c_acquire(dev);
    //if add more
    sasos_i2c_release(dev);
*/
#endif
}

int sensor_i2c_write(i2c_t dev, uint8_t slave_addr, uint8_t reg_addr, uint8_t *data, unsigned int len)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)dev;
    (void)slave_addr;
    (void)reg_addr;
    (void)data;
    (void)len;

    return 0;
#elif defined(USE_CRANEW_SPORT)
    return iot_i2c_write(dev, slave_addr, (unsigned char *)&reg_addr, sizeof(reg_addr), data, len);
#elif defined(USE_WATCH_SPORT)
    return i2c_write_regs(dev, slave_addr, reg_addr, data, len, 0);
#else
    /* 目前sasos的i2c write接口分为两个部分，第一个部分先写从设备地址+寄存器地址
       第二个部分写数据，就会分为准备写reg FIFO时间 + I2C线上时间1 + 准备写数据FIFO时间 + I2C线上时间2
       另外一种实现方式是一个fifo数组中准备好reg和数据，然后一次性写入。
     */
    sasos_i2c_acquire(dev);
    int ret = sasos_i2c_write_regs(dev, (uint16_t)slave_addr, (uint32_t)reg_addr, (void *)data, (size_t)len, 0);
    sasos_i2c_release(dev);

#ifdef SENSOR_I2C_ERR_STAT_ENABLE
    if (ret != 0) {
        record_i2c_err(dev, slave_addr, get_i2c_err_type(0, len));
    }
#endif

    return ret;
#endif
}

int sensor_i2c_read(i2c_t dev, uint8_t slave_addr, uint8_t reg_addr, uint8_t *data, unsigned int len)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)dev;
    (void)slave_addr;
    (void)reg_addr;
    (void)data;
    (void)len;

    return 0;
#elif defined(USE_CRANEW_SPORT)
    return iot_i2c_read(dev, slave_addr, (unsigned char *)&reg_addr, sizeof(reg_addr), data, len);
#elif defined(USE_WATCH_SPORT)
    return i2c_read_regs(dev, slave_addr, reg_addr, data, len, 0);
#else
    /* 目前sasos的i2c read分为两个部分，第一个部分先写从设备地址+寄存器地址
       第二个部分写从设备读地址，就会分为准备写reg FIFO时间 + I2C线上时间1 + 准备读数据FIFO时间 + I2C线上时间2
       另外一种实现方式是一个fifo数组中准备好reg和读数据，然后一次读取。
     */
    /*
     * sasos i2c 默认使能了DMA，数据size小于8字节不使用DMA。
     * 发送数据不需要字节对齐，i2c驱动做了处理。
     * 读取数据时，buf需要sensorhub做32字节对齐处理。
     */

    if (len >= 8) {
        if (!IS_CACHELINE_ALIGNED(data)) {
            printf("[%s] dev%d, slave_addr:0x%x, reg_addr:0x%x, len:%d, data addr is not 32 align!\n", __func__, dev, slave_addr, reg_addr, len);
            return -1;
        }
    }

    sasos_i2c_acquire(dev);
    int ret = sasos_i2c_read_regs(dev, (uint16_t)slave_addr, (uint32_t)reg_addr, (void *)data, (size_t)len, 0);
    sasos_i2c_release(dev);

#ifdef SENSOR_I2C_ERR_STAT_ENABLE
    if (ret != 0) {
        record_i2c_err(dev, slave_addr, get_i2c_err_type(1, len));
    }
#endif

    return ret;
#endif
}

void sensor_mfp_config(uint8_t index, PullMode pull)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)index;
    (void)pull;
#elif defined(USE_CRANEW_SPORT)
    (void)index;
    (void)pull;
#elif defined(USE_WATCH_SPORT)
    (void)pull;
    if (index < SENSOR_MFP_CFG_SIZE) {
        mfp_config(sensor_mfp_cfg[index]);
    }
#else
    switch (index) {
        case 0:
            shub_drv_pin_cfg(AG_SENSOR_GPIO_INT1, Alt0, pull, EdgeRise, DrvStrDefault);//gsensor int1
            break;
        case 1:
            shub_drv_pin_cfg(HR_SENSOR_GPIO_INT1, HR_SENSOR_GPIO_ALT, pull, EdgeRise, DrvStrDefault);//hrm int1
            break;
        case 2:
            break;
        case 3:
            break;
        case 4:
            //shub_drv_pin_cfg(ALS_SNESOR_GPIO_INT1, Alt0, pull, EdgeRise, DrvStrDefault);//als int1
            break;
        case 5:
            shub_drv_pin_cfg(BARO_SENSOR_GPIO_INT1, Alt0, pull, EdgeRise, DrvStrDefault);//baro int1
            break;
        case 6:
            //shub_drv_pin_cfg(UV_SENSOR_GPIO_INT1, Alt0, pull, EdgeRise, DrvStrDefault);//uv int1
            break;
#ifdef USE_VAD_SENSOR
        case 7:
            shub_drv_pin_cfg(VAD_SENSOR_GPIO_INT, Alt0, pull, EdgeFall, DrvStrDefault);//vad int1
            break;
#endif
        default:
            /* GPIO 配置完全由外部传感器订阅控制，未订阅时不修改对应 AON GPIO 的配置 */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "No sensor subscription, keep AON GPIO configuration unchanged");
            break;
    }
#endif
}

void sensor_set_gpio_direction(unsigned int gpio_num, unsigned char direction)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)gpio_num;
    (void)direction;
#elif defined(USE_CRANEW_SPORT)
    hal_drv_gpio_set_dir((GpioID)gpio_num, (IotGpioDir)direction);
#elif defined(USE_WATCH_SPORT)
    gpio_set_direction(gpio_num, direction);
#else
    if (direction) {
        sasos_gpio_init(gpio_num, GPIO_OUT);
    }
    else {
        sasos_gpio_init(gpio_num, GPIO_IN);
    }
#endif
}

unsigned int sensor_get_gpio_val(unsigned int gpio_num)
{
    (void)gpio_num;
    return 0;//currently not encapsulated
}

void sensor_set_gpio_val(unsigned int gpio_num, unsigned char value)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)gpio_num;
    (void)value;
#elif defined(USE_CRANEW_SPORT)
    hal_drv_gpio_set_output_val((GpioID)gpio_num, (IotGpioValue)value);
#elif defined(USE_WATCH_SPORT)
    gpio_output_set(gpio_num, value);
#else
    if (value) {
        sasos_gpio_set(gpio_num);
    }
    else {
        sasos_gpio_clear(gpio_num);
    }
#endif
}

void sensor_gpio_enable_isr(unsigned int gpio_num, bool enable)
{
#ifdef BUILD_IN_PC_SIMULATOR
#elif defined(USE_CRANEW_SPORT)
#elif defined(USE_WATCH_SPORT)
#else
    if (enable) {
        sasos_gpio_irq_enable(gpio_num);
    }
    else {
        sasos_gpio_irq_disable(gpio_num);
    }
#endif
}

void sensor_gpio_register_handler(unsigned int gpio_num, uint8_t edge_type, Sensor_Int_Handler func)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)edge_type;
    (void)func;
#elif defined(USE_CRANEW_SPORT)
    hal_drv_pin_cfg(gpio_num, Alt0, PullFloat, EdgeNone, DrvMedium);
    hal_drv_pin_register_isr_function(gpio_num, func, NULL);
    hal_drv_pin_enable_isr(gpio_num, edge_type);
#elif defined(USE_WATCH_SPORT)
    if (gpio_num == 0) {
        return;
    }
    /*gpio_register_int_handler(gpio_num, (gpio_int_handler)func);*/
    /*gpio_enable_edge_detect(gpio_num, edge_type);*/

    /*
       old mode:
       For CraneLS, edge wakeup only work in sleep mode.while gpio only work in active mode.
       So if we want use gpio irq in sleep mode, We should wakeup system by edge wakeup first.
       which means edge wakeup irq and gpio irq will both coming in sleep mode one by one.
       It will cause one more time I2C access(700uS) and a little more power consumption.
       So we should not register edge detect wakeup irq handle here,while edge wakeup function is still needed.

       new mode:
       For CraneLS, wakeuping system, gpio module need some time to work, so it is possible to miss some short signal in the period.
       add GpioEdgeDetectWakeupRegister_Ext and GpioEdgeWakeupIntHandler_Ext interface to use edge wakeup always, including active and sleep mode.
       at some time, pass the edge_type and enable pad edge interrupt in registering.
     */
    edge_register_int_handler(gpio_num, edge_type, func);
#else
    /* 由于中断注册在sensor.c中的sensor_run_loop_init函数中这里不再注册GPIO中断 */
    (void)gpio_num;
    (void)edge_type;
    (void)func;
    //sasos_gpio_init_int(gpio_num, GPIO_IN_PU, edge_type, (gpio_cb_t)func, NULL);
#endif
}

/* 1 tick = 5ms, must aligned up 5ms, uos_sleep input ticks */
void sensor_delay_ms(uint32_t ms)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)ms;
#elif defined(SENSOR_HUB_APP)
    sasos_ztimer_sleep(SASOS_ZTIMER_MSEC, ms);
#else
    uos_sleep_ms(ms);
#endif
}

uint64_t sensor_get_ms(void)
{
#ifdef BUILD_IN_PC_SIMULATOR

#elif defined(SENSOR_HUB_APP)
    return sasos_ticks_to_ms(sasos_rtt_get_counter());
#elif defined(USE_CRANEW_SPORT)
    return LOS_TickCountGet();    //1 ticks = 1ms
#else
    return (uint64_t)(uos_get_ticks() * 5);
#endif
}

uint64_t sensor_get_delta_tick(uint64_t last_ticks)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)last_ticks;
#elif defined(SENSOR_HUB_APP)
    uint32_t cur_ticks = sasos_rtt_get_counter();
#elif defined(USE_CRANEW_SPORT)
    uint64_t cur_ticks = LOS_TickCountGet();
#else
    uint32_t cur_ticks = uos_get_ticks();
#endif

    if (cur_ticks > last_ticks) {
        return cur_ticks - last_ticks;
    }
    else {
        return 0xFFFFFFFF - last_ticks + cur_ticks;
    }
}

tick_t sensor_get_tick(void)
{
    tick_t cur_ticks = 0;
#ifdef BUILD_IN_PC_SIMULATOR
#elif defined(SENSOR_HUB_APP)
    cur_ticks = (tick_t)sasos_rtt_get_counter();
#elif defined(USE_CRANEW_SPORT)
    cur_ticks = (tick_t)LOS_TickCountGet();
#else
    cur_ticks = (tick_t)uos_get_ticks();
#endif

    return cur_ticks;
}

void sensor_take_mutex(sensor_mutex_t *mutex)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)mutex;
#elif defined(SENSOR_HUB_APP)
    sasos_mutex_lock(mutex);
#else
    if (*mutex) {
        uos_take_mutex(*mutex);
    }
#endif
}

void sensor_release_mutex(sensor_mutex_t *mutex)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)mutex;
#elif defined(SENSOR_HUB_APP)
    sasos_mutex_unlock(mutex);
#else
    if (*mutex) {
        uos_release_mutex(*mutex);
    }
#endif
}

void sensor_delete_mutex(sensor_mutex_t *mutex)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)mutex;
#elif defined(SENSOR_HUB_APP)
    (void)mutex;
#else
    if (*mutex) {
        uos_free_mutex(*mutex);
        *mutex = SENSOR_INVALID_MUTEX_ID;
    }
#endif
}

void sensor_new_mutex(sensor_mutex_t *mutex, const char *mutex_name)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)mutex;
    (void)mutex_name;
#elif defined(SENSOR_HUB_APP)
    (void)mutex_name;
    sasos_mutex_init(mutex, mutex_name);
#else
    if (*mutex == SENSOR_INVALID_MUTEX_ID) {
        *mutex = uos_new_mutex(mutex_name);
    }
#endif
}

#ifdef SENSOR_HUB_APP
static int sensor_timer_is_set(void *timer)
{
    return sasos_ztimer_is_set(SASOS_ZTIMER_MSEC, (sasos_ztimer_t *)timer);
}
#endif

void sensor_create_timer(void **timer)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)timer;
#elif defined(SENSOR_HUB_APP)
    if (*timer == NULL) {
        *timer = sasos_ztimer_create(SASOS_ZTIMER_MSEC);
    }
#else
    uos_timer_create(timer);
#endif
}

void sensor_delete_timer(void *timer)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)timer;
#elif defined(SENSOR_HUB_APP)
    if (timer) {
        sasos_ztimer_delete_timer(timer);
    }
#else
    uos_timer_delete(timer);
#endif
}

void sensor_start_timer(void *timer, void *func, void *param, uint32_t ms, uint32_t repeat_ms)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)timer;
    (void)func;
    (void)param;
    (void)ms;
    (void)repeat_ms;
#elif defined(SENSOR_HUB_APP)
    if (timer) {
        sasos_ztimer_start_timer(timer, (sasos_ztimer_callback_t)(func), param, ms, repeat_ms);
    }
#else
    uint32_t data;

    if (param == NULL) {
        data = 0;
    }
    else {
        data = *(uint32_t *)param;
    }

    uos_timer_start_ms(timer, ms, repeat_ms, (uos_timer_callback_t)func, data);
#endif
}

void sensor_stop_timer(void *timer)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)timer;
#elif defined(SENSOR_HUB_APP)
    if (timer) {
        sasos_ztimer_stop_timer(timer);
    }
#else
    uos_timer_stop(timer);
#endif
}

#ifdef SENSOR_HUB_APP
void sensor_start_timer_again(void *timer, uint32_t ms)
{
    if (!sensor_timer_is_set(timer)) {
        sasos_ztimer_set(SASOS_ZTIMER_MSEC, (sasos_ztimer_t *)timer, ms);
    }
}
#endif

sensor_user_event_id_t sensor_create_user_event_flag(void)
{

#ifndef BUILD_IN_PC_SIMULATOR
#ifdef SENSOR_HUB_APP
    return sasos_user_flags_alloc();
#else
    return uos_create_flag();
#endif
#endif

    return SENSOR_INVALID_EVENT_ID;
}

int sensor_send_user_event_flag(sensor_user_event_id_t id, uint32_t mask, uint32_t op)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)id;
    (void)mask;
    (void)op;
#elif defined(SENSOR_HUB_APP)
    (void)op;
    SENSOR_ASSERT(id != SENSOR_INVALID_EVENT_ID);
    sasos_user_flags_set(id, mask);
#else
    SENSOR_ASSERT(id != SENSOR_INVALID_EVENT_ID);

    return uos_set_flag(id, mask, op);
#endif

    return 0;
}

uint32_t sensor_wait_user_event_flag(sensor_user_event_id_t id, uint32_t mask, uint32_t op, uint32_t timeout)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)id;
    (void)mask;
    (void)op;
    (void)timeout;
#elif defined(SENSOR_HUB_APP)
    SENSOR_ASSERT(id != SENSOR_INVALID_EVENT_ID);

    return sasos_user_flags_wait(id, mask, op, timeout);
#else
    int status = 0;
    uint32_t flag = 0;
    SENSOR_ASSERT(id != SENSOR_INVALID_EVENT_ID);
    status = uos_wait_flag(id, mask, op, &flag, timeout);
    SENSOR_ASSERT(status == UOS_SUCCESS);

    return flag;
#endif

    return 0;
}

void sensor_user_event_flag_clear(sensor_user_event_id_t id, uint32_t mask)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)id;
    (void)mask;
#elif defined(SENSOR_HUB_APP)
    SENSOR_ASSERT(id != SENSOR_INVALID_EVENT_ID);
    sasos_user_flags_clear(id, mask);
#else
    (void)id;
    (void)mask;
#endif
}

void clean_dcache_range(const void *addr, size_t size)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)addr;
    (void)size;
#elif defined(SENSOR_HUB_APP)
    if (!IS_CACHELINE_ALIGNED(addr))
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s addr not cacheline aligned: %u\n", __func__, addr);
        return;
    }

    if (!IS_CACHELINE_ALIGNED(size))
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s size not cacheline aligned: %p\n", __func__, size);
        return;
    }

    sasos_clean_dcache_range(addr, size);
#else
    (void)addr;
    (void)size;
#endif
}

void invalidate_dcache_range(const void *addr, size_t size)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)addr;
    (void)size;
#elif defined(SENSOR_HUB_APP)

    if (!IS_CACHELINE_ALIGNED(addr))
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s addr not cacheline aligned: %u\n", __func__, addr);
        return;
    }

    if (!IS_CACHELINE_ALIGNED(size))
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s size not cacheline aligned: %p\n", __func__, size);
        return;
    }

    sasos_invalidate_dcache_range(addr, size);
#else
    (void)addr;
    (void)size;
#endif
}

void clean_invalidate_dcache_range(const void *addr, size_t size)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)addr;
    (void)size;
#elif defined(SENSOR_HUB_APP)

    if (!IS_CACHELINE_ALIGNED(addr))
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s addr not cacheline aligned: %u\n", __func__, addr);
        return;
    }

    if (!IS_CACHELINE_ALIGNED(size))
    {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s size not cacheline aligned: %p\n", __func__, size);
        return;
    }

    sasos_clean_invalidate_dcache_range(addr, size);
#else
    (void)addr;
    (void)size;
#endif
}

//timestamp
uint32_t time_to_seconds(const sensor_rtc_time *time)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)time;
    return 0;
#elif defined(SENSOR_HUB_APP)
    return sasos_time_to_seconds(time);
#else
    (void)time;
    return 0;
#endif
}

void seconds_to_time(int32_t tim, sensor_rtc_time *time)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)time;
#elif defined(SENSOR_HUB_APP)
    sasos_seconds_to_time(tim, time);
#else
    (void)time;
#endif
}

uint32_t get_today_current_sec_timestamps(void)
{
#ifdef BUILD_IN_PC_SIMULATOR
    return 0;
#elif defined(SENSOR_HUB_APP)
    return sasos_get_today_current_sec_timestamps();
#else
    return 0;
#endif
}

uint32_t get_today_zero_sec_timestamps(void)
{
#ifdef BUILD_IN_PC_SIMULATOR
    return 0;
#elif defined(SENSOR_HUB_APP)
    return sasos_get_today_zero_sec_timestamps();
#else
    return 0;
#endif
}

unsigned int pmic_rtc_get_utc_sec(void)
{
#ifdef BUILD_IN_PC_SIMULATOR
    return 0;
#elif defined(SENSOR_HUB_APP)
    return sasos_pmic_rtc_get_utc_sec();
#else
    return 0;
#endif
}

uint32_t get_today_utc_zero_sec_timestamps(void)
{
#ifdef BUILD_IN_PC_SIMULATOR
    return 0;
#elif defined(SENSOR_HUB_APP)
    return sasos_get_today_utc_zero_sec_timestamps();
#else
    return 0;
#endif
}

uint32_t convert_local_to_utc_sec_timestamps(uint32_t local_sec)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)local_sec;
    return 0;
#elif defined(SENSOR_HUB_APP)
    return sasos_convert_local_to_utc_sec_timestamps(local_sec);
#else
    (void)local_sec;
    return 0;
#endif
}

uint32_t convert_utc_to_local_sec_timestamps(uint32_t utc_sec)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)utc_sec;
    return 0;
#elif defined(SENSOR_HUB_APP)
    return sasos_convert_utc_to_local_sec_timestamps(utc_sec);
#else
    (void)utc_sec;
    return 0;
#endif
}

void hal_rtc_gettime(sensor_rtc_time *time)
{
#ifdef BUILD_IN_PC_SIMULATOR
    (void)time;
#elif defined(SENSOR_HUB_APP)
    sasos_hal_rtc_gettime(time);
#else
    (void)time;
#endif
}
