#ifndef __SENSOR_BOARD_API_H__
#define __SENSOR_BOARD_API_H__

#include "sensor_board_private.h"
#ifdef CONFIG_SENSOR_USE_SPI
#include "sensor_types.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif


/*
 * eg: 保证buffer start 地址按cacheline对齐，size也按cacheline对齐
 *
    if (!IS_CACHELINE_ALIGNED(data)) {
      printf("[%s] data = 0x%x is not cacheline aligned\!\n", __func__, data);
      return -1;
    }

    typedef struct {
        uint32_t state;
        uint32_t time;
    } __attribute__((aligned(CACHELINE_SIZE))) sleep_state_record_t;

    typedef struct {
        sleep_state_record_t records[RECORD_LIST_CAPACITY] __attribute__((aligned(CACHELINE_SIZE)));
        uint32_t count;
    } record_list_t;

    CACHELINE_ASSERT(record_list_t);

    typedef struct
    {
     uint32_t cmd;
     uint32_t len;
     uint8_t data[100];
    } __attribute__((aligned(CACHELINE_SIZE))) ipc_msg_t;

    CACHELINE_ASSERT(ipc_msg_t);

    静态分配cacheline对齐举例：
    DECLARE_CACHELINE_BUFFER(record_list_t, sizeof(record_list_t)) = {0}; //类似于 uint8_t fifo_data_buf[CACHELINE_ALIGN_UP(200)] __attribute__ ((aligned(CACHELINE_SIZE))) = {0};

    动态分配cacheline对齐举例：
    r_buf = (char *)memalign(CACHELINE_SIZE, CACHELINE_ALIGN_UP(data_size));


     //invalidate_dcache_range and clean_dcache 加地址和size 运行时检查cacheline对齐。
     void clean_dcache_range(const void *addr, size_t size)
     {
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
     }


 *
 * case1: dma 需要cacheline一致性，所以i2c dma buffer的起始地址和size都必须cacheline对齐， 32字节对齐
 * case2：跨core收发数据，也需要需要cacheline一致性， 发方，必须把cache写到内存，收方必须从内存读到cache。跨core传递的buffer指针，其起始地址和size都必须cacheline对齐， 32字节对齐
 */

#define CACHELINE_SIZE             32U
#define CACHELINE_ALIGN_MASK       (CACHELINE_SIZE - 1U)

#define CACHELINE_ALIGN_UP(size) \
            (((size) + CACHELINE_SIZE - 1U) & ~(CACHELINE_SIZE - 1U))

#define IS_CACHELINE_ALIGNED(addr_or_size) \
        ((((uintptr_t)(addr_or_size)) & CACHELINE_ALIGN_MASK) == 0U)


#define DECLARE_CACHELINE_BUFFER(name, size)                     \
    uint8_t name[CACHELINE_ALIGN_UP(size)]                       \
        __attribute__((aligned(CACHELINE_SIZE)))

/*
 * _Alignof(record_list_t) 编译器要求该结构体起始地址至少 4 字节对齐。
 * sizeof(record_list_t)  结构体占用size必须4字节对齐
 */
#define CACHELINE_ASSERT(type) \
        _Static_assert(_Alignof(type) >= CACHELINE_SIZE, \
                   #type " alignment error"); \
        _Static_assert(sizeof(type) % CACHELINE_SIZE == 0, \
                   #type " size error")

#define round_boundary(value, boundary) \
    ((__typeof__(value))((boundary) - 1))

#define round_up(value, boundary) \
    ((((value) - 1) | round_boundary(value, boundary)) + 1)


#define SENSOR_MALLOC(a) malloc(a)
#define SENSOR_FREE(a) \
        do { \
            if (a != NULL) { \
                (void) free((void *)a); \
                a = NULL; \
            } \
        } while (0)

void set_sensor_log_level(uint16_t level);

uint16_t get_sensor_log_level(void);

enum {
    SENSOR_LOG_LEVEL_ERROR      = 100,
    SENSOR_LOG_LEVEL_WARNING    = 200,
    SENSOR_LOG_LEVEL_INFO       = 300,  // 运行时log, 默认可以打印
    SENSOR_LOG_LEVEL_DEBUG      = 400,  // debug时log, 默认不打印
};

/*debug level*/
#define SENSOR_LOG_GLOBAL_LEVEL SENSOR_LOG_LEVEL_INFO

#ifndef SENSOR_LOG_PRINT
#define SENSOR_LOG_PRINT(logLevel, format, ...) \
        do { \
            if (logLevel <= get_sensor_log_level()) { \
                printf(format "\n", ## __VA_ARGS__); \
            } \
        } while (0)
#endif

#ifndef UINT32_MAX
#define UINT32_MAX     (0xffffffffu)
#endif

#ifndef UINTPTR_MAX
#define UINTPTR_MAX     UINT32_MAX
#endif

#define GRAVITY 9.80665f   //单位m/s2和g之间的转换,表示地球加速度的平均值

#ifdef CONFIG_SENSOR_USE_SPI
typedef struct {
    spi_t bus;
    spi_clk_t clk;
    spi_mode_t work_mode;
    spi_wire_mode_t wire_mode;
    PinID cs;
} sensor_spi_info_t;

/* func: 根据sensor tag配置不同的cs pin */
void sensor_spi_cs_config(SensorTag tag);

/* func: 初始化对应的spi pin和bus */
void sensor_spi_init(sensor_spi_info_t *info);

/* func: spi write reg */
int sensor_spi_write(sensor_spi_info_t *info, uint8_t reg_addr, uint8_t *data, unsigned int len);

/* func: spi read reg */
int sensor_spi_read(sensor_spi_info_t *info, uint8_t reg_addr, uint8_t *data, unsigned int len);
#endif

typedef void (*Sensor_Int_Handler)(void);

void sensor_i2c_init(i2c_t dev, sasos_i2c_pin_reset_callback reset_cb,
                     sasos_i2c_pin_set_level_callback set_level_cb);
void sensor_i2c_reset(i2c_t dev);
int sensor_i2c_write(i2c_t dev, uint8_t slave_addr, uint8_t reg_addr, uint8_t *data, unsigned int len);
int sensor_i2c_read(i2c_t dev, uint8_t slave_addr, uint8_t reg_addr, uint8_t *data, unsigned int len);
void sensor_i2c_pin_set_level(i2c_t dev, uint8_t pin_level);

void sensor_mfp_config(uint8_t index, PullMode pull);
void sensor_set_gpio_direction(unsigned int gpio_num, unsigned char direction);
unsigned int sensor_get_gpio_val(unsigned int gpio_num);
void sensor_set_gpio_val(unsigned int gpio_num, unsigned char value);
void sensor_gpio_enable_isr(unsigned int gpio_num, bool enable);
void sensor_gpio_register_handler(unsigned int gpio_num, uint8_t edge_type, Sensor_Int_Handler func);
void sensor_delay_ms(uint32_t ms);
uint64_t sensor_get_ms(void);
uint64_t sensor_get_delta_tick(uint64_t last_ticks);
tick_t sensor_get_tick(void);
void pmic_sensor_power_enable(unsigned char enable, unsigned char sensor);
void sensor_take_mutex(sensor_mutex_t *mutex);
void sensor_release_mutex(sensor_mutex_t *mutex);
void sensor_delete_mutex(sensor_mutex_t *mutex);
void sensor_new_mutex(sensor_mutex_t *mutex, const char *mutex_name);
void sensor_create_timer(void **timer);
void sensor_delete_timer(void *timer);
void sensor_start_timer(void *timer, void *func, void *param, uint32_t ms, uint32_t repeat_ms);
void sensor_stop_timer(void *timer);

sensor_user_event_id_t sensor_create_user_event_flag(void);
int sensor_send_user_event_flag(sensor_user_event_id_t id, uint32_t mask, uint32_t op);
uint32_t sensor_wait_user_event_flag(sensor_user_event_id_t id, uint32_t mask, uint32_t op, uint32_t timeout);
void sensor_user_event_flag_clear(sensor_user_event_id_t id, uint32_t mask);

//cache
void clean_dcache_range(const void *addr, size_t size);
void invalidate_dcache_range(const void *addr, size_t size);
void clean_invalidate_dcache_range(const void *addr, size_t size);

//timestamp
uint32_t time_to_seconds(const sensor_rtc_time *time);
void seconds_to_time(int32_t tim, sensor_rtc_time *time);
uint32_t get_today_current_sec_timestamps(void);
uint32_t get_today_zero_sec_timestamps(void);
unsigned int pmic_rtc_get_utc_sec(void);
uint32_t get_today_utc_zero_sec_timestamps(void);
uint32_t convert_local_to_utc_sec_timestamps(uint32_t local_sec);
uint32_t convert_utc_to_local_sec_timestamps(uint32_t utc_sec);
void hal_rtc_gettime(sensor_rtc_time *time);

#ifdef __cplusplus
}
#endif
#endif
