/*
 * tip1:
 * in_vec 和out_vec的空间都是mcu预先创建的。它可以是stack地址，psram的。
 * 1.  invec里可以传指针的数组空间，size大于1024，就有指针传递input data了：
 * 1.1 mcu的普通的线程调用RPC call， 栈的空间是psram。 shub 那头收到了request的消息的in_vec， 是一定要访问其中的第一个字节读出functionid，也就是channel id。
 *     在mcu发起rpc call的整个环节中，如果invec base用到了psram指针传input data，就需要让mcu不能睡眠，保证psram不下电。
 *     这样shub server端收到rpc 请求。在request handler中读fuctionid就能读到mcu的psram 了。


 * out_vec空间内容被访问的是mcu，而不是shub。mcu被shub打醒后，mcu就能直接访问mcu自己的psram。
 *
 * mcu访问自己的内存是不用刷cache代码。shub如果直接访问mcu的内存，是要刷cache的，耗费时间。
 * 所以不会设计让那shub去读mcu的in_vec和out_vec的空间写，这都是mcu自己做。
 *
 * tip2:
 * out_vec[]不是必须的。out_vec[]是给client端rpc call返回后reply handler使用的，即把rpc调用返回的结果从reply中取出，写到输出参数里
 * out_vec[]里的都是输出参数，传的是指针，要往里面填数据，要知道大小，所以.len不能为0
 * func_ret是rpc_server_demo.c里注册的rpc_shub_request_handler, 收方的逻辑成功失败状态，要返回给发方的返回值，不是rpc的消息rpc_ret.
 *
 * pfunc_out_buf和pfunc_out_size所在的空间可以是栈空间，如果data很多，也可以是malloc，如果malloc，rpc_call结束后需要free。
 * rpc_call是阻塞着，直到rpc_server_demo.c里注册的rpc_shub_request_handler执行完才会退出。
 * -------------------------------------------------------------------------------------------
 * mcu侧 rpc call
 * -------------------------------------------------------------------------------------------
 * 比如wear check是定时器到了触发的调用，被timer call回调的。rpc call 里的指针空间不可以是stack， timer的stack是dtcm，芯片不支持shub 访问AP的dtcm空间。
 * rpc request可以是statck，只有mcu 的 rpc reply才会访问rpc request的空间，mcu可以访问到request。 但request里的指针都不可以是dtcm的空间。
 * los_swtmr.c OsSwtmrTaskCreate启动的线程，栈放在dtcm中，因为ap睡眠后，dtcm，不会下电。需要保持的数据和唤醒ap的代码。都放在dtcm（256K）。
 * 所以所有定时d 回调函数中, 比如局部变量，产生的栈空间都是dtcm的空间。
 * 如果los_swtmr.c的cb调用了下面的rpc请求，局部变量都是dtcm空间，不能传指针给 in_vec，只能用自定义的结构体的数据填入rpc request
 * 现在临时的解决办法，是勇全局变量代替，局部变量解决dtcm的问题。
 *
 * tip3:
 * rpc call 不能在中断里调用。它需要用thread id去set flag，跟踪rpc call是不是做完了。
 */
#include "sasos.h"
#include "sensorhub_interface.h"
#include "sensor_board_api.h"
#include "sensorhub_rpc.h"
#include "sensor.h"
#include "sensorhub_rpc_client.h"
#include "chained_chunk_buffer_sync.h"
#if 0
static void dump_buf(unsigned address, uint8_t *buf, unsigned int cnt)
{
    uint8_t *ptr = (uint8_t *)buf;

    for (unsigned int i = 0; i < cnt; i++) {
        if (0 == i % 0x10) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "\n[Address=0x%x] ", address + i);
        }
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%02x ", ptr[i]);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "\n");
}
#endif

/* 如果使能了 cache， 调用者需要将 data 中传地址的字段进行 invalidate_cache 操作 */
void sensorhub_rpc_client_send(uint32_t func_id, void *data, size_t size)
{
    sasos_rpc_call_func(RPC_TYPE_SENSORHUB, func_id, data, size);
}

int sensorhub_rpc_client_send_recv(uint32_t func_id, void *in_data, size_t in_size, void *out_data, size_t out_size)
{
    sasos_rpc_call_func_with_reply(RPC_TYPE_SENSORHUB, func_id, in_data, in_size, out_data, out_size);
    return 0;
}

#if 0 //这种写法改写成rpc_send_struct_with_data的优化写法。兼容更多type
/*
 * sensorhub_rpc_send_data指给mcu订阅sensor的接口使用，因为mcu收到消息以后，mcu要调用自己注册的node->callback函数，这个函数是mcu的函数。
 * r_buf的内容结构： SensorType(sizeof enum) + (struct sensor_dat_point_t) + (struct sensor_dat_point_t) ....共r_count个数据，
 * 目前r_buf已经做到cacheline对齐了。但数据的长度是小于512还是大于512不一定。
 */
int sensorhub_rpc_send_data(uint32_t type, uint32_t count, char *data, uint32_t data_size, void *ap_callback_address)
{
    rpc_shub_sensor_data_t sensor_data;
    int func_ret = -1;

    if (data == NULL || data_size == 0) {
        return -1;
    }

    sensor_data.data = data; /* 默认初始按嵌套指针的写法 */
    sensor_data.type = type;
    sensor_data.data_size = data_size;
    sensor_data.count = count;
    sensor_data.callback_func_address = ap_callback_address;

    /*
     * 要不要使用rpc call带data内存指针刷cache的方式发送是上层决定的，
     * case 1: 如果上层觉得自己数据大必须嵌套指针，自己做好cacheline对齐的要求
     * case 2: 如果上层觉得自己数据量少，不想苛刻的要求必须分配的栈地址必须cacheline(32字节)对齐，分配buf就不需要cacheline对齐
     * 所以这个函数不是靠数据长度去区分处理，而是看cacheline对齐要求去处理不同的分支。
     */
    if (IS_CACHELINE_ALIGNED(data) && IS_CACHELINE_ALIGNED(data_size)) {
        /* case1: Cache操作要求地址和长度均按32字节对齐，避免因长度未对齐导致刷cacheline的时候，跨cacheline被改写，导致内存越界 */
        clean_dcache_range(data, CACHELINE_ALIGN_UP(data_size));
        sasos_rpc_call_func_with_reply(RPC_TYPE_SENSORHUB, SENSORHUB_RPC_SEND_DATA_TYPE, (void *)&sensor_data, sizeof(sensor_data), &func_ret, sizeof(func_ret));
        return func_ret;
    }

    //case2:
    size_t req_sz = sizeof(rpc_shub_sensor_data_t) + data_size;
    assert(req_sz < SHUB_RPC_COPY_MAX_SIZE);

    uint8_t tmp_data[req_sz];
    rpc_shub_sensor_data_t *req = (rpc_shub_sensor_data_t *)(uintptr_t)tmp_data;
    sensor_data.data = NULL; /* 非嵌套指针，内嵌in_data数组，需要vcom复制发送，可以不cacheline对齐 */
    memcpy(req, &sensor_data, sizeof(rpc_shub_sensor_data_t));
    memcpy(req->in_data, data, data_size);
    sasos_rpc_call_func_with_reply(RPC_TYPE_SENSORHUB, SENSORHUB_RPC_SEND_DATA_TYPE, (void *)req, req_sz, &func_ret, sizeof(func_ret));

    return func_ret;
}
#endif

/*
     参数	含义
    rpc_type	RPC 类型
    func_type	RPC 函数 ID
    header	RPC 结构体地址
    header_size	固定结构体部分大小，不包含柔性数组
    data_ptr_offset	data 指针成员在结构体中的偏移
    data	真正需要传输的数据地址
    data_size	数据长度
    mode	Inline 或 Pointer
    func_ret	RPC 返回值
    ret_size	返回值大小

    注意，这里 data_ptr_offset 通过 offsetof() 获取，不需要手工计算。

    eg:
    rpc_send_struct_with_data(
        RPC_TYPE_SENSORHUB,
        SENSORHUB_RPC_SEND_DATA_TYPE,
        &sensor_data,
        offsetof(rpc_shub_sensor_data_t, in_data),
        offsetof(rpc_shub_sensor_data_t, data),
        data,
        data_size,
        RPC_DATA_MODE_INLINE,
        &func_ret,
        sizeof(func_ret));

    适用于个各种结构体。head部分可以任意不同。
    typedef struct {
        uint32_t command;   //header指到这里
        uint32_t flags;
        void *data;
        uint32_t data_size; //header_size算到in_data前都是header
        uint8_t in_data[0]; //必须最后一个
    } rpc_audio_data_t;


     typedef struct {
         uint32_t sensor_type; //header指到这里
         uint32_t timestamp;
         uint32_t count;
         void *data;
         uint32_t data_size;  //header_size算到in_data前都是header
         uint8_t in_data[0];  //必须最后一个
     } rpc_sensor_data_t;
 */
int rpc_send_struct_with_data(
    uint32_t rpc_type,      //eg: RPC_TYPE_SENSORHUB
    uint32_t func_type,     //eg: SENSORHUB_RPC_SEND_DATA_TYPE,
    const void *header,     //eg: &sensor_data,
    size_t header_size,     //offsetof(rpc_shub_sensor_data_t, in_data),
    size_t data_ptr_offset, //offsetof(rpc_shub_sensor_data_t, data),
    const void *data,       //真正需要传输的上层给的数据地址
    size_t data_size,       //数据长度
    rpc_data_mode_t mode,   //Inline 或 Pointer
    int *func_ret,          //RPC 返回值变量， eg: &func_ret
    size_t func_ret_size)   //返回值大小空间, eg: sizeof(func_ret)
{
    int ret = -1;
    void *data_ptr = NULL;  //真正需要传输的上层给的数据地址

    if (header == NULL || data == NULL || data_size == 0) {
        return ret;
    }

    /* Check the data pointer member position */
    if (data_ptr_offset > header_size || sizeof(data_ptr) > header_size - data_ptr_offset) {
        return ret;
    }

    /*
     * 上层决定的要不要使用rpc call带data内存指针刷cache的方式发送.
     * case 1: 如果上层觉得自己数据大必须嵌套指针，自己做好cacheline对齐的要求
     * case 2: 如果上层觉得自己数据量少，不想苛刻的要求必须分配的栈地址必须cacheline(32字节)对齐，分配buf就不需要cacheline对齐
     * 所以这个函数不是靠数据长度去区分处理，而是看cacheline对齐要求去处理不同的分支。
     */
    //case 1
    if (mode == RPC_DATA_MODE_POINTER) {
        /* External data must satisfy cacheline alignment */
        if (!IS_CACHELINE_ALIGNED(data) || !IS_CACHELINE_ALIGNED(data_size)) {
            return ret;
        }

        /* Verify the pointer in header */
        memcpy(&data_ptr,  (const uint8_t *)header + data_ptr_offset, sizeof(data_ptr));
        if (data_ptr != data) {
            return ret;
        }

        /* Clean external data cache */
        clean_dcache_range(data, data_size);

        /* Send only the fixed header */
        sasos_rpc_call_func_with_reply(
            rpc_type,
            func_type,
            (void *)header,
            header_size,
            func_ret,
            func_ret_size);

        return func_ret ? *func_ret : 0;
    }

    //case 2
    if (mode == RPC_DATA_MODE_INLINE) {
        size_t req_size;

        /* Prevent size overflow and buffer overflow */
        if (header_size > SHUB_RPC_COPY_MAX_SIZE || data_size > SHUB_RPC_COPY_MAX_SIZE - header_size) {
            return ret;
        }

        req_size = header_size + data_size;

        uint8_t tmp_data[SHUB_RPC_COPY_MAX_SIZE];

        /* Copy fixed structure */
        memcpy(tmp_data, header, header_size);

        /* Clear external pointer in copied structure */
        data_ptr = NULL;
        memcpy(tmp_data + data_ptr_offset, &data_ptr, sizeof(data_ptr));

        /* Append actual data */
        memcpy(tmp_data + header_size, data, data_size);

        /* Send complete inline message */
        sasos_rpc_call_func_with_reply(
            rpc_type,
            func_type,
            tmp_data,
            req_size,
            func_ret,
            func_ret_size);

        return func_ret ? *func_ret : 0;
    }

    return ret;
}

/*
 * sensorhub_rpc_send_data指给mcu订阅sensor的接口使用，因为mcu收到消息以后，mcu要调用自己注册的node->callback函数，这个函数是mcu的函数。
 * r_buf的内容结构： SensorType(sizeof enum) + (struct sensor_dat_point_t) + (struct sensor_dat_point_t) ....共r_count个数据，
 * 目前r_buf已经做到cacheline对齐了。但数据的长度是小于512还是大于512不一定。
 */
int sensorhub_rpc_send_data(uint32_t type, uint32_t count, char *data, uint32_t data_size, void *ap_callback_address)
{
    rpc_shub_sensor_data_t sensor_data = {0};
    int func_ret = -1;
    rpc_data_mode_t mode = RPC_DATA_MODE_INLINE;

    if (data == NULL || data_size == 0) {
        return -1;
    }

    sensor_data.type = type;
    sensor_data.data = data;
    sensor_data.data_size = data_size;
    sensor_data.count = count;
    sensor_data.callback_func_address = ap_callback_address;

    if (IS_CACHELINE_ALIGNED(data) && IS_CACHELINE_ALIGNED(data_size)) {
        mode = RPC_DATA_MODE_POINTER;
    } else {
        mode = RPC_DATA_MODE_INLINE;
    }

    return RPC_SEND_STRUCT_DATA(
        RPC_TYPE_SENSORHUB,
        SENSORHUB_RPC_SEND_DATA_TYPE,
        &sensor_data,
        rpc_shub_sensor_data_t,
        data,
        data_size,
        mode,
        &func_ret);
}

int sensorhub_rpc_send_compass_calibration_data(void *data)
{
    int func_ret = -1;
    rpc_shub_calibration_info_t calibration_info = { 0 };

    calibration_info.tag = TAG_MAG;
    memcpy(&calibration_info.cdata, data, sizeof(Sensor_Calibration_Data));
    sensorhub_rpc_client_send_recv(SENSORHUB_RPC_SAVE_COMPASS_CALIBRATION_DATA, &calibration_info, sizeof(rpc_shub_calibration_info_t), &func_ret, sizeof(int));
    return func_ret;
}

void sensorhub_rpc_send_dataset(uint32_t dat_type, uint32_t sensortype, char *uuid_str, uint32_t from_time, uint32_t to_time, uint32_t algo_timestamp, uint32_t mode, uint32_t state, uint32_t read_size, uint32_t data_size, char *data)
{
    rpc_shub_dataset_t dataset;

    memcpy(dataset.uuid_str, uuid_str, strlen(uuid_str));   //uuid作为记录算法触发cb的唯一id标识
    dataset.uuid_str[strlen(uuid_str)] = '\0';
    dataset.dat_type = dat_type;                            //保存的dat文件类型，如0表示ag.data, 1表示baro.dat等
    dataset.sensortype = sensortype;                        //当前触发保存数据的算法类型，如tilt，doubletap或者fall detection等
    dataset.from_time = from_time;                          //一次buf作为一个datamanager point，from_time和to_time都是utc时间，单位是s
    dataset.to_time = to_time;                              //to_time和from_time保持一致
    dataset.algo_timestamp = algo_timestamp;                //算法触发的时间戳，用来标记一次算法触发的result和raw data
    dataset.mode = mode;                                    //0表示是算法之前的buf数据，1表示算法之后的buf数据
    dataset.state = state;                                  //0表示当前point为一次跌倒行为触发保存的第一个point数据，2表示最后一个point数据，1表示除了头尾的其他point数据
    dataset.read_size = read_size;                          //读取的sensor_data_t结构体的个数，50hz*2*6s就是600个数据
    dataset.data_size = data_size;                          //sensor_data_t结构体数据buf的总大小，单位是bytes，data_size = 50hz*2*6s*24bytes = 14400bytes
    dataset.data = data;                                    //sensor_data_t结构体数据buf的起始地址，buf的大小为data_size

    clean_dcache_range(data, data_size);                    //将数据从dcache刷入内存中
    sensorhub_rpc_client_send(SENSORHUB_RPC_SEND_DATASET_TYPE, &dataset, sizeof(dataset));
}

void sensorhub_rpc_send_sleep_input_data(uint32_t data_size, char *data)
{
    rpc_shub_ctrl_info_t buffer_data;
    buffer_data.data = data;
    buffer_data.size = data_size;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s %d data_size %u data %p\n", __func__, __LINE__, data_size, data);
    clean_dcache_range(data, data_size);
    sensorhub_rpc_client_send(SENSORHUB_RPC_SEND_INPUT_DATA_TYPE, &buffer_data, sizeof(buffer_data));
}

void sensorhub_rpc_send_ag_raw_data(uint32_t data_size, char *data)
{
    rpc_shub_ctrl_info_t buffer_data;
    buffer_data.data = data;
    buffer_data.size = data_size;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s %d data_size %u data %p\n", __func__, __LINE__, data_size, data);
    clean_dcache_range(data, data_size);
    sensorhub_rpc_client_send(SENSORHUB_RPC_SEND_AG_RAW_DATA_TYPE, &buffer_data, sizeof(buffer_data));
}

int sensorhub_rpc_sync_sleep_frame(const void *frame)
{
    const chained_chunk_buffer_sync_frame_t *f = (const chained_chunk_buffer_sync_frame_t *)frame;
    if (f->payload_ptr) {
        const chained_chunk_buffer_payload_t *payload = (const chained_chunk_buffer_payload_t *)f->payload_ptr;
        clean_dcache_range(payload, sizeof(chained_chunk_buffer_payload_t));
    }
    int result = -1;
    sensorhub_rpc_client_send_recv(SENSORHUB_RPC_SYNC_SLEEP_FRAME, (void *)f, sizeof(*f),
                                   &result, sizeof(result));
    return result;
}

int sensorhub_rpc_sync_sleep_end(void)
{
    int result = -1;
    sensorhub_rpc_client_send_recv(SENSORHUB_RPC_SYNC_SLEEP_END, NULL, 0, &result, sizeof(result));
    return result;
}

void sensorhub_rpc_enter_sleep_cb(uint32_t status)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[sleep] %s", __func__);

    rpc_shub_common_info_t common_info;
    common_info.status = status;
    sensorhub_rpc_client_send(SENSORHUB_RPC_SLEEP_ENTER_CB, &common_info, sizeof(common_info));
}

void sensorhub_rpc_end_sleep_cb(uint32_t status)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[sleep] %s", __func__);

    rpc_shub_common_info_t common_info;
    common_info.status = status;
    sensorhub_rpc_client_send(SENSORHUB_RPC_SLEEP_END_CB, &common_info, sizeof(common_info));
}

void sensorhub_rpc_awake_ap(void)
{
    sensorhub_rpc_client_send(SENSORHUB_RPC_AWAKE_AP, NULL, 0);
}

/*
 * sensorhub里做佩戴检测或者24h调用request/release时，当电不常开时，需要发rpc请求到ap，sensor上下电。
 * 如果sensor常开时，sensorhub直接调用request/release，不需要RPC请求。
 */
void sensorhub_rpc_sensor_power(uint16_t tag, uint32_t on)
{
    rpc_shub_common_info_t common_info;

    common_info.tag = tag;
    common_info.status = on;

    sensorhub_rpc_client_send(SENSORHUB_RPC_NEED_SENSOR_POWER, &common_info, sizeof(common_info));
}

void sensorhub_rpc_send_debug_data(char *data, uint32_t data_size)
{
    rpc_shub_debug_sensor_data_t debug_data;

    debug_data.data = data;
    debug_data.data_size = data_size;

    clean_dcache_range(data, data_size);
    sensorhub_rpc_client_send(SENSORHUB_RPC_SEND_DEBUG_SENSOR_DATA, &debug_data, sizeof(debug_data));
}

void sensorhub_rpc_send_oneday_sensor_data(uint16_t tag, char *data, uint32_t data_size)
{
    rpc_shub_sensor_data_t sensor_data = {0};
    int func_ret = -1;
    rpc_data_mode_t mode = RPC_DATA_MODE_INLINE;

    if (data == NULL || data_size == 0) {
        return;
    }

    sensor_data.type = tag;
    sensor_data.data = data;
    sensor_data.data_size = data_size;

    if (IS_CACHELINE_ALIGNED(data) && IS_CACHELINE_ALIGNED(data_size)) {
        mode = RPC_DATA_MODE_POINTER;
    } else {
        mode = RPC_DATA_MODE_INLINE;
    }

    RPC_SEND_STRUCT_DATA(
        RPC_TYPE_SENSORHUB,
        SENSORHUB_RPC_SEND_ONEDAY_SENSOR_DATA,
        &sensor_data,
        rpc_shub_sensor_data_t,
        data,
        data_size,
        mode,
        &func_ret);
}

void sensorhub_rpc_send_buffer_data(char *data, uint32_t data_size)
{
    rpc_shub_sensor_data_t sensor_data = {0};
    int func_ret = -1;
    rpc_data_mode_t mode = RPC_DATA_MODE_INLINE;

    if (data == NULL || data_size == 0) {
        return;
    }

    sensor_data.data = data;
    sensor_data.data_size = data_size;

    if (IS_CACHELINE_ALIGNED(data) && IS_CACHELINE_ALIGNED(data_size)) {
        mode = RPC_DATA_MODE_POINTER;
    } else {
        mode = RPC_DATA_MODE_INLINE;
    }

    RPC_SEND_STRUCT_DATA(
        RPC_TYPE_SENSORHUB,
        SENSORHUB_RPC_SEND_BUFFER_DATA,
        &sensor_data,
        rpc_shub_sensor_data_t,
        data,
        data_size,
        mode,
        &func_ret);
}

void sensorhub_rpc_send_abnormal_data(uint32_t tag, uint32_t timestamp, uint32_t data)
{
    rpc_shub_ctrl_info_t abnormal_data;

    abnormal_data.tag = tag;
    abnormal_data.timestamp= timestamp;
    abnormal_data.abnormal_data = data;
    sensorhub_rpc_client_send(SENSORHUB_RPC_SEND_HEART_ABNORMAL_DATA, &abnormal_data, sizeof(abnormal_data));
}

static rpc_status_t rpc_shub_reply_handler(const rpc_reply_t *reply)
{
    char *p = NULL;
    size_t i;

    SENSOR_ASSERT(reply);

    rpc_request_t *req = reply->request;
    SENSOR_ASSERT(req);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensorhub receive ap reply function id %d", req->func_id);
    if (reply->return_val) {
        printf("rpc reply error, %ld\n", reply->return_val);
        req->status = reply->return_val;
        return reply->return_val;
    }

    rpc_outvec_t *out_vec = req->out_vec;
    p = (char *)(reply->reply_data.data);

    for (i = 0; i < req->out_len; i++) {
        memcpy(out_vec[i].base, p, out_vec[i].len);
        p += out_vec[i].len;
    }

    // switch (function_id) {
    // case SENSORHUB_RPC_SEND_DATA_TYPE:
    //     p = (char *)(reply->reply_data.data);
    //     *(volatile uint32_t *)(out_vec[0].base) = *(volatile uint32_t *)(uintptr_t)p;
    //     break;
    // case SENSORHUB_RPC_SEND_WEAR_STATUS:
    //     break;
    // case SENSORHUB_RPC_SAVE_COMPASS_CALIBRATION_DATA:
    //     break;
    // case SENSORHUB_RPC_AWAKE_AP:
    //     break;
    // default:
    //     SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"sensorhub receive unknown function id %x\n", id);
    //     return -1;
    // }

    return RPC_SUCCESS;
}

void sensorhub_rpc_client_init(void)
{
    /* 注册 sensorhub app reply handler */
    sasos_rpc_register_reply_handler(RPC_TYPE_SENSORHUB, rpc_shub_reply_handler);
}
