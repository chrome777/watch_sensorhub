#ifndef _SENSORS_SERVICE_DRV_H_
#define _SENSORS_SERVICE_DRV_H_

#ifdef SENSOR_HUB_APP

#include <stdint.h>
#include <string.h>
#include "sensor_types.h"
//#include "sensor.h"
//#include "sensor_ctrl_intf.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    UI_ROTATE_0,
    UI_ROTATE_90,
    UI_ROTATE_180,
    UI_ROTATE_270,
} ui_rotate_degree_t;

/**
 * @brief sensor数据的数据原型类别
 *
 */
enum sensor_axis_type_t {
    /* same as algo sensor_algo_data.h, algo use SENSOR_TYPE_ACCELEROMETER and SENSOR_TYPE_GYROSCOPE */
    SensorAxisInvalid,                                  /* 0 无效类型 */
    SingleAxisSensorEvent,                              /* 1 单轴的浮点型数据 */
    SingleAxisIntSensorEvent,                           /* 2 单轴的整型数据 */
    TripleAxisSensorEvent,                              /* 3 三轴的浮点型数据*/
    CompressedTripleAxisSensorEvent,                    /* 4 三轴的整型数据，可以解压运算成浮点型数据 */
    TripleAxisGyroscope,                                /* 5 三轴的浮点型陀螺仪数据*/

    SensorAxisAccelerometer = TripleAxisSensorEvent,    /* 3 三轴加速度数据        */
    SensorAxisGyroscope     = TripleAxisGyroscope,      /* 5 三轴陀螺仪数据        */

    SensorAxisMagneticField,                            /* 6 仅在算法测试时说明数据类型，未实际使用 */
    SensorAxisGravity,                                  /* 7 仅在算法测试时说明数据类型，未实际使用 */
    SensorAxisLinearAccelerometer,                      /* 8 仅在算法测试时说明数据类型，未实际使用 */
    SensorAxisRotationVector,                           /* 9 仅在算法测试时说明数据类型，未实际使用 */
    SensorAxisBarometer,                                /* 10 气压计数据，用于计算高度 */
    SensorAxisRRI,                                      /* 11 RRI即R-R间期，心电图相邻R波之间的时间隔，用于epi的睡眠算法 */
};

/**
 * @brief 重定义的sensor数据点类型，每个点都是独立数据，根据axis的不同，用户端读取不同的数据
 *
 */
struct sensor_dat_point_t {
    union {
        uint64_t timestamp;         //精确到tick时间戳，一般用于标记输入数据raw data的时间
        uint64_t utc_time;          //utc时间戳，一般用于标记输出算法cb结果的时间
    };
    int16_t axis;    //enum sensor_axis_type_t axis;
    union {
        struct {
            union {
                float x;
                int32_t ix;
            };
            union {
                float y;
                int32_t iy;
            };
            union {
                float z;
                int32_t iz;
            };
        };
        union {
            float fdata;
            int32_t idata;
        };
    };
} __attribute__((packed));

#ifdef __cplusplus
}
#endif

#else
#include "../../../../../../../../third_party/libwatch/watchhal/include/sensor_service.h"
#endif

#endif
