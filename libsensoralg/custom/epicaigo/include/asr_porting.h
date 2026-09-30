#ifndef ASR_PORTING_H_
#define ASR_PORTING_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

#define FALL_INPUT_SIZE (270)  // [1, 90, 3]



typedef struct {
    unsigned short fall_class;  // 0:else, 1:fall
}FALL_Re;

typedef void(*fall_cb)(FALL_Re ReFALL);  // callback function define

typedef struct {
    float x_arr[FALL_INPUT_SIZE / 3];
    float y_arr[FALL_INPUT_SIZE / 3];
    float z_arr[FALL_INPUT_SIZE / 3];
    float xyz_arr[FALL_INPUT_SIZE / 3];
    float input_data[FALL_INPUT_SIZE];
    int calcFlagNum;
    int valueFlag;
    int valueFlagNum;
    int stillJudgeNum_level_1;
    int stillJudgeNum_level_2;
    int stillJudgeNum_level_3;
} FallRecognizerPreProcess;

typedef struct {
    const int *input_dims;
    int conv_layer_num;
    int fc_layer_num;

    void **conv_layer_weights;
    void **conv_layer_bias;
    const int **conv_layer_dims;
    const int *conv_layer_ks;
    const int **conv_layer_strides;
    const int **conv_layer_paddings;

    void **fc_layer_weights;
    void **fc_layer_bias;
    const int *fc_layer_dims;

    float *prob_thresholds;
    int conv_w_frac;
    int conv_b_frac;
    int fc_w_frac;
    int fc_b_frac;
    int fc_a_frac;
    int output_frac;
} CNNModelParams;

typedef struct {
    CNNModelParams *param;
    int in_dim;
    int out_dim;
    void *in_buff;
    void *out_buff;

    void **cnn_out;
    int **cnn_out_dim;
    void **fc_out;

    float *probabilities;
} CNN;

typedef struct {
    int type;//传感器类型
    uint64_t timestamp;
    float x;
    float y;
    float z;
    float w;
} SensorData;

typedef struct {
    FallRecognizerPreProcess preProcess;
    fall_cb fall_back;
    FALL_Re ReFALL;
    CNN *cnn;
    CNNModelParams fallModelParams;
}EpiFallDetContext;

// Memory management functions
void *asr_porting_malloc(size_t size);
void asr_porting_free(void *ptr);
void asr_porting_printf(const char *str);

// Fall detection API
void Fall_Register_Callback(void *ctx, fall_cb cb);
void fall_cnn_init(void *ctx);
void fall_cnn_inference(void *ctx, SensorData *data);
void fall_cnn_cleanup(void *ctx);

#ifdef __cplusplus
}
#endif

#endif