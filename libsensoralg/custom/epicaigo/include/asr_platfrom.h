
#ifndef ASR_PORTING_PLATFROM_H
#define ASR_PORTING_PLATFROM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


#define GESTURE_INPUT_SIZE (240)  // [1, 80, 3]

struct HeapNode {
    struct HeapNode *prev;
    uint32_t size: 24;
    uint32_t used: 1;
    uint32_t tidx: 7;
    uint32_t padding;
    uint8_t data[];
};

typedef struct {
    unsigned short Gesture_class;// 0:else, 1:pinch
}GESTURE_Re;

typedef void (*Gesture_cb)(GESTURE_Re ReGESTURE);  // callback function define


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
    int output_frac;
} CNNModelParams;

typedef struct {
    float x_arr[GESTURE_INPUT_SIZE / 3];
    float y_arr[GESTURE_INPUT_SIZE / 3];
    float z_arr[GESTURE_INPUT_SIZE / 3];
    float xyz_arr[GESTURE_INPUT_SIZE / 3];
    float input_data[GESTURE_INPUT_SIZE];
    int calcFlagNum;
} GestureRecognizerPreProcess;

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
    uint32_t cnn_fc;
    uint32_t cnn_conv;
} CNN;

typedef struct {
    GestureRecognizerPreProcess preProcess;
    Gesture_cb Gesture_back;
    GESTURE_Re ReGESTURE;
    CNN *cnn;
    CNNModelParams GestureModelParams;
    struct HeapNode *gHeapHead;
    struct HeapNode *gHeapTail;
    volatile uint8_t gNeedFreeMerge;
    void *algo_buf_ptr;
    uint32_t algo_buf_size;
    const float *kConvLayerWeights[2];
    const float *kConvLayerBias[2];
    const float *kFCLayerWeights[1];
    const float *kFCLayerBias[1];
    const int *kConvDims[2];
    const int *kConvStrides[2];
    const int *kConvPaddings[2];
}ww_pinch_context_t;

void Gesture_Register_Callback(void *context, Gesture_cb cb);
int cnn_init(void *context);
void cnn_inference(void *context, float *data);
void cnn_cleanup(void *context);

#ifdef __cplusplus
}
#endif

#endif
