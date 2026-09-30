#ifndef CIRCULAR_DATASET_H
#define CIRCULAR_DATASET_H

#include <stddef.h>
#include <stdbool.h>
#include "sasos.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CIRCULAR_DATASET_OPMODE_FULL_COVER = 0,
    CIRCULAR_DATASET_OPMODE_FULL_DISCARD
} cd_operation_mode_t;

/**
 * @brief     circular dataset struct
 */
typedef struct {
    char *buf;                          /**< Buffer to operate on. */
    unsigned int data_size;
    unsigned int data_number;           /**< Size of buffer */
    volatile unsigned read_index;       /**< read pos */
    volatile unsigned write_index;      /**< write pos */
    cd_operation_mode_t opreation_mode; /**< operation mode */
    bool is_full;
} circular_dataset_t;

/**
 * @brief        Initialize a circular_dataset.
 * @param[out]   circular_dataset    Datum to initialize.
 * @param[in]    buffer    Buffer to use by circular_dataset.
 * @param[in]    bufsize   `sizeof (buffer)`.
 * @param[in]    data_size the size of a data unit.
 */
static inline void circular_dataset_init(circular_dataset_t *circular_dataset, cd_operation_mode_t operation_mode,
                                         char *buffer, unsigned bufsize, unsigned data_size)
{
    assert((bufsize > data_size) && (buffer != NULL) && data_size != 0);

    circular_dataset->buf = buffer;
    circular_dataset->data_size = data_size;
    circular_dataset->data_number = bufsize / data_size;
    circular_dataset->read_index = 0;
    circular_dataset->write_index = 0;
    circular_dataset->opreation_mode = operation_mode;
    circular_dataset->is_full = false;
}

/**
 * @brief       Test if the circular dataset is empty.
 * @param[in]   circular_dataset  circular datase to operate on
 * @return      0   if not empty
 * @return      1   otherwise
 */
static inline int circular_dataset_empty(const circular_dataset_t *circular_dataset)
{
    return (circular_dataset->read_index == circular_dataset->write_index && !circular_dataset->is_full);
}


/**
 * @brief       Get number of bytes available for reading
 * @param[in]   circular_dataset  circular dataset to operate on
 * @return      number of available data
 */
static inline unsigned int circular_dataset_avail(const circular_dataset_t *circular_dataset)
{
    return (circular_dataset->write_index >= circular_dataset->read_index && !circular_dataset->is_full) ?
           (circular_dataset->write_index - circular_dataset->read_index) :
           (circular_dataset->data_number - circular_dataset->read_index + circular_dataset->write_index);
}

/**
 * @brief       Test if the circular dataset is full
 * @param[in]   circular_dataset  circular dataset to operate on
 * @return      0   if not full
 * @return      1   otherwise
 */
static inline int circular_dataset_full(const circular_dataset_t *circular_dataset)
{
    return circular_dataset->is_full;
}

/**
 * @brief       Get free number in circular dataset
 * @param[in]   circular_dataset  circular dataset to operate on
 * @return      nr of available bytes
 */
static inline unsigned int circular_dataset_free(const circular_dataset_t *circular_dataset)
{
    return (circular_dataset->data_size - circular_dataset_avail(circular_dataset));
}


/**
 * @brief       Get datas from circular dataset
 * @param[in]   circular_dataset  circular dataset to operate on
 * @param[out]  dst datasets to write to
 * @param[in]   n   max number of data to write to @p dst
 * @return      nr of datas written to @p dst
 */
int circular_dataset_get(circular_dataset_t *circular_dataset, void *dst, size_t n);

/**
 * @brief       Add data to circular dataset
 * @param[in]   circular_dataset  Ringbuffer to operate on
 * @param[in]   src dataset to read from
 * @param[in]   n   max number of datas to read from @p src
 * @return      nr of datas read from @p src
 */
int circular_dataset_add(circular_dataset_t *circular_dataset, const void *src, size_t n);

#ifdef __cplusplus
}
#endif

#endif /* CIRCULAR_DATASET_H */
/** @} */
