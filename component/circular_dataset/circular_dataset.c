#include <string.h>
#include "circular_dataset.h"

int circular_dataset_get(circular_dataset_t *circular_dataset, void *dst, size_t n)
{
    size_t tmp = n;
    char *p = (char *)dst;

    if (circular_dataset == NULL || circular_dataset->buf == NULL) {
        return -1;
    }

    while (tmp && !circular_dataset_empty(circular_dataset)) {
        memcpy(p, circular_dataset->buf + circular_dataset->data_size * circular_dataset->read_index,
               circular_dataset->data_size);
        p += circular_dataset->data_size;
        ++(circular_dataset->read_index);
        circular_dataset->read_index %= circular_dataset->data_number;
        circular_dataset->is_full = false;
        tmp--;
    }

    return n - tmp;
}

int circular_dataset_add(circular_dataset_t *circular_dataset, const void *src, size_t n)
{
    size_t tmp = n;
    const char *p = (const char *)src;

    if (circular_dataset == NULL || circular_dataset->buf == NULL) {
        return -1;
    }

    while (tmp) {
        if (circular_dataset_full(circular_dataset) && circular_dataset->opreation_mode == CIRCULAR_DATASET_OPMODE_FULL_DISCARD) {
            break;
        }

        memcpy(circular_dataset->buf + circular_dataset->data_size * circular_dataset->write_index, p,
               circular_dataset->data_size);
        ++(circular_dataset->write_index);
        circular_dataset->write_index %= circular_dataset->data_number;
        if (circular_dataset_full(circular_dataset) && circular_dataset->opreation_mode == CIRCULAR_DATASET_OPMODE_FULL_COVER) {
            circular_dataset->read_index = circular_dataset->write_index;
        }
        else if (circular_dataset->write_index == circular_dataset->read_index) {
            circular_dataset->is_full = true;
        }

        p += circular_dataset->data_size;
        tmp--;
    }

    return n - tmp;
}
