#ifndef SLEEP_SYNC_H
#define SLEEP_SYNC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sleep_manager.h"
#include "chained_chunk_buffer_sync.h"

typedef enum {
    SYNC_CHAIN_RECORDS = 0,
    SYNC_CHAIN_SEGMENTS = 1,
} sync_chain_id_t;

typedef struct {
    sync_chain_id_t id;
    uint32_t item_size;
    const char *name;
} sync_chain_desc_t;

bool sleep_register_slot(sync_chain_id_t id, chained_chunk_buffer_t *chain);
int sleep_sync_send(void);
int sleep_receive_frame(const chained_chunk_buffer_sync_frame_t *frame);

#endif /* SLEEP_SYNC_H */
