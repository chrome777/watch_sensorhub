#ifndef CHAINED_CHUNK_BUFFER_H
#define CHAINED_CHUNK_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sensor_board_api.h"

#define CHAINED_CHUNK_BUFFER_CACHE_LINE_SIZE CACHELINE_SIZE
#define CHAINED_CHUNK_BUFFER_DATA_SIZE 176u


typedef struct {
    uint32_t id; /* 链内唯一的块标识，0 表示无；跨核同步按 id 对齐，不传 next。 */
    uint32_t used; /* 有效数据的字节数。 */
    uint32_t crc32; /* data[offset, offset + used) 的 CRC，跨核同步发送前刷新。 */
    uint16_t item_count; /* 该块中的元素数量。 */
    uint16_t offset; /* 有效数据起点相对 data 的字节偏移。 */
    uint8_t data[CHAINED_CHUNK_BUFFER_DATA_SIZE];
} __attribute__((aligned(CHAINED_CHUNK_BUFFER_CACHE_LINE_SIZE))) chained_chunk_buffer_payload_t;

typedef struct chained_chunk_buffer_block {
    struct chained_chunk_buffer_block *next;
    bool synced;
    chained_chunk_buffer_payload_t payload;
} __attribute__((aligned(CHAINED_CHUNK_BUFFER_CACHE_LINE_SIZE))) chained_chunk_buffer_block_t;

typedef struct chained_chunk_buffer {
    chained_chunk_buffer_block_t *head;
    chained_chunk_buffer_block_t *tail;
    size_t total_size; /* 整条链的有效数据字节数。 */
    size_t total_item_count; /* 整条链的元素数量。 */
    uint32_t single_item_size; /* 单个元素的字节数。 */
    uint32_t next_block_id; /* 最近分配的块 id。 */
} chained_chunk_buffer_t;

bool chained_chunk_buffer_init(chained_chunk_buffer_t *chain, uint32_t item_size);
void chained_chunk_buffer_clear(chained_chunk_buffer_t *chain);
/* 块的内存只能用下面两个函数释放，分配方式随平台不同。 */
/* 只释放这一块，不管 next。 */
void chained_chunk_buffer_free_block(chained_chunk_buffer_block_t *block);
/* 从 block 起沿 next 释放到链尾，block 可为 NULL。 */
void chained_chunk_buffer_free_list(chained_chunk_buffer_block_t *block);
/* 删除队首一个 item，头块删空则释放，否则只前移 offset 并标为未同步；链为 NULL 或空链时返回 false。 */
bool chained_chunk_buffer_pop(chained_chunk_buffer_t *chain);
bool chained_chunk_buffer_append(chained_chunk_buffer_t *chain, const void *item);
/* 索引越界返回 NULL；删除前缀不改变保留元素的地址，但下标会前移；块释放或同步覆盖后旧指针失效。 */
const void *chained_chunk_buffer_get_item(const chained_chunk_buffer_t *chain, size_t index);
/* 按下标覆盖第 index 条并把所在块标为未同步，下次同步会发给接收端。index 越界或 item 为 NULL 返回 false。 */
bool chained_chunk_buffer_set_item(chained_chunk_buffer_t *chain, size_t index, const void *item);
/* 空链返回 NULL；返回指针的有效期与 get_item 相同。 */
const void *chained_chunk_buffer_front(const chained_chunk_buffer_t *chain);
const void *chained_chunk_buffer_back(const chained_chunk_buffer_t *chain);
/* 按 id 查找块；prev 可为 NULL，找到时返回前驱（头块为 NULL）。 */
chained_chunk_buffer_block_t *chained_chunk_buffer_find_block(const chained_chunk_buffer_t *chain,
                                                              uint32_t id,
                                                              chained_chunk_buffer_block_t **prev);
/* 摘下整块并返回（next 置 NULL），由调用方用 free_block 释放；后续块不搬迁，找不到返回 NULL。 */
chained_chunk_buffer_block_t *chained_chunk_buffer_detach_block(chained_chunk_buffer_t *chain, uint32_t id);
/* 摘除并释放整块，后续块不搬迁。 */
bool chained_chunk_buffer_remove_block(chained_chunk_buffer_t *chain, uint32_t id);
/* 按块内容（id、used、data）新建一块挂到尾部，用于接收端按块重建；新块未同步。 */
bool chained_chunk_buffer_append_block(chained_chunk_buffer_t *chain, const chained_chunk_buffer_payload_t *data);
/* 按块顺序把整条链的有效数据连续拷贝到 dst；dst_size 至少为 chain->total_size。 */
bool chained_chunk_buffer_copy_to_buffer(const chained_chunk_buffer_t *chain, void *dst, size_t dst_size);

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(offsetof(chained_chunk_buffer_block_t, payload) % CHAINED_CHUNK_BUFFER_CACHE_LINE_SIZE == 0,
               "payload address must be cache-line aligned for cross-core dcache operations");
_Static_assert(sizeof(chained_chunk_buffer_payload_t) % CHAINED_CHUNK_BUFFER_CACHE_LINE_SIZE == 0,
               "payload size must be cache-line aligned for cross-core dcache operations");
#endif

#endif
