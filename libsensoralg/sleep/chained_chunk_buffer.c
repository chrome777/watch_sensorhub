/*
 * 1. sensorhub 为主副本；libwatch 的缓存行定义和块分配方式不同，不能整文件复制。
 * 2. 跨核传输只传不含指针的 payload，布局变更须两端同步；块分配和 payload 布局都须保证缓存行对齐。
 * 3. 元素定长且不跨块。有效区间为 data[offset, offset + used)，追加从区间末尾写入，
 *    不复用已删前缀，不搬移元素；按下标定位使用各块实际的 item_count，不假定块已填满。
 * 4. 元素读取只返回只读指针，修改用 set_item，以便标记所在块未同步。
 *    pop 删空的头块由下一轮 START 对齐丢弃，仍有数据的头块标记未同步，由 UPDATE 覆盖。
 * 5. init 会重置链，不释放旧块；重初始化前先 clear。clear 保留元素大小和块号进度，可直接继续追加。
 */

/*
 * 链式数据块缓冲区原理
 *
 *   head -> [块 A] -> ... -> [块 B（tail）] -> NULL
 *   块：     [next | synced | 对齐填充 | payload]
 *   payload：[id | used | crc32 | item_count | offset | data[176]]
 *   data：   [已删前缀 | 有效元素 | 剩余空间]
 *                     ^ offset   ^ offset + used
 *
 * init 不分配内存，首次追加或尾块放不下一个完整元素时才分配新块。
 * total_size 是各块 used 的总和，不包含已删前缀和剩余空间；跨核缓存维护覆盖整个 payload。
 *
 * 示例（保存并按下标读取 uint32_t）：
 *
 *   chained_chunk_buffer_t chain = { 0 };
 *   uint32_t item = 123;
 *
 *   if (!chained_chunk_buffer_init(&chain, sizeof(item)) ||
 *       !chained_chunk_buffer_append(&chain, &item)) {
 *       goto out;
 *   }
 *
 *   for (size_t index = 0; index < chain.total_item_count; ++index) {
 *       memcpy(&item, chained_chunk_buffer_get_item(&chain, index), sizeof(item));
 *       // 在此处理读出的 item。
 *   }
 * out:
 *   chained_chunk_buffer_clear(&chain);
 */
#include "chained_chunk_buffer.h"

#include <malloc.h>
#include <stdlib.h>

#include <string.h>

static chained_chunk_buffer_block_t *chained_chunk_buffer_new_block(void)
{
    chained_chunk_buffer_block_t *block = memalign(
        CHAINED_CHUNK_BUFFER_CACHE_LINE_SIZE, sizeof(*block));
    if (block) {
        memset(block, 0, sizeof(*block));
    }
    return block;
}

static void chained_chunk_buffer_link_block(chained_chunk_buffer_t *chain, chained_chunk_buffer_block_t *block)
{
    if (chain->tail) {
        chain->tail->next = block;
    } else {
        chain->head = block;
    }
    chain->tail = block;
}

static uint32_t chained_chunk_buffer_next_id(chained_chunk_buffer_t *chain)
{
    if (++chain->next_block_id == 0) {
        ++chain->next_block_id;
    }
    return chain->next_block_id;
}

bool chained_chunk_buffer_init(chained_chunk_buffer_t *chain, uint32_t item_size)
{
    if (!chain || !item_size || item_size > CHAINED_CHUNK_BUFFER_DATA_SIZE) {
        return false;
    }
    memset(chain, 0, sizeof(*chain));
    chain->single_item_size = item_size;
    return true;
}

void chained_chunk_buffer_free_block(chained_chunk_buffer_block_t *block) // TODO:是否需要考虑对齐
{
    free(block);
}

void chained_chunk_buffer_free_list(chained_chunk_buffer_block_t *block)
{
    while (block) {
        chained_chunk_buffer_block_t *next = block->next;
        chained_chunk_buffer_free_block(block);
        block = next;
    }
}

void chained_chunk_buffer_clear(chained_chunk_buffer_t *chain)
{
    if (!chain) {
        return;
    }
    chained_chunk_buffer_free_list(chain->head);
    chain->head = NULL;
    chain->tail = NULL;
    chain->total_size = 0;
    chain->total_item_count = 0;
}

bool chained_chunk_buffer_pop(chained_chunk_buffer_t *chain)
{
    if (!chain || !chain->head) {
        return false;
    }
    chained_chunk_buffer_block_t *block = chain->head;
    --chain->total_item_count;
    chain->total_size -= chain->single_item_size;
    if (--block->payload.item_count == 0) {
        chain->head = block->next;
        chained_chunk_buffer_free_block(block);
        if (!chain->head) {
            chain->tail = NULL;
        }
    } else {
        block->payload.offset += (uint16_t)chain->single_item_size;
        block->payload.used -= chain->single_item_size;
        block->synced = false;
    }
    return true;
}

bool chained_chunk_buffer_append(chained_chunk_buffer_t *chain, const void *item)
{
    if (!chain || !chain->single_item_size ||
        chain->single_item_size > CHAINED_CHUNK_BUFFER_DATA_SIZE ||
        !item ||
        chain->total_size > SIZE_MAX - chain->single_item_size ||
        chain->total_item_count == SIZE_MAX) {
        return false;
    }

    size_t item_size = chain->single_item_size;
    chained_chunk_buffer_block_t *block = chain->tail;
    if (!block || CHAINED_CHUNK_BUFFER_DATA_SIZE - block->payload.offset - block->payload.used < item_size) {
        block = chained_chunk_buffer_new_block();
        if (!block) {
            return false;
        }
        block->payload.id = chained_chunk_buffer_next_id(chain);
        chained_chunk_buffer_link_block(chain, block);
    }

    memcpy(block->payload.data + block->payload.offset + block->payload.used, item, item_size);
    block->payload.used += (uint32_t)item_size;
    block->payload.item_count++;
    block->synced = false;
    chain->total_size += item_size;
    chain->total_item_count++;
    return true;
}

static chained_chunk_buffer_block_t *chained_chunk_buffer_locate_block(const chained_chunk_buffer_t *chain, size_t *index)
{
    if (!chain || !chain->single_item_size || *index >= chain->total_item_count) {
        return NULL;
    }
    chained_chunk_buffer_block_t *block = chain->head;
    while (*index >= block->payload.item_count) {
        *index -= block->payload.item_count;
        block = block->next;
    }
    return block;
}

const void *chained_chunk_buffer_get_item(const chained_chunk_buffer_t *chain, size_t index)
{
    const chained_chunk_buffer_block_t *block = chained_chunk_buffer_locate_block(chain, &index);
    if (!block) {
        return NULL;
    }
    return block->payload.data + block->payload.offset + index * chain->single_item_size;
}

bool chained_chunk_buffer_set_item(chained_chunk_buffer_t *chain, size_t index, const void *item)
{
    if (!item) {
        return false;
    }
    chained_chunk_buffer_block_t *block = chained_chunk_buffer_locate_block(chain, &index);
    if (!block) {
        return false;
    }
    uint8_t *destination = block->payload.data + block->payload.offset + index * chain->single_item_size;
    /* item 可能就是 get_item 返回的同一元素，用 memmove 避免重叠未定义。 */
    memmove(destination, item, chain->single_item_size);
    block->synced = false;
    return true;
}

const void *chained_chunk_buffer_front(const chained_chunk_buffer_t *chain)
{
    if (!chain || !chain->head) {
        return NULL;
    }
    return chain->head->payload.data + chain->head->payload.offset;
}

const void *chained_chunk_buffer_back(const chained_chunk_buffer_t *chain)
{
    if (!chain || !chain->tail || !chain->single_item_size || !chain->tail->payload.item_count) {
        return NULL;
    }
    return chain->tail->payload.data + chain->tail->payload.offset + chain->tail->payload.used - chain->single_item_size;
}

chained_chunk_buffer_block_t *chained_chunk_buffer_find_block(const chained_chunk_buffer_t *chain,
                                                              uint32_t id,
                                                              chained_chunk_buffer_block_t **prev)
{
    chained_chunk_buffer_block_t *before = NULL;
    if (!chain || !id) return NULL;
    for (chained_chunk_buffer_block_t *block = chain->head; block; block = block->next) {
        if (block->payload.id == id) {
            if (prev) *prev = before;
            return block;
        }
        before = block;
    }
    return NULL;
}

chained_chunk_buffer_block_t *chained_chunk_buffer_detach_block(chained_chunk_buffer_t *chain, uint32_t id)
{
    chained_chunk_buffer_block_t *prev = NULL;
    chained_chunk_buffer_block_t *block = chained_chunk_buffer_find_block(chain, id, &prev);
    if (!block || block->payload.used > chain->total_size ||
        block->payload.item_count > chain->total_item_count) {
        return NULL;
    }
    if (prev) {
        prev->next = block->next;
    } else {
        chain->head = block->next;
    }
    if (chain->tail == block) chain->tail = prev;
    chain->total_size -= block->payload.used;
    chain->total_item_count -= block->payload.item_count;
    block->next = NULL;
    return block;
}

bool chained_chunk_buffer_remove_block(chained_chunk_buffer_t *chain, uint32_t id)
{
    chained_chunk_buffer_block_t *block = chained_chunk_buffer_detach_block(chain, id);
    if (!block) {
        return false;
    }
    chained_chunk_buffer_free_block(block);
    return true;
}

bool chained_chunk_buffer_append_block(chained_chunk_buffer_t *chain, const chained_chunk_buffer_payload_t *data)
{
    if (!chain || !chain->single_item_size || !data || !data->id || !data->used ||
        data->offset > CHAINED_CHUNK_BUFFER_DATA_SIZE ||
        data->used > CHAINED_CHUNK_BUFFER_DATA_SIZE - data->offset ||
        data->offset % chain->single_item_size || data->used % chain->single_item_size ||
        data->item_count != data->used / chain->single_item_size) {
        return false;
    }
    chained_chunk_buffer_block_t *block = chained_chunk_buffer_new_block();
    if (!block) {
        return false;
    }
    memcpy(&block->payload, data, sizeof(chained_chunk_buffer_payload_t));
    /* 接收端链之后也可能作为写端继续追加，新分配的 id 不能与收到的重复。 */
    if (data->id > chain->next_block_id) {
        chain->next_block_id = data->id;
    }
    chained_chunk_buffer_link_block(chain, block);
    chain->total_size += data->used;
    chain->total_item_count += data->item_count;
    return true;
}

bool chained_chunk_buffer_copy_to_buffer(const chained_chunk_buffer_t *chain, void *dst, size_t dst_size)
{
    if (!chain) {
        return false;
    }
    if (chain->total_size == 0) {
        return true;
    }
    if (!dst || dst_size < chain->total_size) {
        return false;
    }
    uint8_t *out = dst;
    for (const chained_chunk_buffer_block_t *block = chain->head; block; block = block->next) {
        if (block->payload.used == 0) {
            continue;
        }
        memcpy(out, block->payload.data + block->payload.offset, block->payload.used);
        out += block->payload.used;
    }
    return true;
}
