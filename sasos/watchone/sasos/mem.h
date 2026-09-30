#ifndef __SASOS_MEM_H__
#define __SASOS_MEM_H__

#include <stdlib.h>

/**
 * Allocate a block of size "bytes"
 */
void *sasos_mem_malloc(size_t size);

/**
 * Deallocate a block of data.
 */
void sasos_mem_free(void *ptr);

/**
 * Deallocate and reallocate with a different size.
 */
void *sasos_mem_realloc(void *ptr, size_t size);

/**
 * Allocate and clear a block of size "bytes*count"
 */
void *sasos_mem_calloc(size_t nmemb, size_t size);

/**
 * Allocate an aligned memory block.
 */
void *sasos_mem_memalign(size_t alignment, size_t size);

#endif
