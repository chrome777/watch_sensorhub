#ifndef __SASOS_CACHE_H__
#define __SASOS_CACHE_H__

/**
 * @brief       Synchronize data from dcache to memory
 * @param[in]   addr   Starting at address
 * @param[in]   size   Size of synchronization
 */
void sasos_clean_dcache_range(const void *addr, size_t size);

/**
 * @brief       Invalidate the cache data
 * @param[in]   addr   Starting at address
 * @param[in]   size   Size of Invalidate
 */
void sasos_invalidate_dcache_range(const void *addr, size_t size);

/**
 * @brief       Synchronize and invalidate data from dcache to memory
 * @param[in]   addr   Starting at address
 * @param[in]   size   Synchronize and invalidate size
 */
void sasos_clean_invalidate_dcache_range(const void *addr, size_t size);

#endif
