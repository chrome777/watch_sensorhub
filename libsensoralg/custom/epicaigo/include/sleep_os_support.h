// Copyright 2025 EPOCHAI Inc. All Rights Reserved.

#ifndef EPOCHAI_OS_SUPPORT_H_
#define EPOCHAI_OS_SUPPORT_H_

#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BIN_TO_BCD(val) ((((val%100)/10)<<4)+(val%100)%10)
#define MAKE_ALGO_VERSION(main, minor, revision) ((BIN_TO_BCD(main)<<16)+(BIN_TO_BCD(minor)<<8)+BIN_TO_BCD(revision))

#define ARRAY_SIZEOF(arr)  (sizeof(arr) / sizeof((arr)[0]))


/*// SDK Version name string*/
extern const char *sdk_version_name;

/**
 * Memory related.
 */
void* epochai_sleep_alloc_sleep(size_t size);

void* epochai_sleep_memcpy_sleep(void* dst, const void* src, size_t n);

void epochai_sleep_memset_sleep(void* dst, int c, size_t n);

void epochai_sleep_free_sleep(void* p);

/*//uint64_t epochai_sleep_get_tid();*/

/**
 * Common mathematical operations.
 */
float epochai_sleep_sqrtf_sleep(float v);

double epochai_sleep_log_sleep(double v);

double epochai_sleep_pow_sleep(double v, double power);

#ifdef __cplusplus
}
#endif

#endif  /*// EPOCHAI_OS_SUPPORT_H_*/
