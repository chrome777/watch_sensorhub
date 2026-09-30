// Copyright 2017 EPOCHAI Inc. All Rights Reserved.


#include "sleep_os_support.h"

/*//#include <malloc.h>*/
#include <math.h>
#include <string.h>
/*//#include <stdarg.h>*/
#include <stdio.h>
/*//#include <zconf.h>*/


/*//static float fft_re_in_256[256];*/
/*//static float fft_re_out_256[256];*/
/*//static float fft_im_256[256];*/

void  epochai_sleep_memset_sleep(void *dst, int c, size_t n) {
  memset(dst, c, n);
}

void * epochai_sleep_alloc_sleep(size_t size) {
  void *p = malloc(size);
  if (p == NULL) {
    return NULL;
  }
   epochai_sleep_memset_sleep(p, 0, size);
  return p;
}

void * epochai_sleep_memcpy_sleep(void *dst, const void *src, size_t n) {
  return memcpy(dst, src, n);
}

void  epochai_sleep_free_sleep(void *p) {
  free(p);
}

/*//uint64_t  epochai_sleep_get_tid() {
//  return 0;  // Not needed for now
//}*/

float  epochai_sleep_sqrtf_sleep(float v) {
  return sqrtf(v);
}

double  epochai_sleep_log_sleep(double v) {
  return log(v);
}

double  epochai_sleep_pow_sleep(double v, double power) {
  return pow(v, power);
}
