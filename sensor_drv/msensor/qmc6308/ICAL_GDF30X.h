#ifndef ICAL_H_
#define ICAL_H_
#include <stdint.h>
#include <string.h>

typedef float REAL;
/*typedef long long int64_t; */
typedef long long INT64;
/*typedef unsigned long long    uint64_t; */
typedef unsigned long long UINT64;

typedef struct {
    int32_t Offset[3];      /* Magnetic Hard Iron x, y, z offsets */
    int32_t rr;
} TRANSFORM_T;

void qst_ical_init(REAL *calipara);

int convert_magnetic(REAL *raw, REAL *result, REAL *offset, REAL *RR, int8_t *accuracy);

int QST_ORI_progress(float *Acc, float *Mag, float *Ori, int8_t *accuracy);

#endif /* ICAL_H_ */
