#include <stdint.h>
#include <string.h>
#include "sensorhub_private.h"

void asr_porting_free(void *ptr)
{
    free(ptr);
}

void *asr_porting_malloc(size_t size)
{
    return (void *)malloc(size);
}

void asr_porting_printf(const char *str)
{
    printf("%s", str);
}
