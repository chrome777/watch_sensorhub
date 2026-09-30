#ifndef _LOS_MEMBOX_H
#define _LOS_MEMBOX_H

#include <stdint.h>

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

void LosMemBoxUsage(void);
void LosMemBoxTotalUsage(void);
uint32_t LosMemBoxInit(void);
uint32_t LosMemBoxAdd(void *addr, uint32_t size);
void LosMemBoxDel(void *addr);

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif  /* _LOS_MEMBOX_H */
