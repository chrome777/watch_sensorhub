#ifndef __SASOS_FREQ_H__
#define __SASOS_FREQ_H__

/* For craneGT N309 core */
typedef enum {
    N309_CRANEGT_208M = 0,
    N309_CRANEGT_350M,
    N309_CRANEGT_307M,
    N309_CRANEGT_409M
} sasos_cranegt_core_freq_t;

/* For craneLB N309 core */
typedef enum {
    N309_CRANELB_104M = 0,
    N309_CRANELB_52M,
    N309_CRANELB_26M,
    N309_CRANELB_13M,
    N309_CRANELB_6P5M
} sasos_cranelb_core_freq_t;

/* For watchOne N309 core */
typedef enum {
    N309_WATCHONE_100M = 0,
} sasos_watchone_core_freq_t;

uint32_t sasos_core_freq_get(void);

/**
 * @brief   set core freq
 *
 * @param[in]   freq     An integer corresponding to sasos_cranelb_core_freq_t
 * or sasos_cranegt_core_freq_t, sasos_watchone_core_freq_t
 */
void sasos_core_freq_set(int freq);

#endif
