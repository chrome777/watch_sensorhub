#ifndef __KX122_REG_H__
#define __KX122_REG_H__

#include <stdint.h>

#define KX122_XOUT_L                  0x06
#define KX122_COTR                    0x0c
#define KX122_WHO_AM_I                0x0f
#define KX122_INS2                    0x13
#define KX122_STATUS_REG              0x15
#define KX122_INT_REL                 0x17
#define KX122_CNTL1                   0x18
#define KX122_CNTL2                   0x19
#define KX122_ODCNTL                  0x1b
#define KX122_INC1                    0x1c
#define KX122_INC4                    0x1f
#define KX122_LP_CNTL                 0x35
#define KX122_BUF_CNTL1               0x3a
#define KX122_BUF_CNTL2               0x3b
#define KX122_BUF_STATUS_1            0x3c
#define KX122_BUF_STATUS_2            0x3d
#define KX122_BUF_CLEAR               0x3e
#define KX122_BUF_READ                0x3f
#define KX122_SELF_TEST               0x60

#define KX122_WHO_AM_I_ID             0x1b

#define KX122_INS2_WMI                (1u << 5)
#define KX122_INS2_DRDY               (1u << 4)

#define KX122_STATUS_REG_INT          (1u << 4)

#define KX122_CNTL1_PC1               (1u << 7)
#define KX122_CNTL1_RES               (1u << 6)
#define KX122_CNTL1_DRDYE             (1u << 5)
#define KX122_CNTL1_GSEL_2G           (0u << 3)
#define KX122_CNTL1_GSEL_4G           (1u << 3)
#define KX122_CNTL1_GSEL_8G           (2u << 3)
#define KX122_CNTL1_GSEL_MASK         (3u << 3)

#define KX122_CNTL2_SRST              (1u << 7)
#define KX122_CNTL2_COTC              (1u << 6)

#define KX122_ODCNTL_OSA_12P5         0x00
#define KX122_ODCNTL_OSA_25           0x01
#define KX122_ODCNTL_OSA_50           0x02
#define KX122_ODCNTL_OSA_100          0x03
#define KX122_ODCNTL_OSA_200          0x04
#define KX122_ODCNTL_OSA_400          0x05
#define KX122_ODCNTL_OSA_800          0x06
#define KX122_ODCNTL_OSA_1600         0x07
#define KX122_ODCNTL_OSA_0P781        0x08
#define KX122_ODCNTL_OSA_1P563        0x09
#define KX122_ODCNTL_OSA_3P125        0x0a
#define KX122_ODCNTL_OSA_6P25         0x0b
#define KX122_ODCNTL_OSA_MASK         0x0f

#define KX122_INC1_IEN1               (1u << 5)
#define KX122_INC1_IEA1               (1u << 4)
#define KX122_INC1_STPOL              (1u << 1)
#define KX122_INC5                    0x20
#define KX122_INC6                    0x21
#define KX122_INC5_PWSEL_SHIFT       6
#define KX122_INC5_PWSEL_MASK         (3u << 6)
#define KX122_INC5_IEN2               (1u << 5)
#define KX122_INC5_IEA2               (1u << 4)
#define KX122_INC5_IEL2               (1u << 3)
#define KX122_INC5_ACLR2              (1u << 1)
#define KX122_INC5_ACLR1              (1u << 0)
#define KX122_INC6_DRDYI2             (1u << 4)

#define KX122_INC4_WMI1               (1u << 5)
#define KX122_INC4_DRDYI1             (1u << 4)

#define KX122_LP_CNTL_AVC_16          (4u << 4)

#define KX122_BUF_CNTL2_BUFE          (1u << 7)
#define KX122_BUF_CNTL2_BRES          (1u << 6)
#define KX122_BUF_CNTL2_BFIE          (1u << 5)
#define KX122_BUF_CNTL2_SMP_TH_SHIFT  2
#define KX122_BUF_CNTL2_SMP_TH_MASK   (3u << KX122_BUF_CNTL2_SMP_TH_SHIFT)
#define KX122_BUF_CNTL2_MODE_MASK     0x03
#define KX122_BUF_CNTL2_FIFO          0x00
#define KX122_BUF_CNTL2_STREAM        0x01
#define KX122_BUF_STATUS_2_LEVEL_MASK 0x07

#define KX122_SELF_TEST_OFF           0x00
#define KX122_SELF_TEST_ON            0xca
#define KX122_COTR_RESPONSE_ON        0xaa
#define KX122_COTR_RESPONSE_OFF       0x55

#endif /* __KX122_REG_H__ */
