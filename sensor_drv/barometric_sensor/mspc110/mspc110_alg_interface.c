#include "mspc110_alg_interface.h"

#ifdef USE_BARO_SENSOR_MSPC110

/*
 * OTP寄存器0x14 - 0x29,16个字节的数据存放已经烧录好的气压计的校准系数和温度的校准系数
 */

static MSPC110_OTP_Typedef GDS1_OTP_Structure;

void mspc110_ads1_init(uint8_t *temp_data)
{
    volatile int temp;

    temp = temp_data[0] << 8 | temp_data[1];
    GDS1_OTP_Structure.s0 = temp * (1.0f / 8192.0f);

    temp = temp_data[2] << 8 | temp_data[3];
    if (temp >= 32768) {
        temp -= 65536;
    }
    GDS1_OTP_Structure.stc1 = temp * (1.0f / 4194304.0f);

    temp = (temp_data[4] & 0x3F) << 8 | temp_data[5];
    if (temp >= 8192) {
        temp -= 16384;
    }
    GDS1_OTP_Structure.stc2 = temp * (1.0f / 536870912.0f);

    temp = temp_data[6] << 8 | temp_data[7];
    if (temp >= 32768) {
        temp -= 65536;
    }
    GDS1_OTP_Structure.ftc1 = temp * (1.0f / 4194304.0f);

    temp = (temp_data[8] & 0x3F) << 8 | temp_data[9];
    if (temp >= 8192) {
        temp -= 16384;
    }
    GDS1_OTP_Structure.ftc2 = temp * (1.0f / 536870912.0f);

    temp = temp_data[10] << 8 | temp_data[11];
    if (temp >= 32768) {
        temp -= 65536;
    }
    GDS1_OTP_Structure.f0 = temp * (1.0f / 32768.0f);

    temp = temp_data[12] << 8 | temp_data[13];
    if (temp >= 32768) {
        temp -= 65536;
    }
    GDS1_OTP_Structure.k2 = temp * (1.0f / 65536.0f);

    temp = (temp_data[14] & 0x0F) << 8 | temp_data[15];
    if (temp >= 2048) {
        temp -= 4096;
    }
    GDS1_OTP_Structure.Tbase = temp * (1.0f / 16.0f);
}

/*110 CALC*/
void mspc110_ads1_calc(int Praw, int Traw, float *Press, float *Temperature)
{
    float deltaT, deltaT_square, Toc, Ptemp, Btemp, Ttemp;

    Ptemp = Praw / 8388608.0;
    Ttemp = Traw / 128.0;
    Toc = 1.1307 * Ttemp + 10.428;
    deltaT = Toc - GDS1_OTP_Structure.Tbase;
    deltaT_square = deltaT * deltaT;

    Btemp = GDS1_OTP_Structure.s0 * (1 + GDS1_OTP_Structure.stc1 * deltaT + GDS1_OTP_Structure.stc2 * deltaT_square) * \
            (Ptemp - (GDS1_OTP_Structure.f0 + GDS1_OTP_Structure.ftc1 * deltaT + GDS1_OTP_Structure.ftc2 * deltaT_square));

    *Press = ((Btemp + GDS1_OTP_Structure.k2 * Btemp * Btemp) * 100000);
    *Temperature = Toc;
}
#endif
