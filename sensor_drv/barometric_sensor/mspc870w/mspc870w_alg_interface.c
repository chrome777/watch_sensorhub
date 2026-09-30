#include "mspc870w_alg_interface.h"

#ifdef USE_BARO_SENSOR_MSPC870W

/*
 * OTP寄存器0x14 - 0x29,18个字节的数据存放已经烧录好的气压计的校准系数和温度的校准系数
 */

static MSPC870W_OTP_Typedef MSPC870_OTP_Structure;

void mspc870w_ads1_init(uint8_t *temp_data)
{
    volatile int temp;

    //C00   coeff_1
    temp = temp_data[0]<<8 | temp_data[1];
    MSPC870_OTP_Structure.C00 = temp * 2.0 - 10000.0;
    //C10   coeff_2
    temp = temp_data[2]<<8 | temp_data[3];
    MSPC870_OTP_Structure.C10 = temp * (1.0f / 5.0f);
    //C20   coeff_3
    temp = (temp_data[4]&0x3F)<<8 | temp_data[5];
    MSPC870_OTP_Structure.C20 = temp * (1.0f / 1000.0f) - 8.0;
    //C01   coeff_4
    temp = temp_data[6]<<8 | temp_data[7];
    MSPC870_OTP_Structure.C01 = (temp - 32767) * 20.0f;
    //C11   coeff_5
    temp = (temp_data[9])<<8 | temp_data[10];
    MSPC870_OTP_Structure.C11 = temp * (1.0f / 5.0f);
    //C21   coeff_6
    temp = (temp_data[11])<<8 | temp_data[12];
    MSPC870_OTP_Structure.C21 = temp * (1.0f / 100.0f) - 300.0;
    //C02   coeff_7
    temp = (temp_data[13])<<8 | temp_data[15];
    MSPC870_OTP_Structure.C02 = temp - 30000.0;
    //C12   coeff_8
    temp = temp_data[16]<<8 | temp_data[17];
    MSPC870_OTP_Structure.C12 = temp - 30000.0;
}

/*870w CALC*/
void mspc870w_ads1_calc(int32_t Braw, int32_t Tadc, float* Press, float* Temperature)
{
    float Praw,Traw,T;

    if(Braw > 8388607)//Braw补码
    {
        Braw -= 16777216;
    }

    if(Tadc > 16383)//Tadc补码
    {
        Tadc -= 32768;
    }

    T = Tadc /128.0f;
    Traw = T /128.0f;
    Praw = Braw / 262144.0f;
    *Press = MSPC870_OTP_Structure.C00 + MSPC870_OTP_Structure.C10*Praw + MSPC870_OTP_Structure.C20*Praw*Praw +\
             MSPC870_OTP_Structure.C01 * Traw + MSPC870_OTP_Structure.C11 * Traw * Praw+MSPC870_OTP_Structure.C21 * Traw * Praw*Praw +\
             MSPC870_OTP_Structure.C02 * Traw * Traw + MSPC870_OTP_Structure.C12 * Praw * Traw * Traw;

    *Temperature = 1.1307*128*Traw +10.428;
}
#endif
