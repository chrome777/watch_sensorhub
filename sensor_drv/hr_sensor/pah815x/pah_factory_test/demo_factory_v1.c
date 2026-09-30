
#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>

#include "pah_815x_comm.h"

/****************Factory Test ******************** // */
/*Factory Test // */
#include "pah_815x_factory_test_v1.h"       /* ***PPG** // */
#include "pah_815x_cap_factory_test.h"      /* ***Cap** // */

void demo_factory_test_815x_ppg()
{
    uint8_t sensor_pid = 0;

    pah_815x_read_id(&sensor_pid);

    if (sensor_pid == 0x51) {
        LOG_PRINT("ID Check Success. Sensor_pid = 0x%x \n\n", sensor_pid);
    }
    else {
        LOG_PRINT("ID Check Fail.    Sensor_pid = 0x%x \n\n", sensor_pid);
    }

    /*INT_TEST */
    demo_factory_mode(INT_TEST, 0, 0, 0, 0);
    /*Check_Brightness_FPC_Only */
    demo_factory_mode(Check_Brightness_FPC_Only, 0, 0, 0, 0);

    /*Light_Leak_Test */
    demo_factory_mode(Light_Leak_Test, 0, 0, 0, 0);

    /*Check_Brightness_with_mechanical_cover */
    demo_factory_mode(Check_Brightness_with_mechanical_cover, 0x45, 0x45, 0x45, 0x45);

    /*Check_Power Noise */
    demo_factory_mode(Power_Noise_Test, 0, 0, 0, 0);
    sensor_delay_ms(5000);
    /*Stop Factory Test */
    demo_factory_mode(Factory_Test_Stop, 0, 0, 0, 0);
}

/*=======Cap  Factory Test========= // */

void demo_factory_test_815x_cap(void)
{
    /* Cap Full Channel &SNR Test // */
    Full_Channel_SNR_Test();

    /* Cap calibration flow // */
    int16_t cordic_comp = 0;
    int16_t cordic_ref = 0;
    int16_t cap_delta = 0;
    LOG_PRINT("cap_calibrate_flow\n\n");
    cap_calibrate_flow(&cordic_ref, &cordic_comp, &cap_delta);
    LOG_PRINT("cordic_ref = %d,cordic_comp = %d, cap_delta =%d \n\n", cordic_ref, cordic_comp, cap_delta);
}
