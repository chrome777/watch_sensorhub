#ifndef __ALGO_SIMULATOR_H__
#define __ALGO_SIMULATOR_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if STEP_COUNTER_ALGO_ENABLE
//#define STEP_SIMULATOR_TEST_ENABLE 1
#endif

//#define TILT_SIMULATOR_TEST_ENABLE 1

//#define ACTIVITY_RECOGNIZER_SIMULATOR_TEST_ENABLE 1

//#define FALL_DETECTION_SIMULATOR_TEST_ENABLE 1

void create_algo_simulator_thread(void);

#ifdef __cplusplus
}
#endif
#endif
