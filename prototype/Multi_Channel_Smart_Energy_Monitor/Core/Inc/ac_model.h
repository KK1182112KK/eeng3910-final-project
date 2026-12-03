/**
 * @file    ac_model.h
 * @brief   AC1/AC2 software models. There is no AC hardware: while a channel
 *          is ON it reports fixed nominal values from app_config.h.
 */
#ifndef AC_MODEL_H
#define AC_MODEL_H

#include "loads.h"

#define AC_LOAD_COUNT 2U

/* Extra AC quantities, index 0 = AC1, 1 = AC2 */
extern volatile float acApparentPower[AC_LOAD_COUNT];   /* VA  */
extern volatile float acReactivePower[AC_LOAD_COUNT];   /* var */

void AC_UpdateMeasurements(void);    /* once per ADC frame */

#endif /* AC_MODEL_H */
