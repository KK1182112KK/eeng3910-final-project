/**
 * @file    loads.h
 * @brief   The four load channels: DC1, DC2 (real MOSFET outputs) and
 *          AC1, AC2 (software models, no hardware output).
 *
 * Each channel keeps its ON/OFF state, latched fault, current limit and
 * the latest measurement, so telemetry and protection can loop over them.
 */
#ifndef LOADS_H
#define LOADS_H

#include <stdint.h>
#include "main.h"

typedef enum
{
    LOAD_DC1 = 0,
    LOAD_DC2,
    LOAD_AC1,
    LOAD_AC2,
    LOAD_COUNT
} LoadId;

#define DC_LOAD_COUNT 2U        /* LOAD_DC1, LOAD_DC2 */

typedef struct
{
    const char    *name;          /* "DC1" ... as used on the serial link  */
    GPIO_TypeDef  *port;          /* MOSFET gate pin, NULL for AC models   */
    uint16_t       pin;

    volatile uint8_t on;          /* 1 = load switched ON                  */
    volatile uint8_t fault;       /* 1 = over-current trip, latched        */
    volatile uint8_t overCount;   /* consecutive frames over the limit     */
    volatile float   currentLimit;/* A                                     */

    volatile float voltage;       /* V                                     */
    volatile float current;       /* A (filtered for DC)                   */
    volatile float power;         /* W (real power for AC)                 */
    volatile float energyWh;      /* Wh since power-up                     */
} Load;

extern Load loads[LOAD_COUNT];

/* Switch one load. An ON request is refused (the load goes OFF) unless the
 * system is healthy, the channel has no latched fault and the reset button
 * is released. */
void  Load_SetState(LoadId id, uint8_t state);
void  Loads_AllOff(void);
Load *Load_FindByName(const char *name);   /* NULL if unknown */

/* True when calibration and measurements are valid and no system fault is
 * active: the common condition for letting any load turn ON. */
uint8_t System_IsHealthy(void);

#endif /* LOADS_H */
