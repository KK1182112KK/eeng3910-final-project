/**
 * @file    protection.h
 * @brief   Over-current trips, alarm output and the local fault-reset button.
 *
 * A channel trips when its current is over its limit for
 * OVERCURRENT_SAMPLE_COUNT frames in a row (100 ms at 50 Hz). The trip is
 * latched: the load stays OFF until the reset button is held for
 * FAULT_RESET_HOLD_MS while the system is healthy. The same button clears a
 * sensor fault once the current-sensor signal is plausible again. Faults
 * cannot be cleared over Wi-Fi.
 */
#ifndef PROTECTION_H
#define PROTECTION_H

void Protection_CheckDc(void);       /* once per ADC frame, DC1 and DC2  */
void Protection_CheckAc(void);       /* once per ADC frame, AC1 and AC2  */
void Protection_UpdateAlarm(void);   /* alarm ON if any fault is active  */
void Protection_ResetButton(void);   /* every main-loop pass             */

#endif /* PROTECTION_H */
