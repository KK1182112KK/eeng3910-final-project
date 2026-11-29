# Simulink + Simscape closed-loop simulation

The unchanged firmware core (`FinalProject/Core/Src/fp_core.c`) runs inside Simulink as a C S-function (`fp_sfun.c`), in closed loop with Simscape models of the DC1, DC2 and AC1 circuits.

| Part | What it is |
|---|---|
| `fp_sfun.c` | S-function: compiles `fp_core.c` unchanged, mirrors the 2 kHz TIM2 interrupt of `app_final.c`, models the 12-bit ADC (1 LSB rms noise) |
| `build_model.m` | Builds `fp_system.slx`: Simscape circuits (Foundation library), firmware block, operator commands, logging |
| `run_all_simulink.m` | Compiles, builds, runs the short-circuit scenario, writes `sim/results/simulink_*` |
| `smoke_test.m` | Firmware block alone with fixed currents (no Simscape) |

Run in MATLAB R2025b with Simulink and Simscape, and a C compiler for MEX (MSVC 2022 here):

```
cd sim/simulink
run_all_simulink
```

Scenario: SET DC1 ON and SET DC2 ON at 0.1 s, DC1 jumper closed at 1.0 s and removed at 1.8 s, RESET DC1 at 2.0 s, SET DC1 ON at 2.2 s.

Result (simulation): DC1 2.890 mA and DC2 2.200 mA, both in Simscape and in the firmware reading. With the jumper closed, DC1 draws 6.599 mA, and the firmware latches FAULT 300 ms after the short while DC2 stays ON. After RESET and SET ON, DC1 runs again.

Limits:
- The Foundation-library diode is piecewise linear. The red LED is linearised at the operating point of the SPICE model (Vf = 1.789 V, Ron = 22.9 ohm), so it gives the same 2.89 mA. It does not reproduce the exponential curve away from that point.
- The 2 kHz interrupt is a copy of the one in `app_final.c`, as in the SIL board. The HAL calls and real ADC timing are not covered.
- The short in this run starts exactly at a 100 ms window boundary, so the trip time is 300 ms. Over random short times, the SIL board measured 257 to 356 ms (`sim/results/trip_latency_ms.csv`).
