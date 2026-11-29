# Simulation of the design study (SPICE, SIL and Simulink)

Three layers, all run by one script:

1. **Circuit (SPICE)**, in `spice/`: ngspice netlists of DC1 (red LED + 470 Ω shunt), DC2 (1 kΩ + 470 Ω), the shorted-load transient, and the AC1 front end (2.2 kΩ, 10 kΩ + 100 nF). Shared models are in `models.inc`.
2. **Firmware (SIL)**, in `sil/`. `sil_board.c` compiles the **unchanged** `FinalProject/Core/Src/fp_core.c` together with:
   - a line-by-line mirror of the 2 kHz TIM2 ISR in `app_final.c`
   - circuit models that use the same values as the SPICE netlists
   - a 12-bit ADC model with noise

   `silboard.py` drives it from Python.
3. **Cross-check**, in `run_all.py`: compares hand calculation, SPICE and the firmware readings, then runs 27 scripted scenarios.

## Run

```
cd sim/sil
gcc -std=c99 -O2 -shared -fPIC -I../../FinalProject/Core/Inc sil_board.c ../../FinalProject/Core/Src/fp_core.c -lm -o libsil.so
#   Windows (MSVC):  cl /O2 /LD /I..\..\FinalProject\Core\Inc sil_board.c ..\..\FinalProject\Core\Src\fp_core.c /Fe:sil.dll
cd ..
python run_all.py                       # results/ : PNGs, crosscheck.csv, scenario_log.txt
python ../dashboard/dashboard.py --sil  # dashboard on the virtual board, http://127.0.0.1:8080
```

## Results (2026-11-28)
- 27 of 27 scenario checks pass.
- The firmware readings match the model within 0.2 %.
- DC1 short: trips in 257 to 356 ms over 300 random short instants. The fast trip (above 2× the limit) takes 2 ms.
- AC1 trips from 1.30 Vpk. Theory says 1.282 Vpk, and the sweep step is 0.02.
- No nuisance trips with up to 20 LSB of ADC noise and a load 4 % under the limit.

## What is modelled, and what is not
- **Real:** all control, measurement math, protection and protocol code (`fp_core.c`).
- **Modelled:** the circuits, and the ADC (it ignores sampling-capacitor effects and assumes a VREFINT calibration).
- **Assumed values:**
  - GPIO output resistance is about 30 Ω (the datasheet gives ≤ 50 Ω at 8 mA).
  - The LED model is a generic red LED with Vf ≈ 1.85 V at 3 mA.
- **Not simulated:** UART timing and interrupt latency on the real MCU. The demo video uses `dashboard.py --sil`, and its captions say so.
