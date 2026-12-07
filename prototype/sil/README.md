# Software-in-the-loop test of the presented prototype

`proto_sil.c` compiles the prototype firmware (the application `.c` files in `Core/Src`) **unchanged** on a PC and runs it against models of everything around it, so the parts that could not be checked on the bench can be checked here.

| What | How it is modelled |
|---|---|
| HAL calls | Stand-ins in `stubs/main.h` and `proto_sil.c` (same pin names as the CubeMX `main.h`) |
| Timing | TIM3 interrupt every 20 ms; one ADC rank per `HAL_ADC_Start_IT` (discontinuous mode, 6 ranks); UART at 115200 baud by interrupt; main loop pass every 50 µs |
| DC channels | Supply → load → MOSFET to ground. 47 kΩ / 10 kΩ dividers on both load nodes. ACS712-20A (2.5 V + 100 mV/A) behind a 10 kΩ / 15 kΩ divider. 12-bit ADC, 3.3 V reference |
| ESP32-S3 | Sends `PING` every second, as `../esp32/Smart_Energy_Monitor_ESP32/Smart_Energy_Monitor_ESP32.ino` does, plus scripted commands (`SET`, `LIMIT`, `ALL,OFF`) over USART3 |
| Reset button | PB7 pulled low for a set time |

**Assumed values** (not in the prototype files): 5.0 V load supply, 25 Ω load (0.20 A), 4 Ω for the overload (1.25 A), 0.05 Ω MOSFET on-resistance, 2 mV rms sensor noise. The AC channels need no model: in the firmware they are fixed values.

**Not covered:** the real ADC sampling behaviour, interrupt priorities and latency on the chip, the ESP32-S3 web server and Wi-Fi, and sensor gain error and temperature drift beyond the cases scripted here.

## Run

```
./run.sh        # Linux, macOS or WSL with gcc
```

```
./equiv.sh      # compare this firmware with v1.0 (commit 3d7f32d), output by output
./equiv.sh HEAD~1
```

`build.sh` compiles each firmware file on its own and links it with the bench; `main.c` gets `sil_hooks.h` so its endless loop also advances the simulated clock. `fw_access.h` lists the firmware values the checks read, for both the module version and the original single-file `main.c`.

Results: `results/checks.txt` (one line per check, firmware v1.1 in this folder) and `results/trip_ms.csv` (300 overload runs at random instants within the 20 ms frame). `results/checks_v1.0.txt` holds the same checks run on v1.0 (commit `3d7f32d`); the report's Section 3 table uses those. To repeat it:

```
mkdir -p /tmp/v10 && git -C ../.. archive 3d7f32d prototype/Multi_Channel_Smart_Energy_Monitor/Core | tar -x -C /tmp/v10
./build.sh /tmp/v10/prototype/Multi_Channel_Smart_Energy_Monitor/Core /tmp/proto_sil_v10 legacy
/tmp/proto_sil_v10 300 | grep -v '^TRIP'
```

PASS/FAIL lines check the behaviour the design describes. NOTE lines record behaviour worth knowing that is not a pass/fail requirement.

On the original v1.0 firmware three checks fail (LIMIT acknowledged, UART error recovery, sensor fault cleared by the button); these are the bugs fixed in v1.1.
