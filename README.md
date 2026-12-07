# EENG 3910 Final Project: Multi-Channel Smart AC/DC Power and Energy Monitor with Remote Load Control

EENG 3910 Embedded System Design, University of North Texas, Fall 2026.
Team: Alfred Kamara and Kenshin Kotari.

An STM32 NUCLEO-L476RG measures two low-voltage DC loads (ACS712 current sensors and voltage
dividers), models two AC loads in software, switches each load through a MOSFET, and trips any
channel that draws too much current. An ESP32-S3 connects to the STM32 over UART and serves a
password-protected Wi-Fi dashboard with ON/OFF and ALL OFF controls. The prototype was
demonstrated live in class on 2026-11-30.

## Folders

| Path | Contents |
|---|---|
| `prototype/Multi_Channel_Smart_Energy_Monitor/` | STM32CubeIDE project for the prototype, firmware v1.1 (nine modules and a configuration header), `.ioc`, HAL drivers |
| `prototype/esp32/` | ESP32-S3 Arduino sketch: Wi-Fi access point, web dashboard, UART bridge. Passwords are `CHANGE_ME` placeholders |
| `prototype/sil/` | Software-in-the-loop bench that runs the prototype firmware unchanged on a PC (`run.sh`, `equiv.sh`, results) |
| `presentation/` | Slides presented in class on 2026-11-30 |
| `docs/proposal.md` | Project proposal (2026-10-29) |
| `FinalProject/`, `test/`, `sim/`, `dashboard/`, `tools/`, `video/` | Design study of an alternative sensing path (report Section 3.4). Not the presented firmware; simulation only, never flashed |

Start with `prototype/README.md` for the hardware, pins, code layout and the v1.1 changes.

## Who did what

Alfred Kamara built the prototype hardware and wrote the original STM32 firmware and the ESP32-S3
sketch (v1.0, commit `3d7f32d`). Kenshin Kotari wrote the SIL bench, reviewed and restructured
the firmware into v1.1 with three bug fixes, and maintains this repository. The commit history
was created by Kenshin Kotari when the code was imported, so it does not show Alfred's authorship
of v1.0.

## Firmware versions

| Version | What | Where |
|---|---|---|
| v1.0 | Firmware as written by Alfred Kamara, one 2,076-line `main.c` | commit `3d7f32d` |
| v1.1 | Same behaviour split into modules (proven identical on the SIL bench), then three bug fixes | `prototype/` on `main` |

v1.1 has been run only on the SIL bench. It has not been built in STM32CubeIDE or flashed to the
prototype yet.

## Build the prototype firmware

1. STM32CubeIDE: File > Import > General > Existing Projects into Workspace, select
   `prototype/Multi_Channel_Smart_Energy_Monitor/`.
2. Right-click the project > Build Project, then Run > Run with the Nucleo connected.
3. For the ESP32-S3, open `prototype/esp32/Smart_Energy_Monitor_ESP32/` in the Arduino IDE, set
   the passwords in `config.h`, and upload.

## Run the SIL checks (Linux, macOS or WSL with gcc)

```
prototype/sil/run.sh        # checks of firmware v1.1, results in prototype/sil/results/
prototype/sil/equiv.sh      # compare with v1.0 output by output
```

See `prototype/sil/README.md` for the v1.0 results and what the bench models.

## Design study (simulation only)

`FinalProject/` holds a separate firmware for a shunt-resistor version of the monitor, with a
portable core (`fp_core.c`), a host unit test, ngspice and Simulink models, a SIL board, a Python
dashboard and two recordings of the dashboard driving the simulated board (`video/`). See
`sim/README.md`. Unit test:

```
gcc -std=gnu99 -Wall -IFinalProject/Core/Inc test/test_fp_core.c FinalProject/Core/Src/fp_core.c -lm -o test_fp_core
./test_fp_core
```
