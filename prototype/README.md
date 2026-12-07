# Prototype: STM32 + ESP32-S3

This is the STM32CubeIDE project for the prototype demonstrated in class on 2026-11-30. Hardware and the v1.0 firmware and sketch: Alfred Kamara. SIL bench, v1.1 restructuring and bug fixes: Kenshin Kotari.

- Board: STM32 NUCLEO-L476RG, 80 MHz, TIM3 at 50 Hz (one 6-channel ADC frame every 20 ms).
- DC1 and DC2: ACS712-20A current sensors behind a 10 kΩ / 15 kΩ divider (PA4, PC0), and 47 kΩ / 10 kΩ voltage dividers (PA0, PA1, PB0, PC1). MOSFET load switches on PB3 and PB4.
- AC1 and AC2: software models with fixed values (no AC signal is measured).
- Alarm LED PB5, buzzer PB6, fault-reset button PB7 (hold 1 s).
- USART3 (PC10/PC11, 115200 8N1) to the ESP32-S3 Wi-Fi bridge; USART2 to the PC debug console.
- Application code: see "Code layout" below.

`esp32/Smart_Energy_Monitor_ESP32/` is the ESP32-S3 Arduino sketch (in v1.1 the web page is in `dashboard_html.h` and the pins, timings and passwords in `config.h`; open the folder in the Arduino IDE and the three files appear as tabs): Wi-Fi access point, password-protected web dashboard (`/`, `/data` JSON, `/command`), PING to the STM32 every second on UART1 (GPIO17 TX, GPIO18 RX, 115200 8N1). The Wi-Fi and dashboard passwords were replaced with `CHANGE_ME` placeholders; set them in `config.h` before flashing. The v1.1 sketch was checked on a PC with stand-ins for the Arduino Wi-Fi, web server and serial classes: for the same UART traffic and web requests it sends exactly the same bytes and pages as v1.0. It has not been compiled with the ESP32 Arduino core here. The dashboard has ON/OFF and ALL OFF only; other STM32 commands (for example `LIMIT,AC1,0.50`) are typed into the ESP32's USB serial monitor, which forwards them to the STM32.

`sil/` runs the firmware unchanged on a PC against a model of the sensors, loads, timer, ADC and ESP32 link (trip timing, latch and reset, link-loss shutdown). See `sil/README.md`.

## Build

STM32CubeIDE: File > Import > General > Existing Projects into Workspace, select `prototype/Multi_Channel_Smart_Energy_Monitor/`, then Build Project. Build outputs (`Debug/`, `Release/`) are not committed.

## Versions

| Version | What | Where |
|---|---|---|
| v1.0 | Firmware by Alfred Kamara as of 2026-12-02: everything in one 2,076-line `main.c` | commit `3d7f32d` |
| v1.1 | Same firmware split into modules (behaviour proven identical, see below), then three bug fixes | this folder |

v1.1 has only been run on the SIL bench. It has **not** been flashed to the prototype hardware yet.

## Code layout (v1.1)

`Core/Src/main.c` keeps the CubeMX start-up code and a short main loop; the HAL interrupt callbacks at the end of it only forward to the modules.

| File (`Core/Src`, header in `Core/Inc`) | Job |
|---|---|
| `app_config.h` | Every threshold, gain and timing in one place |
| `adc_sampler.c` | TIM3 50 Hz tick, 6-rank ADC frame by interrupt, ADC fault handling |
| `sensor_calibration.c` | ACS712 zero-current calibration at start-up (5 s settle + 4 s average) |
| `dc_meter.c` | DC1/DC2 voltage, current (10-sample moving average), power, energy; sensor plausibility check |
| `ac_model.c` | AC1/AC2 software models (fixed nominal values while ON) |
| `protection.c` | Over-current trip after 5 frames, latch, alarm, reset button |
| `loads.c` | The four channels (`loads[]` table) and the rule for when a load may turn ON |
| `board_io.c` | Alarm LED, buzzer, status LED, reset button |
| `esp32_link.c` | USART3 text protocol with the ESP32-S3 (commands, replies, telemetry, link timeout) |
| `debug_console.c` | USART2 text report for PuTTY once a second |

New `.c` files in `Core/Src` are picked up by the CubeIDE build automatically. If the `.ioc` is regenerated in CubeMX, only `main.c` is touched and everything in it is inside `USER CODE` blocks.

### How v1.0 and v1.1 were compared

`sil/equiv.sh` builds the bench twice, once with the original `main.c` from commit `3d7f32d` and once with the module version, and runs every scenario (308 runs) with a trace of every output-pin change, every UART byte sent and a hash of every pin write. At commit `8c7c7e1` (modules, before the bug fixes) the two traces are identical. To repeat it: `git checkout 8c7c7e1`, then `prototype/sil/equiv.sh 3d7f32d`. On later commits the traces differ on purpose, because of the fixes below.

## Bugs fixed in v1.1

Each fix has a SIL check that fails on v1.0 and passes on v1.1 (`sil/results/checks.txt`).

| Problem in v1.0 | Fix in v1.1 |
|---|---|
| A valid `LIMIT,<ch>,<A>` set the limit, but the branch had no `return`, so the reply was `ERR,INVALID_COMMAND` (after a `DEBUG,...` line) | Replies `ACK,LIMIT,<ch>,<A>`; the debug line is removed |
| No `HAL_UART_ErrorCallback`: one USART3 receive error (for example an overrun) stopped reception for good, PINGs were no longer seen and every load went OFF 5 s later until reset | `HAL_UART_ErrorCallback` drops the damaged line and restarts reception |
| `sensorFault` was never cleared, so a 0.1 s sensor dropout needed a power cycle | Holding the reset button for 1 s clears it once the sensor signal is back in range |

The ESP32-S3 sketch ignores replies other than `ACK,PING`, so it needs no change for the `LIMIT` fix.
