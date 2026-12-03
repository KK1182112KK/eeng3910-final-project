# Presented prototype: STM32 + ESP32-S3 (Alfred Kamara)

This is the STM32CubeIDE project for the prototype shown in the in-class presentation on 2026-11-30.

- Board: STM32 NUCLEO-L476RG, 80 MHz, TIM3 at 50 Hz (one 6-channel ADC frame every 20 ms).
- DC1 and DC2: ACS712-20A current sensors behind a 10 kΩ / 15 kΩ divider (PA4, PC0), and 47 kΩ / 10 kΩ voltage dividers (PA0, PA1, PB0, PC1). MOSFET load switches on PB3 and PB4.
- AC1 and AC2: software models with fixed values (no AC signal is measured).
- Alarm LED PB5, buzzer PB6, fault-reset button PB7 (hold 1 s).
- USART3 (PC10/PC11, 115200 8N1) to the ESP32-S3 Wi-Fi bridge; USART2 to the PC debug console.
- All application code is in `Core/Src/main.c`.

`esp32/Smart_Energy_Monitor_ESP32/` is the ESP32-S3 Arduino sketch: Wi-Fi access point, password-protected web dashboard (`/`, `/data` JSON, `/command`), PING to the STM32 every second on UART1 (GPIO17 TX, GPIO18 RX, 115200 8N1). The Wi-Fi and dashboard passwords were replaced with `CHANGE_ME` placeholders; set them before flashing. The dashboard has ON/OFF and ALL OFF only; other STM32 commands (for example `LIMIT,AC1,0.50`) are typed into the ESP32's USB serial monitor, which forwards them to the STM32.

`sil/` runs this `main.c` unchanged on a PC against a model of the sensors, loads, timer, ADC and ESP32 link (trip timing, latch and reset, link-loss shutdown). See `sil/README.md`.

## Build

STM32CubeIDE: File > Import > General > Existing Projects into Workspace, select `prototype/Multi_Channel_Smart_Energy_Monitor/`, then Build Project. Build outputs (`Debug/`, `Release/`) are not committed.

## Known issues (not fixed here)

This folder keeps the firmware as it was presented, so these are documented rather than changed:

- A valid `LIMIT,<ch>,<A>` command sets the limit but then falls through to the end of `ESP32_ProcessCommand` and is answered with `ERR,INVALID_COMMAND` instead of an acknowledgement (`main.c`, LIMIT branch has no success reply or `return`).
- There is no `HAL_UART_ErrorCallback`. A USART3 receive overrun makes the HAL abort reception, and nothing re-arms it, so PINGs stop being received and the 5 s timeout then switches every load OFF until reset.
- A sensor fault (`sensorFault`) is never cleared, not even by the reset button; only a power cycle clears it (see `sil/results/checks.txt`).
