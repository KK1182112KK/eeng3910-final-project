# Final project proposal (rev. 2026-10-29)

Text copied from the submitted Word proposal by Alfred Kamara and Kenshin Kotari. Tables follow the text.

UNIVERSITY OF NORTH TEXAS

Multi-Channel Smart AC/DC Power and Energy Monitoring System with Remote Load Control

FINAL PROJECT PROPOSAL

EENG 3910 — Embedded System Design Project

Department of Electrical Engineering

Team: Alfred Kamara and Kenshin Kotari

Proposal revision: October 29, 2026

Project duration: Four weeks; exact submission date to be confirmed

## 1. Introduction and Motivation

This project proposes a modular embedded system that monitors the electrical consumption of multiple independently connected loads, provides a live Wi-Fi dashboard, and enables authorized remote shutoff of individual channels. The STM32 NUCLEO-L476RG will perform measurements, energy calculations, and local fault handling; an ESP32 will provide network connectivity and the user interface. The project extends earlier ADC, timer, interrupt, PWM, and UART coursework into a multi-channel application.

## 2. Problem Statement and Project Scope

Conventional bench measurements make it difficult to track the consumption and status of several loads simultaneously. The proposed solution provides per-channel measurements and switching, cumulative energy totals, and alarm-driven shutoff. Because the project must be completed by two students in four weeks, the validated prototype will prioritize two independently monitored and switched low-voltage DC channels. Two additional channels will demonstrate AC-load monitoring and switching through a safe simulated or isolated low-voltage test interface. Real mains-connected AC operation is a future extension, not a required live demonstration.

## 3. Objectives and Deliverables

- Measure voltage and current separately for each active load channel and calculate watts and watt-hours.

- Support four logical channels in the firmware and dashboard: DC1, DC2, AC1, and AC2; validate two physical DC channels and simulate AC channels within the four-week scope.

- Provide independent remote ON/OFF commands and a global ALL OFF command.

- Set an adjustable overcurrent threshold for each channel; when exceeded for a defined confirmation interval, latch a fault, turn off the affected channel, and activate LED/buzzer and dashboard alerts.

- Implement a local physical stop/disconnect, defined power-up OFF states, communication timeouts, and controlled manual fault reset.

- Log channel state, measurement timestamp, and cumulative energy; compare DC measurements against a digital multimeter.

- Deliver schematic, source code, test results, working demonstration, and final report.

## 4. Proposed System Architecture

DC supply → per-channel fuse/current limit → per-channel current sensor → DC load; voltage sensing is connected across each DC load. Analog measurement signals connect to STM32 ADC inputs. STM32 GPIO drives suitably rated low-voltage MOSFET switching stages through appropriate driver circuitry. The STM32 exchanges framed UART messages with the ESP32, which hosts a password-protected local Wi-Fi dashboard. AC channels are represented using simulated data and a low-voltage isolated switching demonstration; any future real AC sensor must use an appropriate isolated voltage/current transducer.

↓

## 4.1 Load types and switching approach

Important: a DC Hall-effect current sensor such as ACS712 may sense AC current, but its analog output must be appropriately scaled and sampled, and accurate AC real-power measurement additionally requires synchronized voltage and current waveforms. Multiplying Vrms × Irms yields apparent power (VA), not necessarily real power (W).

## 5. Remote Monitoring and Shutoff

The ESP32 dashboard will show each channel’s voltage, current, real power where supported, energy, ON/OFF state, trip threshold, and latest update. The interface will include individual ON/OFF buttons, a prominent ALL OFF control, and an authorized reset action for latched alarms. STM32—not the web browser—will enforce safe switching rules and limits.

The ESP32 sends channel-specific commands (e.g., SET,DC1,OFF) over UART. The STM32 validates the command, checks the fault state, drives the output, and returns an acknowledgement containing the actual relay/switch state. The dashboard must display confirmed state rather than assuming a command succeeded. Local-network access is the baseline; internet-facing access is excluded unless an authenticated secure gateway is added.

## 6. Overcurrent Alarm and Automatic Shutoff

Each channel has a configurable I_limit. For DC channels, when measured current exceeds the threshold for a configurable number of consecutive samples, the STM32 will: (1) immediately command that channel OFF; (2) latch an overcurrent fault; (3) activate the red LED and buzzer; (4) send a fault event to ESP32; and (5) block remote re-energization until the fault is cleared and manually reset. A separate hardware fuse or current-limited supply provides independent protection; firmware-based protection is not a certified safety device.

An example laboratory threshold is 0.80 A for a suitably rated load and sensor, to be finalized after hardware selection. A startup/inrush allowance, hysteresis, and short confirmation interval can reduce false trips, but these must not compromise hardware protection. If ESP32 communication is lost, the STM32 continues local sensing and protection. After power restoration, outputs default OFF until explicitly enabled.

## 7. Engineering Calculations

- DC voltage: Vload = VADC × (R1 + R2) / R2; VADC ≈ ADCcode × Vref / 4095 for 12-bit ADC.

- DC current: I = (Vsensor − Vzero) / S, using calibrated zero-current offset and actual sensor sensitivity.

- DC power per channel: Pk = Vk × Ik (W). Total DC power: Ptotal = ΣPk.

- Energy per channel: Ek,Wh = Σ(Pk × Δtseconds / 3600). Total energy is the sum of per-channel energy.

- AC extension: true average power P = mean[v(t)i(t)] using synchronized isolated samples; apparent power S = Vrms Irms. Energy integrates true power, not apparent power.

- Measurement error (%) = |measured − reference| / |reference| × 100, when the reference is nonzero.

## 8. Hardware and Software Resources

The STM32 ADC input must never exceed its permitted voltage range. Many ACS712 modules require 5 V and may produce outputs incompatible with a 3.3 V ADC unless conditioned. Switching devices must be rated for load voltage, steady-state current, and inrush; inductive DC loads require suitable flyback suppression.

## 9. Software Design and Control States

The STM32 uses a periodic timer for sampling, per-channel ADC processing, energy integration, and protection checks. Each channel has OFF, ON, and FAULT_LATCHED states. Only a validated ON command may transition OFF → ON; any overcurrent transitions ON → FAULT_LATCHED and opens the switch. A manual reset clears the latched fault only after current conditions and operator authorization are safe. UART messages contain channel ID, measurements, state, fault flags, and a sequence number or checksum to detect malformed packets.

## 10. Four-Week Schedule and Team Roles

Responsibilities are proposed and may be redistributed. Both students will review integration, troubleshoot hardware, and participate in final testing and presentation.

## 11. Validation and Acceptance Tests

## 12. Risks, Limitations, and Safety

The greatest risks are time-limited integration, sensor accuracy, unreliable switching, and unsafe AC wiring. To meet the four-week deadline, real mains AC measurement and switching will not be built on a breadboard or improvised relay assembly. If actual 120 V AC monitoring is later required, it will require purpose-rated isolated measurement hardware, certified enclosure and terminals, suitable protective devices, and qualified supervision. The project’s dashboard-based OFF command must not be treated as an emergency isolation device. Local physical disconnect and supply protection remain necessary.

## 13. Expected Results and Conclusion

The final demonstration will show two separately metered DC loads, real-time Wi-Fi monitoring, individual and global remote shutoff, threshold-triggered automatic disconnection, and a latched alarm requiring reset. The interface will also illustrate the planned four-channel AC/DC expansion with two simulated AC loads. The result will be a practical, modular embedded-systems prototype that integrates measurement, control, communications, and fault handling while remaining achievable within four weeks.

## 14. References

- STMicroelectronics, STM32L476xx datasheet and reference manual.

- STMicroelectronics, NUCLEO-L476RG board documentation.

- Espressif Systems, ESP32 technical documentation and web server examples.

- Current-sensor manufacturer datasheet for the specific selected device.

- EENG 3910 course notes and laboratory exercises.

### Table 1

| Channel | Measurement approach | Shutoff approach | Four-week scope |
|---|---|---|---|
| DC1 | Divider + conditioned current sensor | Rated low-side MOSFET / DC switch | Physical |
| DC2 | Divider + conditioned current sensor | Rated low-side MOSFET / DC switch | Physical |
| AC1 | Simulated Vrms/Irms, power and energy | Isolated low-voltage relay demo | Simulation / safe demo |
| AC2 | Simulated Vrms/Irms, power and energy | Isolated low-voltage relay demo | Simulation / safe demo |

### Table 2

| Item | Purpose |
|---|---|
| STM32 NUCLEO-L476RG | ADC sampling, timers, fault state machine, output control |
| ESP32 development board | Wi-Fi, local web dashboard, UART bridge |
| 2 × appropriately conditioned current sensors | Independent DC load current measurements |
| 2 × resistor divider / protection networks | Independent DC voltage measurements |
| 2 × low-voltage DC-rated MOSFET switch stages | Independent DC load shutoff |
| 2 × low-voltage DC test loads | Resistors, LED modules, or small DC fans |
| LED, active buzzer, pushbutton | Local alarm and physical user control |
| Fused/current-limited DC supply, wiring, enclosure | Protected test setup |
| DMM, oscilloscope, PC with CubeIDE | Calibration, validation, programming |
| Optional isolated AC transducers / relay modules | Future mains-rated extension; not required for live demo |

### Table 3

| Week | Alfred Kamara | Kenshin Kotari | Joint milestone |
|---|---|---|---|
| 1 | STM32 pin mapping, two DC sensor circuits | ESP32 dashboard wireframe and UART protocol | Approved architecture and bill of materials |
| 2 | ADC sampling, calibration, power/energy code | Wi-Fi dashboard and message parsing | Two DC channels report independently |
| 3 | MOSFET control, trip logic, local alarm | Remote ON/OFF, ALL OFF, state acknowledgements | Remote shutoff and overcurrent demonstration |
| 4 | Accuracy and fault tests, documentation | AC simulation channels, dashboard polish | Integrated demo, final report, presentation |

### Table 4

| Test | Acceptance evidence |
|---|---|
| Independent load readings | Two DC loads produce distinguishable voltage/current/power/energy data |
| Remote shutoff | Turning DC1 OFF does not turn DC2 OFF; actual state acknowledged |
| ALL OFF | Both physical DC channels de-energize and dashboard reflects confirmation |
| Overcurrent trip | Crossing selected threshold latches alarm and disconnects affected load |
| Fault reset | ON command rejected while fault is latched; explicit reset required |
| Wi-Fi disconnect | Local current protection remains operational |
| Restart | Outputs initialize OFF; no unintended load energization |
| Accuracy | Reference DMM readings and percentage errors recorded |
| AC concept | Two simulated AC channels show RMS, real power assumptions, energy, and switch states |
