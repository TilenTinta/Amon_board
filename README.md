# Amon Board — Flight Controller Hardware and Firmware

Amon Board is the custom flight controller used by the Amon Lander. This repository contains the PCB designs, embedded firmware, hardware documentation, datasheets, and development data for several board generations.

> **Project status:** Active development. Board v2 is the proven STM32F405 platform, Board v3 is the current STM32H743 platform, and Board v4 explores a Zephyr-based controller with a Raspberry Pi CM4 companion computer.

![Amon Board v3](Images/PCB_v3_1.PNG)

> Part of the Amon Lander project:
>
> - **Amon Lander** — overall vehicle, frame, test/control SW, and data  
>   https://github.com/TilenTinta/Amon_Lander  
> - **Amon Link** — PC - drone communications (PCB + firmware)  
>   https://github.com/TilenTinta/Amon_Link  
> - **Amon Ground Control** — desktop GCS for telemetry & control  
>   https://github.com/TilenTinta/Amon_GroundControl_Software

## Overview

Amon Board was created as a learning-focused flight-control platform, with the electronics, firmware, device drivers, telemetry, logging, and control integration developed as part of the wider Amon Lander project.

The hardware has evolved through four generations:

- **Board v1 — ESP32-WROOM-32:** an early prototype that exposed critical design problems and was never released as a working flight controller.
- **Board v2 — STM32F405RGT6:** the first working board and firmware platform.
- **Board v3 — STM32H743VIT6:** a higher-performance revision with an updated power system, integrated radio hardware, additional sensors, and enough processing capacity for advanced control algorithms.
- **Board v4 — Zephyr + Raspberry Pi CM4:** a next-generation architecture under development, separating deterministic real-time control from higher-level companion-computer tasks.

The firmware includes sensor acquisition, state estimation, actuator control, radio communication, telemetry, onboard logging, autonomous-flight logic, and acados-based nonlinear model-predictive control (NMPC).

## Hardware versions

### Board v1 — ESP32-WROOM-32

Board v1 established the original architecture but did not become a usable flight controller.

Key features:

- ESP32-WROOM-32 module
- MPU6050 IMU and BME280 environmental sensor
- VL53L1X time-of-flight, GPS, SPI, and I²C connections
- One NRF24L01+ PA/LNA radio module
- Four servo PWM outputs and one EDF output
- microSD storage, RGB status LED, buzzer, USB-to-serial, and JTAG
- Four-layer PCB with separate 3.3 V and 5 V regulation

![Amon Board v1](Images/PCB_v1_1.png)

### Board v2 — STM32F405

Board v2 is the first working Amon flight controller. It uses an STM32F405RGT6 Cortex-M4 MCU running at up to 168 MHz with 1 MB of flash.

Key features:

- STM32F405RGT6 in LQFP-64
- MPU6050, BME280, HMC5883L, and VL53L1X support
- GPS/calibration connector
- Two NRF24L01+ PA/LNA radio modules
- Four servo PWM outputs and one configurable EDF output
- USB OTG, ten-pin debug header, RGB status LED, external flash, and microSD
- Dual XT60 inputs and regulated 3.3 V and 5 V rails
- Four-layer PCB

The bare-metal firmware uses STM32 HAL where appropriate while retaining custom application drivers and control code. It supports sensor fusion, telemetry, logging, actuator control, and autonomous flight.

![Amon Board v2](Images/PCB_v2_1.PNG)

### Board v3 — STM32H743

Board v3 expands the v2 design around the STM32H743VIT6 Cortex-M7 MCU, running at up to 480 MHz with 2 MB of flash and 1 MB of RAM. The additional computing capacity supports the acados NMPC solver and more advanced autonomous-flight functions.

Key features:

- STM32H743VIT6 in LQFP-100
- MPU6050, BME280, HMC5883L, VL53L1X, and PMW3901 connections
- GPS connector
- Two onboard NRF24L01+ PA/LNA radio paths
- Four servo PWM outputs and one EDF output
- USB-to-serial through CH340G and a ten-pin JTAG/SWD header
- External flash, microSD, RGB and red status LEDs, external LED-module connectors, and an auxiliary connector
- Sequenced and monitored 3.3 V, 5 V, and 7.2 V rails
- Four-layer PCB

The v3 firmware builds on v2 and adds updated drivers, optical-flow support, flight-path execution, expanded diagnostics, and NMPC integration.

![Amon Board v3](Images/PCB_v3_1.PNG)

### Board v4 — Zephyr + Raspberry Pi CM4

Board v4 is an experimental next-generation architecture. A Zephyr-supported MCU is intended to handle deterministic real-time work, while a Raspberry Pi Compute Module 4 handles higher-level services.

Planned MCU responsibilities:

- Sensor acquisition and fusion
- Attitude, rate, actuator, and EDF control loops
- Safety interlocks and failsafes
- Deterministic logging and communication with the companion computer
- Device-tree-based peripheral configuration and diagnostic interfaces

Planned CM4 responsibilities:

- Ground-link and mission services
- High-rate logging and configuration tools
- Navigation-stack expansion
- Future computer-vision or machine-learning experiments

The proposed MCU-to-CM4 connection uses UART as the primary interface, with SPI or CAN available for future expansion. This design is still evolving, so interfaces and component choices may change.

## Version comparison

| Capability | v1 — ESP32 | v2 — STM32F405 | v3 — STM32H743 | v4 — Zephyr + CM4 |
| --- | --- | --- | --- | --- |
| Status | Unsuccessful prototype | Working | Active/current development | Experimental development |
| Main processor | ESP32-WROOM-32 | STM32F405RGT6 | STM32H743VIT6 | Zephyr-supported MCU, TBD |
| Architecture | Standalone | Bare-metal MCU | Bare-metal MCU | Real-time MCU + Linux companion |
| Radio | 1× NRF24L01+ module | 2× NRF24L01+ modules | 2× onboard NRF24L01+ paths | TBD |
| Storage | microSD | External flash + microSD | External flash + microSD | MCU storage + CM4 eMMC |
| Actuator outputs | 4× servo + 1× EDF | 4× servo + 1× EDF | 4× servo + 1× EDF | Controlled by the real-time MCU |
| Control software | Prototype only | Autonomous control | Autonomous control + acados NMPC | Planned Zephyr control modules |
| PCB | Four layers | Four layers | Four layers | TBD |

## Firmware

### STM32F405 firmware

The v2 source is in [`Firmware/Amon_board_firmware-STM32F405`](Firmware/Amon_board_firmware-STM32F405/). It contains the STM32Cube project, custom drivers, communication and logging code, autonomous-flight logic, and generated acados components.

### STM32H743 firmware

The v3 source is in [`Firmware/Amon_board_firmware-STM32H743`](Firmware/Amon_board_firmware-STM32H743/). This is the active high-performance firmware line and includes PMW3901 optical flow, flight-command execution, model selection, NMPC diagnostics, and the generated acados solver.

### Zephyr and CM4 experiments

The v4 work is in [`Firmware/Amon_board_firmware-STM32H743-RPi_CM4`](Firmware/Amon_board_firmware-STM32H743-RPi_CM4/). It currently contains a Zephyr application and custom board definition, build scripts, Docker setup, and early Raspberry Pi-side CMake modules. Treat this area as experimental rather than production-ready.

## Building and flashing

### Board v2 and v3

The STM32 projects include Cube configuration files, linker scripts, startup code, and IDE launch/debug files. A typical workflow is:

1. Open the matching firmware directory in STM32CubeIDE.
2. Select the correct MCU target and build configuration.
3. Build the project and review flash/RAM usage.
4. Connect through the board's JTAG/SWD header with a compatible probe.
5. Flash and debug with STM32CubeIDE, OpenOCD, or the included SEGGER Ozone project.
6. Before connecting actuators, verify the regulated rails, MCU startup, sensor buses, and status LEDs.

Do not flash v2 firmware onto v3 hardware or vice versa. The MCU, pinout, clocks, power monitoring, and peripheral configuration differ.

### Zephyr prototype

Setup and build helpers are available in `Firmware/Amon_board_firmware-STM32H743-RPi_CM4/Zephyr/scripts/`. The custom Zephyr board definition is named `amon_board_v2` internally; this is a development identifier and should not be confused with the STM32F405 hardware generation.

The Zephyr/CM4 implementation is incomplete. Verify the selected target, device tree, pin assignments, and power architecture before building or connecting hardware.

## Calibration and testing

- Verify 3.3 V, 5 V, and servo-supply rails before installing the MCU board in the vehicle.
- Bring up one sensor bus and device at a time; confirm addresses, orientation, sample rates, and error handling.
- Test servo directions and EDF commands with propulsion disabled first.
- Calibrate the IMU, magnetometer, range sensor, and optical-flow sensor for the installed orientation.
- Confirm radio communication, telemetry, onboard logging, and emergency shutdown behavior before powered testing.
- Replay recorded data and compare estimator/controller behavior before deploying control changes to a flight vehicle.
- Progress from bench tests to restrained tests and flight only after all safety checks pass.

## Repository structure

```text
Amon_Board/
├── Data/       # Development and test data
├── Datasheet/  # Component documentation
├── Firmware/   # v2, v3, and experimental v4 firmware
├── Hardware/   # KiCad projects, manufacturing files, and CAD exports
├── Images/     # Board renders and build photographs
├── LICENSE     # MIT license
└── README.md
```

## Roadmap

- Continue validating and tuning the STM32H743 flight firmware and NMPC controller.
- Improve driver robustness, diagnostics, and automated regression testing.
- Cleanly separate generated solver code from handwritten application code.
- Expand hardware-in-the-loop and recorded-flight replay workflows.
- Keep manufacturing outputs, schematics, BOMs, and assembly documentation synchronized.
- Evaluate the Zephyr/CM4 architecture and finalize the v4 MCU and inter-processor interface.

## Safety and disclaimer

This is experimental flight-control hardware and software. It is not certified for safety-critical, commercial, or crewed use. Hardware revisions, interfaces, firmware behavior, and documentation may change without notice.

Always test with propulsion physically disabled first. Use current-limited bench supplies during bring-up, confirm polarity before connecting batteries, provide a reliable emergency shutdown, restrain the vehicle during powered bench tests, and keep people clear of the EDF inlet, exhaust, and moving control surfaces.

## License

The repository is licensed under the [MIT License](LICENSE). Third-party firmware, libraries, footprints, models, and generated components may carry separate licenses; review their license files before redistribution.

## Acknowledgments

- STMicroelectronics and the STM32 ecosystem
- The Zephyr Project and Raspberry Pi communities
- The acados, HPIPM, and BLASFEO projects used by the NMPC toolchain
- Everyone who contributed to hardware assembly, bring-up, testing, and Amon Lander flight development
