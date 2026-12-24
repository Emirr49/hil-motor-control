# HIL Motor Speed Control — System Plan

## Hardware
- **Controller (DUT):** STM32F103C8T6 Blue Pill (SWD via ST-Link V2, 3.25 V verified)
- **Plant + HIL Harness:** ESP32 (`/dev/ttyUSB0`, CP2102) — *variant TBD via `esptool`*
- **Instrumentation:** 24 MHz 8-ch USB Logic Analyzer (`fx2lafw` / `sigrok-cli`)

## Architecture
Physical closed loop runs strictly over 3.3 V hardware signals + common GND. STM32 runs production-style firmware (no telemetry); ESP32 simulates the motor, forwards setpoint commands, and logs ground-truth telemetry to PC.

```mermaid
flowchart LR
    PC["Host PC<br/>Python Logger + Sigrok"]
    LA["24 MHz Logic Analyzer"]

    subgraph STM["STM32F103C8T6 (Controller DUT)"]
        PI["10 ms PI + Anti-Windup"]
        PWM["HW PWM Out (2 kHz)"]
        IC["HW Input Capture"]
        CMD_RX["USART RX (Setpoint)"]
    end

    subgraph ESP["ESP32 (Plant + HIL Harness)"]
        CAP["HW PWM Capture"]
        MODEL["1 ms 1st-Order Motor + Load"]
        PULSE["HW Pulse Gen (0-1000 Hz)"]
        UART["UART0 (PC) + UART2 TX (Cmd)"]
    end

    CMD_RX --> PI --> PWM
    IC --> PI
    PWM -- "3.3V PWM" --> CAP --> MODEL --> PULSE
    PULSE -- "3.3V Pulses" --> IC
    UART -- "1-wire Setpoint" --> CMD_RX
    PC <--> UART
    PWM -. CH0 .-> LA
    PULSE -. CH1 .-> LA
    LA --> PC