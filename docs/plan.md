# HIL Motor Speed Control — System Plan

## Hardware
- **Controller (DUT):** STM32F103C8T6 Blue Pill (SWD via ST-Link V2, 3.25 V verified)
- **Plant + HIL Harness:** ESP32-D0WD-V3 (`/dev/ttyUSB0`, CP2102)
- **Instrumentation:** 24 MHz 8-ch USB Logic Analyzer (`fx2lafw` / `sigrok-cli`)

## Architecture
Physical closed loop runs strictly over 3.3 V hardware signals + common GND. STM32 runs production-style firmware (no telemetry); setpoints are injected over ST-Link SWD (XCP-style calibration), while ESP32 simulates the motor, injects load/fault disturbances, and logs ground-truth telemetry to PC.

```mermaid
flowchart LR
    PC["Host PC<br/>Python Runner + Sigrok"]
    LA["24 MHz Logic Analyzer"]

    subgraph STM["STM32F103C8T6 (Controller DUT)"]
        PI["10 ms PI + Anti-Windup + Fault Latch"]
        PWM["HW PWM Out (2 kHz, PA8)"]
        IC["HW Input Capture (PB0)"]
    end

    subgraph ESP["ESP32-D0WD-V3 (Plant + HIL Harness)"]
        CAP["HW PWM Capture (GPIO25)"]
        MODEL["1 ms 1st-Order Motor + Load/Fault"]
        PULSE["HW Pulse Gen (GPIO26)"]
        UART["UART0 (PC Telemetry & Cmd)"]
    end

    PI --> PWM
    IC --> PI
    PWM -- "3.3V PWM" --> CAP --> MODEL --> PULSE
    PULSE -- "3.3V Pulses" --> IC
    PC -- "SWD Setpoint" --> PI
    PC <--> UART
    PWM -. CH1 .-> LA
    PULSE -. CH2 .-> LA
    LA --> PC
```