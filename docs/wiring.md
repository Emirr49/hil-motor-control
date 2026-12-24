# Wiring & Signal Interface

All inter-board signals are **3.3 V CMOS** with a **common ground**. Do not connect 5 V pins.

## Inter-Board Connections (3 Wires)

| Signal | Direction | STM32F103C8T6 | ESP32-D0WD-V3 | Spec |
| :--- | :--- | :--- | :--- | :--- |
| **Common GND** | ↔ | `GND` | `GND` | Required reference |
| **Motor PWM** | STM32 → ESP32 | `PA8` (`TIM1_CH1`) | `GPIO25` (MCPWM Cap) | 2.0 kHz, 0–100% duty |
| **Speed Pulses** | ESP32 → STM32 | `PB0` (`TIM3_CH3`) | `GPIO26` (LEDC Out) | 50% sq. wave, $f = \text{RPM}/3$ (0–1000 Hz) |

> **Setpoint injection:** Host writes target RPM / operating mode directly to STM32 RAM over ST-Link SWD (XCP-style live calibration, non-intrusive), keeping the physical closed loop strictly on the 3 hardware wires above. ESP32 handles load disturbance injection and CSV telemetry over `/dev/ttyUSB0`.

## Logic Analyzer Connections (Optional Timing & Verification)

| Channel | Probe Point | What It Measures |
| :--- | :--- | :--- |
| `GND` | Any `GND` | Common ground |
| `CH0` | `PA8` / `GPIO25` | 2 kHz PWM frequency & duty |
| `CH1` | `GPIO26` / `PA0` | Speed pulse frequency |
| `CH2` | STM32 `PB0` | 10 ms PI loop period & ISR execution time |
| `CH3` | ESP32 `GPIO27` | 1 ms plant update period & step time |

## Power & Programming
- **STM32:** Powered and flashed via ST-Link V2 (`SWDIO`, `SWCLK`, `3.3V`, `GND`).
- **ESP32:** Powered, flashed, and logged via onboard CP2102 USB (`/dev/ttyUSB0`).

## Bench & Pinout Reference
- Hardware bench photo: [wiring.jpg](wiring.jpg)
- STM32F103C8T6 pinout: [stm.png](stm.png)
- ESP-32S pinout: [esp.jpg](esp.jpg)
