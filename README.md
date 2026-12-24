# STM32–ESP32 Hardware-in-the-Loop (HIL) Motor Speed Control

A minimal, reproducible real-time Hardware-in-the-Loop (HIL) bench where an **STM32F103C8T6 Blue Pill** runs a 10 ms closed-loop PI speed controller against a **1 ms real-time DC motor plant** simulated on an **ESP32-D0WD-V3** over physical 3.3 V hardware signals.

## Architecture

```mermaid
flowchart LR
    STM["STM32F103C8T6 (Controller DUT)<br/>TIM1 2 kHz PWM • TIM3 Input Capture<br/>TIM4 10 ms PI + Anti-Windup"]
    ESP["ESP32-D0WD-V3 (Real-Time Plant)<br/>MCPWM Capture • 1 ms 1st-Order Model<br/>LEDC Speed Pulses • Load Injection"]
    PC["Host PC (Ubuntu 24.04)<br/>Python Runner/Plotter • sigrok-cli"]
    LA["24 MHz Logic Analyzer"]

    STM -- "3.3V PWM (PA8 → GPIO25)" --> ESP
    ESP -- "3.3V Pulses (GPIO26 → PB0)" --> STM
    PC -- "SWD Setpoint (ST-Link)" --> STM
    ESP <-- "UART Telemetry & Load" --> PC
    STM -. "CH1/CH2" .-> LA
    ESP -. "CH4 (1 ms tick)" .-> LA
    LA --> PC
```

## Measured Hardware Results

| Test | Measured Result | Target / Model |
| :--- | :--- | :--- |
| **Open-Loop `0 → 50%` Duty (slew-limited)** | `1497.1 RPM`, `tau = 0.260 s` (incl. `170 ms` ramp) | `1500 RPM`, plant `tau = 0.200 s` |
| **Standstill `0 → 100 RPM`** | `149.6%` OS, `1.80 s` settle, `100.2 RPM` SS | Low-speed startup (pulse-period lag) |
| **Standstill `0 → 300 RPM`** | `42.9%` OS, `0.61 s` settle, `300.8 RPM` SS | Startup from 0 RPM |
| **Standstill `0 → 1500 RPM`** | `0.64%` OS, `0.52 s` settle, `1500.8 RPM` SS | Slew-limited ramp + anti-windup |
| **Unsaturated Linear (`1500 → 1600 RPM`)** | `5.2%` OS, `0.34 s` settle, `1600.5 RPM` SS, `57.3%` max duty | Linear $\zeta \approx 0.85$ PI response |
| **Load Disturbance (`+600 RPM` @ `1800 RPM`)** | `-134.9 RPM` dip, recovered to `1801.4 RPM` | Full integral recovery |
| **Pulse-Cut Fault @ `1800 RPM`** | `80 ms` trip, `1801.8 RPM` max speed, `0.00%` latched duty | Hold → safe shutdown (no runaway) |
| **Logic Analyzer @ `1800 RPM` (2 MHz)** | PWM `1999.80 Hz` (`60.04%`), Pulses `599.96 Hz` | `2000 Hz` (`60.0%`), `600 Hz` |
| **ESP32 Real-Time Plant Tick (`CH4`)** | `1.0002 ms` (`std = 1.78 us`, `max err = 4.5 us`) | `1.000 ms` periodic step |

### Closed-Loop Tracking (Large + Unsaturated `1500 → 1600 RPM` Step)
![Closed-Loop Step](data/closed_loop_step.png)

### Load Disturbance Rejection (`+600 RPM` Step)
![Load Disturbance](data/load_disturbance.png)

### HIL Fault Injection (Lost Feedback → Latched `MODE_FAULT`)
![Fault Injection](data/fault_injection.png)

### 2 MHz Logic Analyzer Capture (`@ 1800 RPM`)
![Logic Analyzer Trace](data/logic_trace.png)

## Quick Start (Ubuntu 24.04)

### Prerequisites (Tested / Pinned Versions)
- **STM32:** `arm-none-eabi-gcc`, `cmake`, `ninja-build`, `STM32_Programmer_CLI`, and official ST F1 drivers in `~/STM32Cube/F1_Drivers`:
  - `stm32f1xx-hal-driver` (`a56ee24`), `cmsis-device-f1` (`c8e9a4a`), `cmsis-core` (`1f0cb46` / v6.4.0)
- **ESP32:** Official ESP-IDF `v5.4` (`67c1de1e`) at `~/esp/esp-idf`
- **Host / Logic Analyzer:** `pip install -r requirements.txt` and `sigrok-cli` + `sigrok-firmware-fx2lafw`

### Build, Flash & Run
```bash
# 1. Build & flash STM32F103C8T6 over ST-Link SWD
cmake -S firmware/stm32 -B firmware/stm32/build -G Ninja
cmake --build firmware/stm32/build
STM32_Programmer_CLI -c port=SWD mode=UR -w firmware/stm32/build/stm32_hil.elf -v -rst

# 2. Build & flash ESP32-D0WD-V3 over USB UART
source ~/esp/esp-idf/export.sh
cd firmware/esp32 && idf.py set-target esp32 && idf.py -p /dev/ttyUSB0 flash && cd ../..

# 3. Run all HIL experiments, generate plots & capture 2 MHz logic trace
python3 tools/host/run_experiments.py
```

## Documentation
- [Wiring & Pinout](docs/wiring.md) (with bench photo & board pinouts)
- [Engineering Report](docs/engineering-report.md) (model, discretization, PI design, timing, limitations)
- [System Plan](docs/plan.md)
