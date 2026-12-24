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
| **Open-Loop 50% Duty Step** | `1498.0 RPM`, `tau = 0.190 s` | `1500 RPM`, `tau = 0.200 s` |
| **Unsaturated Linear Step (`1500 → 1600 RPM`)** | `7.1%` OS, `1600.5 RPM` SS, `58.3%` max duty | Linear $\zeta \approx 0.85$ PI response |
| **Load Disturbance (`+600 RPM` @ `1800 RPM`)** | `-134.8 RPM` dip, recovered to `1801.4 RPM` | Full integral recovery |
| **HIL Fault Injection (Lost Pulses @ `1800 RPM`)** | Latched `MODE_FAULT` in `310 ms`, `0.00%` duty | Safe shutdown (no runaway) |
| **Logic Analyzer @ `1800 RPM` (2 MHz)** | PWM `1999.79 Hz` (`60.06%`), Pulses `599.95 Hz` | `2000 Hz` (`60.0%`), `600 Hz` |
| **ESP32 Real-Time Plant Tick (`CH4`)** | `1.0001 ms` (`std = 3.47 us`, `max err = 8.5 us`) | `1.000 ms` periodic step |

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
