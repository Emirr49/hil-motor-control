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
| **Open-Loop 50% Duty Step** | `1498.1 RPM`, `tau = 0.200 s` | `1500 RPM`, `tau = 0.200 s` |
| **Closed-Loop Step (`0 → 1500 RPM`)** | `1.45%` overshoot, `1501.0 RPM` SS | Zero SS error, bounded OS |
| **Load Disturbance (`+600 RPM` @ `1800 RPM`)** | `-130.6 RPM` dip, recovered to `1801.4 RPM` | Full integral recovery |
| **Logic Analyzer @ `1800 RPM` (2 MHz)** | PWM `1999.79 Hz` (`60.04%`), Pulses `599.86 Hz` | `2000 Hz` (`60.0%`), `600 Hz` |
| **Real-Time Loop Timing** | ESP32 `1.0002 ms` (`std = 6.79 us`); STM32 `10.00 ms` (`~5 us` exec) | `1.0 ms` plant / `10.0 ms` PI |

### Open-Loop Plant Validation (`0% → 50%` Duty Step)
![Open-Loop Step](data/open_loop_step.png)

### Closed-Loop Multi-Step Tracking & Anti-Windup
![Closed-Loop Step](data/closed_loop_step.png)

### Load Disturbance Rejection (`+600 RPM` Step)
![Load Disturbance](data/load_disturbance.png)

### 2 MHz Logic Analyzer Capture (`@ 1800 RPM`)
![Logic Analyzer Trace](data/logic_trace.png)

## Quick Start (Ubuntu 24.04)

### Prerequisites
- **STM32:** `arm-none-eabi-gcc`, `cmake`, `ninja-build`, `STM32_Programmer_CLI` (or `openocd`), and ST official F1 drivers in `~/STM32Cube/F1_Drivers` (`stm32f1xx-hal-driver`, `cmsis-device-f1`, `cmsis-core`).
- **ESP32:** Official [ESP-IDF v5.4](https://github.com/espressif/esp-idf) installed at `~/esp/esp-idf`.
- **Host / Logic Analyzer:** Python 3 (`pyserial`, `numpy`, `matplotlib`) and `sigrok-cli` + `sigrok-firmware-fx2lafw`.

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
