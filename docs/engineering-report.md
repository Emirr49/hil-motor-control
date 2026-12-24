# Engineering Report — STM32–ESP32 HIL Motor Speed Control

## 1. Plant Model & Discretization (ESP32)
First-order DC motor speed model with additive load disturbance $d_L$ (equivalent RPM drop):

$$\tau \frac{d\omega}{dt} + \omega = K_{\text{dc}} u - d_L, \qquad K_{\text{dc}} = 3000\text{ RPM},\; \tau = 0.20\text{ s},\; u \in [0, 1]$$

Exact Zero-Order Hold (ZOH) discretization at $T_p = 1\text{ ms}$ (`esp_timer` periodic task):

$$\omega[k+1] = a\,\omega[k] + (1 - a)(K_{\text{dc}} u[k] - d_L[k]), \qquad a = e^{-0.001/0.20} = 0.99501248$$

Output is clamped to $\omega \ge 0$ (unidirectional single-channel pulse interface).

## 2. Controller Design (STM32F103C8T6)
Fixed-period $T_c = 10\text{ ms}$ (`TIM4` IRQ flag serviced in `main()`) discrete PI controller:

$$u_{\text{unsat}}[n] = K_p e[n] + I[n], \qquad u[n] = \operatorname{clip}(u_{\text{unsat}}[n], 0, 1)$$

- **Pole-placement gains** ($\omega_n \approx 10\text{ rad/s}$, $\zeta \approx 0.85$): $K_p = 0.00080$, $K_i = 0.00667$.
- **Anti-windup:** Conditional integration (clamping) — integration pauses when $u_{\text{unsat}}$ is saturated and $e[n]$ drives it further into saturation.
- **Missing-pulse handling:** `TIM3_CH3` 1 MHz input capture with 32-bit overflow extension; if >100 ms elapses without a rising edge (<30 RPM), speed reports `0 RPM`.

## 3. Signal Interfaces & Timing
- **PWM (`PA8 → GPIO25`):** `TIM1_CH1` at 2.0 kHz (`ARR = 3599`, 0.028% resolution), captured by ESP32 80 MHz MCPWM with critical-section atomic reads and 5 ms static-level fallback for 0%/100% duty.
- **Speed Pulses (`GPIO26 → PB0`):** ESP32 LEDC (`LEDC_USE_APB_CLK`, 13-bit) generating a 50% square wave at $f = \operatorname{round}(\omega / 3)\text{ Hz}$ (10–1200 Hz; 0 Hz below 30 RPM).
- **Setpoint & Telemetry:** Setpoints are written live to STM32 RAM over ST-Link SWD (XCP-style calibration), keeping STM32 firmware free of telemetry overhead while ESP32 streams 100 Hz CSV ground truth over `/dev/ttyUSB0`.

## 4. Measured Validation Results
- **Open-loop 50% step (`data/open_loop_step.png`):** Steady state `1498.1 RPM` (0.13% error), $\tau = 0.200\text{ s}$ (matches analytical curve).
- **Closed-loop steps (`data/closed_loop_step.png`):** `0 → 1500 RPM` peaked at `1521.8 RPM` (`1.45%` OS), settled to `1501.0 RPM`; clean saturation at 100% and 0% on `2500` and `1000 RPM` steps.
- **Load disturbance (`data/load_disturbance.png`):** `+600 RPM` load at `1800 RPM` dipped to `1669.4 RPM` (`-130.6 RPM`), duty ramped `60% → 80%`, recovered to `1801.4 RPM`.
- **Logic analyzer (`data/logic_trace.png`, 2 MHz):** PWM `1999.79 Hz` (`60.04%` duty), speed pulses `599.86 Hz`, ESP32 1 ms step period `1.0002 ms` ($\sigma = 6.79\text{ }\mu\text{s}$, max error `20.0 us`). Earlier `PB0` probe confirmed STM32 10 ms loop at `100.0 Hz` (~`5 us` execution time).

## 5. Limitations & Unverified Items
- **Unidirectional plant:** Single-channel pulse interface models $\omega \ge 0$ only (no reverse rotation or quadrature direction).
- **Pulse frequency quantization:** Integer Hz LEDC updates ($f = \operatorname{round}(\omega/3)$) introduce ±1.5 RPM steady-state quantization (explaining `1501.0` / `1801.4 RPM`).
- **SWD setpoint injection:** Used instead of UART RX because several Blue Pill header pins were unsoldered; the physical closed loop remains 100% hardware PWM/pulses.
- **Missing-pulse fault recovery:** Implemented via 100 ms timeout and verified during zero-speed startup and disconnected-pin debugging (clean saturation without NaN/overflow), but not logged as a standalone mid-run wire-pull CSV plot.
