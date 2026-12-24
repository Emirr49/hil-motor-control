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
- **Duty slew limit & anti-windup:** Duty changes are rate-limited to `±0.03` per `10 ms` tick in open and closed loop (`MODE_IDLE` and `MODE_FAULT` bypass the limit and set `0%` immediately). Conditional integration checks against the final slew-limited duty (`u_unsat > duty` / `u_unsat < duty`) so the integrator does not wind up while rate-limited or saturated.
- **Adaptive timeout, fault protection & watchdog:**
  - `TIM3_CH3` 1 MHz input capture uses 32-bit overflow extension and a 3-sample median filter. Capture state resets only on a real timeout (`5×` last valid period clamped to `20–120 ms`; `120 ms` with no valid period yet), preserving single-edge timestamps.
  - **Lost pulses after valid speed:** Holds last duty, freezes integrator (never injects `0 RPM`), and latches `MODE_FAULT` after `50 ms`.
  - **Startup without valid speed:** Runs PI normally with `0 RPM` and latches `MODE_FAULT` if duty stays `> 5%` for `300 ms`.
  - **Latched `MODE_FAULT`:** Forces `0%` PWM immediately, blinks `PC13` at 5 Hz, and rejects direct SWD writes to any mode other than `MODE_IDLE`.
  - **Independent Watchdog (`IWDG`):** ~500 ms timeout refreshed in the 10 ms control loop; all HAL init calls are checked against `HAL_OK` with a fail-safe `Error_Handler()`.

## 3. Signal Interfaces & Timing
- **PWM (`PA8 → GPIO25`):** `TIM1_CH1` at 2.0 kHz (`ARR = 3599`, 0.028% resolution), captured by ESP32 80 MHz MCPWM with critical-section atomic reads and 5 ms static-level fallback for 0%/100% duty.
- **Speed Pulses (`GPIO26 → PB0`):** ESP32 LEDC (`LEDC_USE_APB_CLK`, 13-bit) generating a 50% square wave at $f = \operatorname{round}(\omega / 3)\text{ Hz}$ (10–1200 Hz; 0 Hz below 30 RPM). Pulse start and the first frequency update after start are not rate-limited; subsequent updates are rate-limited to $\ge 1$ full pulse period (min 5 ms) to prevent mid-cycle period distortion.
- **Setpoint & Telemetry:** Setpoints are written live to STM32 RAM over ST-Link SWD (XCP-style calibration; setpoints are logged after SWD writes complete), while ESP32 streams 100 Hz CSV telemetry and accepts `load`/`fault` commands over `/dev/ttyUSB0`.

## 4. Measured Validation Results
- **Open-loop `0 → 50%` duty (`data/open_loop_step.png`):** Steady state `1497.1 RPM`, effective 63.2% time `0.260 s` (includes the `170 ms` `0.03/10 ms` duty slew ramp).
- **Standstill steps (`data/step_0_100.png`, `data/step_0_300.png`, `data/closed_loop_step.png`):**
  - `0 → 100 RPM`: `149.6%` OS (`249.6 RPM` peak), `1.80 s` settle, `100.2 RPM` SS.
  - `0 → 300 RPM`: `42.9%` OS (`428.8 RPM` peak), `0.61 s` settle, `300.8 RPM` SS.
  - `0 → 1500 RPM`: `0.64%` OS (`1509.6 RPM` peak), `0.52 s` settle, `1500.8 RPM` SS.
- **Unsaturated linear step (`1500 → 1600 RPM`, `data/closed_loop_step.png`):** `5.2%` OS (`1605.2 RPM` peak), `0.34 s` settle, `1600.5 RPM` SS, `57.3%` peak duty (validates $\zeta \approx 0.85$ PI tuning without saturation).
- **Load disturbance (`data/load_disturbance.png`):** `+600 RPM` load at `1800 RPM` dipped to `1665.1 RPM` (`-134.9 RPM`), duty ramped `60% → 80%`, recovered to `1801.4 RPM`.
- **Pulse-cut fault injection (`data/fault_injection.png`):** Cutting speed pulses at `1800 RPM` held duty steady (max speed after cut `1801.8 RPM`, zero runaway), tripped latched `MODE_FAULT` in `80 ms` (`20 ms` adaptive timeout + `50 ms` hold + tick), cut PWM to `0.00%`, and rejected a direct SWD write to `MODE_CLOSED_LOOP` (`0.00%` duty after restoring pulses).
- **Logic analyzer (`data/logic_trace.png`, 2 MHz):** PWM `1999.80 Hz` (`60.04%` duty), speed pulses `599.96 Hz`, ESP32 1 ms plant step period `1.0002 ms` ($\sigma = 1.78\text{ }\mu\text{s}$, max error `4.5 us`).

## 5. Limitations
- **Low-speed startup overshoot:** Below `30 RPM` (`10 Hz`) ESP32 outputs no pulses, and STM32 requires two rising edges to measure its first period (~`100 ms` blind startup window). Combined with 3-sample median-filter lag at low pulse rates (`33 Hz` at `100 RPM`), low-speed standstill steps (`0 → 100`, `0 → 300 RPM`) exhibit significant startup overshoot (`149.6%` and `42.9%`).
- **Unidirectional plant:** Single-channel pulse interface models $\omega \ge 0$ only (no reverse rotation or quadrature direction).
- **Pulse frequency quantization:** Integer Hz LEDC updates ($f = \operatorname{round}(\omega/3)$) introduce a ±1.5 RPM sensor deadband.
- **SWD setpoint injection:** Used instead of UART RX because several Blue Pill header pins were unsoldered; the physical closed loop remains 100% hardware PWM/pulses.
