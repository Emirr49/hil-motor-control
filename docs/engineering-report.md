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
- **Fault protection & watchdog:**
  - `TIM3_CH3` 1 MHz input capture uses 32-bit overflow extension and a 3-sample median filter to reject single distorted transition pulses.
  - If >100 ms elapses without a pulse (<30 RPM), speed reports `0 RPM` and the capture filter resets.
  - **Latched `MODE_FAULT`:** If commanded duty > 5% and pulses remain missing for 200 ms, the controller latches `MODE_FAULT`, forces PWM to `0%`, clears the integrator, and blinks `PC13` at 5 Hz until explicitly reset to `MODE_IDLE`.
  - **Independent Watchdog (`IWDG`):** ~500 ms timeout refreshed in the 10 ms control loop; all HAL init calls are checked against `HAL_OK` with a fail-safe `Error_Handler()` that disables `TIM1` PWM outputs.

## 3. Signal Interfaces & Timing
- **PWM (`PA8 → GPIO25`):** `TIM1_CH1` at 2.0 kHz (`ARR = 3599`, 0.028% resolution), captured by ESP32 80 MHz MCPWM with critical-section atomic reads and 5 ms static-level fallback for 0%/100% duty.
- **Speed Pulses (`GPIO26 → PB0`):** ESP32 LEDC (`LEDC_USE_APB_CLK`, 13-bit) generating a 50% square wave at $f = \operatorname{round}(\omega / 3)\text{ Hz}$ (10–1200 Hz; 0 Hz below 30 RPM). Frequency updates are rate-limited to at least one full pulse period (min 5 ms) to prevent mid-cycle period distortion during fast transients.
- **Setpoint & Telemetry:** Setpoints are written live to STM32 RAM over ST-Link SWD (XCP-style calibration; ~40–70 ms host CLI write latency is accounted for by logging setpoints after SWD writes complete), while ESP32 streams 100 Hz CSV telemetry and accepts `load`/`fault` commands over `/dev/ttyUSB0`.

## 4. Measured Validation Results
- **Open-loop 50% step (`data/open_loop_step.png`):** Steady state `1498.0 RPM` (0.13% error), $\tau = 0.190\text{ s}$ (at 10 ms telemetry sampling vs. `0.200 s` model).
- **Closed-loop steps (`data/closed_loop_step.png`):**
  - Unsaturated linear step `1500 → 1600 RPM`: `7.1%` overshoot, `1600.5 RPM` steady state, `58.3%` peak duty (validates the $\zeta \approx 0.85$ PI tuning without actuator saturation).
  - Large steps (`0 → 1500`, `1600 → 2500`, `2500 → 1000 RPM`): clean 100% / 0% saturation and smooth transient duty without pulse-distortion glitches.
- **Load disturbance (`data/load_disturbance.png`):** `+600 RPM` load at `1800 RPM` dipped to `1665.2 RPM` (`-134.8 RPM`), duty ramped `60% → 80%`, recovered to `1801.4 RPM`.
- **HIL fault injection (`data/fault_injection.png`):** Cutting speed pulses (`fault 1`) at `1800 RPM` tripped latched `MODE_FAULT` in `310 ms` (100 ms timeout + 200 ms stall timer), cutting PWM to `0.00%` and holding `0.00%` even after pulses were re-enabled.
- **Logic analyzer (`data/logic_trace.png`, 2 MHz):** PWM `1999.79 Hz` (`60.06%` duty), speed pulses `599.95 Hz`, ESP32 1 ms plant step period `1.0001 ms` ($\sigma = 3.47\text{ }\mu\text{s}$, max error `8.5 us`).

## 5. Limitations
- **Unidirectional plant:** Single-channel pulse interface models $\omega \ge 0$ only (no reverse rotation or quadrature direction).
- **Pulse frequency quantization:** Integer Hz LEDC updates ($f = \operatorname{round}(\omega/3)$) introduce a ±1.5 RPM sensor deadband (explaining `1501` / `1801 RPM` steady-state readings when STM32 sees exact `0` error).
- **SWD setpoint injection:** Used instead of UART RX because several Blue Pill header pins were unsoldered; the physical closed loop remains 100% hardware PWM/pulses.
