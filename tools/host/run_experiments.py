#!/usr/bin/env python3
"""Run HIL experiments (open-loop, closed-loop, load disturbance, logic trace) and plot results."""
import csv
import glob
import os
import shutil
import struct
import subprocess
import time
import numpy as np
import matplotlib.pyplot as plt
import serial

PORT = os.environ.get("HIL_PORT", "/dev/ttyUSB0")
BAUD = 115200
ELF  = "firmware/stm32/build/stm32_hil.elf"
_cli_candidates = glob.glob("/opt/st/stm32cubeide*/plugins/*cubeprogrammer*/tools/bin/STM32_Programmer_CLI")
CLI  = os.environ.get("STM32_PROGRAMMER_CLI") or shutil.which("STM32_Programmer_CLI") or (_cli_candidates[0] if _cli_candidates else "STM32_Programmer_CLI")
DATA = "data"
os.makedirs(DATA, exist_ok=True)


def load_symbols():
    out = subprocess.check_output(["arm-none-eabi-nm", ELF]).decode()
    return {p[2]: int(p[0], 16) for line in out.splitlines() if len(p := line.split()) == 3}


SYMS = load_symbols()


def f2u32(val: float) -> int:
    return struct.unpack("<I", struct.pack("<f", float(val)))[0]


def swd_w32(name: str, val: int):
    subprocess.run(
        [CLI, "-c", "port=SWD", "mode=HOTPLUG", "-w32", f"0x{SYMS[name]:08x}", f"0x{val:08x}"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True,
    )


def swd_r32(name: str) -> int:
    out = subprocess.check_output(
        [CLI, "-c", "port=SWD", "mode=HOTPLUG", "-r32", f"0x{SYMS[name]:08x}", "4"],
        stderr=subprocess.DEVNULL,
    ).decode()
    tag = f"0x{SYMS[name]:08X}"
    for line in out.splitlines():
        if tag in line.upper() and ":" in line:
            return int(line.split(":")[-1].strip().split()[0], 16)
    return -1


def set_stm_idle():
    swd_w32("mode", 0)
    swd_w32("pi_integral", f2u32(0.0))


def set_stm_open(duty: float):
    swd_w32("open_duty", f2u32(duty))
    swd_w32("mode", 1)


def set_stm_rpm(rpm: float):
    swd_w32("ref_rpm", f2u32(rpm))
    swd_w32("mode", 2)


def run_sequence(ser, events, total_s, csv_path):
    """events: list of (t_s, ref_label, fn)"""
    rows = []
    ser.write(b"fault 0\n")
    ser.write(b"load 0\n")
    ser.write(b"reset\n")
    set_stm_idle()
    time.sleep(0.35)
    ser.reset_input_buffer()

    t_start = time.time()
    t0_ms = None
    ref_val = 0.0
    ev_idx = 0

    while (elapsed := time.time() - t_start) < total_s:
        while ev_idx < len(events) and elapsed >= events[ev_idx][0]:
            _, next_ref, fn = events[ev_idx]
            fn()
            # Update ref_val AFTER SWD write returns so plot reflects actual command arrival
            ref_val = next_ref
            ev_idx += 1
        line = ser.readline().decode(errors="replace").strip()
        parts = line.split(",")
        if len(parts) != 6:
            continue
        try:
            t_ms, flt, duty, rpm, load, hz = (
                int(parts[0]), int(parts[1]), float(parts[2]),
                float(parts[3]), float(parts[4]), int(parts[5]),
            )
        except ValueError:
            continue
        if t0_ms is None:
            t0_ms = t_ms
        rows.append(((t_ms - t0_ms) / 1000.0, ref_val, duty * 100.0, rpm, load, hz, flt))

    ser.write(b"fault 0\n")
    ser.write(b"load 0\n")
    set_stm_idle()

    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "ref_rpm", "pwm_duty_pct", "sim_rpm", "load_rpm", "pulse_hz", "fault_injected"])
        w.writerows(rows)
    return np.array(rows)


def plot_run(arr, title, png_path, show_ref=True, show_ideal_tau=False, show_fault=False):
    t, ref, duty, rpm, load, _, flt = arr.T
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.2, 5.4), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
    ax1.plot(t, rpm, label="Measured Plant Speed (RPM)", lw=2)
    if show_ref:
        ax1.plot(t, ref, "--", label="Setpoint (after SWD write)", lw=1.4)
    if show_ideal_tau:
        step_idx = np.argmax(duty > 10.0)
        t_step = t[step_idx]
        ideal = np.where(t >= t_step, 1500.0 * (1.0 - np.exp(-(t - t_step) / 0.20)), 0.0)
        ax1.plot(t, ideal, ":", label="Analytical 1st-Order (tau=0.20 s)", lw=1.6)
    if show_fault and np.any(flt > 0):
        ax1.fill_between(t, 0, max(rpm) * 1.15, where=(flt > 0), color="tab:red", alpha=0.12, label="Encoder Pulse Cut (Fault Injected)")
    ax1.set_ylabel("Speed (RPM)")
    ax1.set_title(title)
    ax1.grid(True, alpha=0.35)
    ax1.legend(loc="best", fontsize=8.5)

    ax2.plot(t, duty, color="tab:orange", label="STM32 PWM Duty (%)", lw=1.8)
    if np.any(load > 0):
        ax2_r = ax2.twinx()
        ax2_r.fill_between(t, 0, load, color="tab:red", alpha=0.18, label="Load Disturbance (RPM)")
        ax2_r.set_ylabel("Load (RPM)", color="tab:red")
        ax2_r.set_ylim(0, max(load) * 1.4)
    ax2.set_ylabel("PWM Duty (%)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylim(-5, 108)
    ax2.grid(True, alpha=0.35)
    ax2.legend(loc="upper left", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(png_path, dpi=150)
    plt.close(fig)


def capture_logic_trace():
    sr_path = os.path.join(DATA, "logic_trace.sr")
    set_stm_rpm(1800.0)
    time.sleep(1.0)
    subprocess.run(
        ["sigrok-cli", "-d", "fx2lafw", "--config", "samplerate=2000000",
         "--channels", "D0,D1,D3", "--time", "100", "-o", sr_path],
        check=True,
    )
    set_stm_idle()

    raw = subprocess.check_output(["sigrok-cli", "-i", sr_path, "-O", "csv"]).decode()
    data = np.array([[int(x) for x in l.split(",")] for l in raw.splitlines() if l and l[0] in "01"])
    fs = 2_000_000.0

    def rising_periods(sig):
        idx = np.where((sig[:-1] == 0) & (sig[1:] == 1))[0]
        return np.diff(idx) / fs

    p_pwm = rising_periods(data[:, 0])
    p_pls = rising_periods(data[:, 1])
    p_esp = rising_periods(data[:, 2])
    duty_pwm = np.mean(data[:, 0]) * 100.0

    print("\n=== Logic Analyzer Timing (2 MHz, 100 ms window @ 1800 RPM) ===")
    print(f"CH1 PWM (PA8->P25):     freq={1/np.mean(p_pwm):.2f} Hz, duty={duty_pwm:.2f}%")
    print(f"CH2 Pulses (P26->PB0):  freq={1/np.mean(p_pls):.2f} Hz (expected 600 Hz)")
    print(f"CH4 ESP 1ms tick (P27): period={np.mean(p_esp)*1e3:.4f} ms, std={np.std(p_esp)*1e6:.2f} us, max_err={np.max(np.abs(p_esp-1e-3))*1e6:.1f} us")

    # Plot 5 ms zoomed window
    n_plot = int(0.005 * fs)
    t_ms = np.arange(n_plot) / fs * 1e3
    fig, axes = plt.subplots(3, 1, figsize=(8, 4.2), sharex=True)
    labels = [
        ("CH1: STM32 PWM (2 kHz, ~60% duty)", data[:n_plot, 0], "tab:blue"),
        ("CH2: ESP32 Speed Pulses (600 Hz = 1800 RPM)", data[:n_plot, 1], "tab:green"),
        ("CH4: ESP32 1 ms Plant Step Tick", data[:n_plot, 2], "tab:red"),
    ]
    for ax, (lbl, sig, col) in zip(axes, labels):
        ax.step(t_ms, sig, where="post", color=col, lw=1.2)
        ax.set_ylim(-0.2, 1.3)
        ax.set_yticks([0, 1])
        ax.set_ylabel("3.3V")
        ax.set_title(lbl, fontsize=9, loc="left")
        ax.grid(True, alpha=0.3)
    axes[-1].set_xlabel("Time (ms)")
    fig.suptitle("Hardware Logic Analyzer Capture (2 MHz) — Closed-Loop Steady State @ 1800 RPM", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(DATA, "logic_trace.png"), dpi=150)
    plt.close(fig)


def main():
    with serial.Serial(PORT, BAUD, timeout=0.05) as ser:
        time.sleep(0.6)

        print("1/5 Open-loop 50% duty step...")
        ol = run_sequence(ser, [(0.3, 0.0, lambda: set_stm_open(0.50))], 2.0, f"{DATA}/open_loop_step.csv")
        plot_run(ol, "Open-Loop Plant Validation (0% -> 50% Duty Step)", f"{DATA}/open_loop_step.png", show_ref=False, show_ideal_tau=True)
        ss = np.mean(ol[ol[:, 0] > 1.5, 3])
        i0 = np.argmax(ol[:, 2] > 10.0)
        i63 = i0 + np.argmax(ol[i0:, 3] >= 0.632 * ss)
        print(f"    Steady-state={ss:.1f} RPM, measured tau={(ol[i63,0]-ol[i0,0]):.3f} s (model 0.200 s)")

        print("2/5 Closed-loop speed steps (0 -> 1500 -> 1600 [linear] -> 2500 -> 1000 RPM)...")
        cl = run_sequence(ser, [
            (0.3, 1500.0, lambda: set_stm_rpm(1500.0)),
            (1.9, 1600.0, lambda: set_stm_rpm(1600.0)),
            (3.4, 2500.0, lambda: set_stm_rpm(2500.0)),
            (5.0, 1000.0, lambda: set_stm_rpm(1000.0)),
        ], 6.6, f"{DATA}/closed_loop_step.csv")
        plot_run(cl, "Closed-Loop PI Tracking (Large + Unsaturated 1500->1600 RPM Step)", f"{DATA}/closed_loop_step.png")
        seg1 = cl[(cl[:, 0] >= 0.3) & (cl[:, 0] < 1.9)]
        pk1 = np.max(seg1[:, 3])
        ss1 = np.mean(seg1[seg1[:, 0] > 1.4, 3])
        seg_lin = cl[(cl[:, 0] >= 1.9) & (cl[:, 0] < 3.4)]
        pk_lin = np.max(seg_lin[:, 3])
        ss_lin = np.mean(seg_lin[seg_lin[:, 0] > 2.9, 3])
        max_duty_lin = np.max(seg_lin[:, 2])
        print(f"    Step 0->1500:    peak={pk1:.1f} RPM (OS={(pk1-1500)/15:.2f}%), SS={ss1:.1f} RPM")
        print(f"    Step 1500->1600: peak={pk_lin:.1f} RPM (OS={(pk_lin-1600):.1f} RPM = {(pk_lin-1600):.1f}%), SS={ss_lin:.1f} RPM, max_duty={max_duty_lin:.1f}% (unsaturated)")

        print("3/5 Load disturbance rejection (1800 RPM, +600 RPM load)...")
        ld = run_sequence(ser, [
            (0.2, 1800.0, lambda: set_stm_rpm(1800.0)),
            (1.8, 1800.0, lambda: ser.write(b"load 600\n")),
            (3.6, 1800.0, lambda: ser.write(b"load 0\n")),
        ], 5.2, f"{DATA}/load_disturbance.csv")
        plot_run(ld, "Closed-Loop Load Disturbance Rejection (1800 RPM, +600 RPM Load Step)", f"{DATA}/load_disturbance.png")
        dist = ld[(ld[:, 0] >= 1.8) & (ld[:, 0] < 3.6)]
        dip = np.min(dist[:, 3])
        ss_l = np.mean(dist[dist[:, 0] > 3.0, 3])
        print(f"    +600 RPM load: min dip={dip:.1f} RPM (-{1800-dip:.1f} RPM), recovered SS={ss_l:.1f} RPM")

        print("4/5 Fault injection: cut speed pulses @ 1800 RPM (expect latched MODE_FAULT -> 0% duty)...")
        latched_mode = [-1]
        def check_fault_latch():
            latched_mode[0] = swd_r32("mode")
            ser.write(b"fault 0\n")
        fl = run_sequence(ser, [
            (0.2, 1800.0, lambda: set_stm_rpm(1800.0)),
            (1.5, 1800.0, lambda: ser.write(b"fault 1\n")),
            (2.8, 1800.0, check_fault_latch),
        ], 3.8, f"{DATA}/fault_injection.csv")
        plot_run(fl, "HIL Fault Injection: Lost Feedback -> Latched MODE_FAULT (0% Duty)", f"{DATA}/fault_injection.png", show_fault=True)
        post_flt = fl[fl[:, 0] >= 1.5]
        zero_idx = np.argmax(post_flt[:, 2] < 1.0)
        trip_ms = (post_flt[zero_idx, 0] - post_flt[0, 0]) * 1000.0
        end_duty = np.mean(fl[fl[:, 0] > 3.0, 2])
        print(f"    Trip time={trip_ms:.0f} ms, STM32 mode={latched_mode[0]} (3=MODE_FAULT), post-restore duty={end_duty:.2f}% (latched)")

    print("5/5 Logic analyzer 2 MHz capture...")
    capture_logic_trace()
    print("\nAll plots and CSVs saved in data/!")


if __name__ == "__main__":
    main()
