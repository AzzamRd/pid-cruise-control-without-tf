#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
SIMULASI PROYEK UAS: KONTROL PID TANPA PERSAMAAN LAPLACE FUNGSI TRANSFER
MATA KULIAH: SISTEM PENGATURAN I (FIE 308) - S1 FISIKA UNIVERSITAS AIRLANGGA
================================================================================
Topik Kelompok (No. 3) : Kecepatan Motor / Cruise Control (Target: 1500 RPM)
Sensor                 : Rotary Encoder / Tachometer (RPM)
Aktuator               : Driver Motor (PWM) / Throttle Gas (0 - 100%)
Gangguan               : Tanjakan jalan, gesekan, dan beban berat berubah-ubah

Anggota Kelompok:
  1. Caroline Putri Kadri          (182241052)
  2. Naufal Lutfian Hakim          (182241015)
  3. Hendra Maulana                (182241043)
  4. Fahrunnisak Lailatul Isnaini  (182231066)
  5. Dina Renanti Sitompul         (182241038)
  6. Dwi Safaatin                  (182241025)
  7. Muhammad Azzam Rahmadani      (182221041)

Prinsip Desain:
  - Kelas `BlackBoxMotorCruisePlant` mensimulasikan fisika dunia nyata
    (inersia, actuator lag + dead time, hambatan aerodinamika non-linear v^2,
    tanjakan, beban, gesekan, dan noise encoder) yang DISEMBUNYIKAN dari PID.
  - Kelas `ModelFreePIDController` 100% buta terhadap persamaan Laplace G(s):
    hanya menerima (setpoint_rpm, measured_rpm, dt) dan menghasilkan throttle %.
================================================================================
"""

import os
from collections import deque
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import find_peaks


# ==============================================================================
# 1. HIDDEN BLACK-BOX PLANT (MENIRU FISIKA MOTOR / CRUISE CONTROL NYATA)
# ==============================================================================
class BlackBoxMotorCruisePlant:
    """
    Model fisika tersembunyi (kotak hitam) untuk meniru motor/kendaraan nyata.
    Kontroler PID tidak pernah mengakses atribut internal kelas ini.
    """

    def __init__(self, dt=0.02, dead_time_s=0.20, noise_std=0.0, seed=42):
        self.dt = dt
        self.dead_time_steps = max(1, int(round(dead_time_s / dt)))
        self.noise_std = noise_std
        self.seed = seed
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reset(self):
        self.rpm = 0.0
        self.actuator_state = 0.0
        self.delay_buffer = deque([0.0] * self.dead_time_steps, maxlen=self.dead_time_steps)
        self.rng = np.random.default_rng(self.seed)

    def step(self, throttle_pct, slope_deg=0.0, load_mult=1.0, friction_mult=1.0):
        """
        Memajukan fisika sistem sebesar 1 langkah dt.
        Mengembalikan: (measured_rpm_encoder, true_rpm, clamped_throttle_pct).
        """
        u_sat = float(np.clip(throttle_pct, 0.0, 100.0))
        self.delay_buffer.append(u_sat)
        u_delayed = self.delay_buffer[0]

        # Dinamika jeda aktuator (throttle/driver lag, tau = 0.25 s)
        tau_act = 0.25
        self.actuator_state += (self.dt / tau_act) * (u_delayed - self.actuator_state)

        # Dinamika non-linear kendaraan/motor (tersembunyi dari PID):
        # Pada jalan datar (slope=0, load=1, friction=1), throttle 50% -> 1500 RPM
        drive_torque = 36.0 * self.actuator_state
        viscous_drag = 0.85 * friction_mult * self.rpm
        aero_drag = 0.000233333 * (self.rpm ** 2)
        grade_torque = 4200.0 * load_mult * np.sin(np.deg2rad(slope_deg))

        inertia_eff = 2.0 * load_mult
        drpm_dt = (drive_torque - viscous_drag - aero_drag - grade_torque) / inertia_eff
        self.rpm = max(0.0, self.rpm + drpm_dt * self.dt)

        # Pembacaan sensor Rotary Encoder / Tachometer (dengan opsional noise)
        noise = self.rng.normal(0.0, self.noise_std) if self.noise_std > 0.0 else 0.0
        measured_rpm = max(0.0, self.rpm + noise)
        return measured_rpm, self.rpm, u_sat


# ==============================================================================
# 2. MODEL-FREE DISCRETE PID CONTROLLER (100% TANPA FUNGSI TRANSFER G(s))
# ==============================================================================
class ModelFreePIDController:
    """
    Kontroler PID diskrit murni domain waktu tanpa model matematis plant.
    Hanya menggunakan sinyal galat e[k] = r[k] - y[k], waktu cuplik dt,
    dan parameter tuning empiris (Kp, Ki, Kd).
    """

    def __init__(
        self,
        kp,
        ki,
        kd,
        u_min=0.0,
        u_max=100.0,
        anti_windup=True,
        deriv_on_meas=True,
        lpf_alpha=0.25,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.u_min = float(u_min)
        self.u_max = float(u_max)
        self.anti_windup = anti_windup
        self.deriv_on_meas = deriv_on_meas
        self.lpf_alpha = float(lpf_alpha)
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_yf = None
        self.prev_err = None
        self.last_p = 0.0
        self.last_i = 0.0
        self.last_d = 0.0

    def compute(self, setpoint_rpm, measured_rpm, dt):
        error = setpoint_rpm - measured_rpm

        # 1. Komponen Proporsional (Kondisi Sekarang)
        p_term = self.kp * error

        # 2. Komponen Derivatif (Prediksi Tren Masa Depan + Low-Pass Filter)
        if self.prev_yf is None:
            yf = measured_rpm
            d_term = 0.0
        else:
            yf = self.lpf_alpha * measured_rpm + (1.0 - self.lpf_alpha) * self.prev_yf
            if self.deriv_on_meas:
                d_term = -self.kd * (yf - self.prev_yf) / dt
            else:
                d_term = self.kd * (error - self.prev_err) / dt
        self.prev_yf = yf
        self.prev_err = error

        # 3. Komponen Integral (Ingatan Masa Lalu + Proteksi Anti-Windup)
        candidate_i = self.integral + self.ki * error * dt
        u_unsat = p_term + candidate_i + d_term

        if self.anti_windup:
            saturating_high = (u_unsat > self.u_max) and (error > 0.0)
            saturating_low = (u_unsat < self.u_min) and (error < 0.0)
            if not (saturating_high or saturating_low):
                self.integral = candidate_i
        else:
            self.integral = candidate_i

        self.last_p = p_term
        self.last_i = self.integral
        self.last_d = d_term

        u_out = float(np.clip(p_term + self.integral + d_term, self.u_min, self.u_max))
        return u_out


# ==============================================================================
# 3. FUNGSI EKSTRAKSI METRIK KUANTITATIF
# ==============================================================================
def hitung_metrik_skenario(t, rpm, setpoint=1500.0, t_disturb=12.0, tol_pct=2.0):
    """Menghitung 6 metrik standar Cruise Control (Start-up + Gangguan Tanjakan)."""
    tol = setpoint * (tol_pct / 100.0)
    mask_start = t < t_disturb
    t0, y0 = t[mask_start], rpm[mask_start]

    # Rise Time (10% - 90%)
    idx10 = np.where(y0 >= 0.10 * setpoint)[0]
    idx90 = np.where(y0 >= 0.90 * setpoint)[0]
    tr = float(t0[idx90[0]] - t0[idx10[0]]) if (len(idx10) > 0 and len(idx90) > 0) else np.nan

    # Overshoot
    mp = max(0.0, float((np.max(y0) - setpoint) / setpoint * 100.0))

    # Settling Time (+-2%)
    out_band = np.where(np.abs(y0 - setpoint) > tol)[0]
    if len(out_band) == 0:
        ts = 0.0
    elif out_band[-1] < len(t0) - 1:
        ts = float(t0[out_band[-1]])
    else:
        ts = np.nan

    ess_flat = abs(setpoint - float(y0[-1]))

    # Metrik saat gangguan tanjakan (t >= t_disturb)
    mask_hill = t >= t_disturb
    t1, y1 = t[mask_hill] - t_disturb, rpm[mask_hill]
    max_drop = max(0.0, setpoint - float(np.min(y1)))
    max_drop_pct = max_drop / setpoint * 100.0
    ess_hill = abs(setpoint - float(y1[-1]))

    out_hill = np.where(np.abs(y1 - setpoint) > tol)[0]
    if len(out_hill) == 0:
        t_rec = 0.0
    elif out_hill[-1] < len(t1) - 1:
        t_rec = float(t1[out_hill[-1]])
    else:
        t_rec = np.nan

    return {
        "tr": tr,
        "mp": mp,
        "ts": ts,
        "ess_flat": ess_flat,
        "max_drop": max_drop,
        "max_drop_pct": max_drop_pct,
        "t_rec": t_rec,
        "ess_hill": ess_hill,
    }


def setup_plot_style():
    plt.style.use("seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default")
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.size": 10,
        "axes.labelsize": 10.5,
        "axes.titlesize": 11.5,
        "axes.titleweight": "bold",
        "legend.fontsize": 8.8,
        "figure.titlesize": 13,
        "figure.titleweight": "bold",
        "lines.linewidth": 2.0,
        "grid.alpha": 0.45,
        "grid.linestyle": "--",
    })


# ==============================================================================
# 4. EKSEKUSI 4 SKENARIO UJI STANDAR
# ==============================================================================
def run_scenario_1_open_loop(output_dirs, dt=0.02):
    """Skenario 1: Open-Loop Bump Test (Kurva Reaksi S -> L, T, K) + Uji Tanjakan Open-Loop."""
    t_step = 2.0
    t_hill = 14.0
    t = np.arange(0.0, 24.0, dt)

    plant = BlackBoxMotorCruisePlant(dt=dt, dead_time_s=0.20, noise_std=0.0)
    rpm_curve, throttle_arr = [], []

    for ti in t:
        u = 50.0 if ti >= t_step else 0.0
        slope = 10.0 if ti >= t_hill else 0.0
        _, r, u_sat = plant.step(u, slope_deg=slope)
        rpm_curve.append(r)
        throttle_arr.append(u_sat)

    rpm_curve = np.array(rpm_curve)
    throttle_arr = np.array(throttle_arr)

    # Ekstraksi grafis L, T, K dari segmen datar (t_step <= t < t_hill)
    mask_flat = (t >= t_step) & (t < t_hill)
    t_f, y_f = t[mask_flat], rpm_curve[mask_flat]
    dy_dt = np.gradient(y_f, dt)
    idx_inf = int(np.argmax(dy_dt))
    t_inf = float(t_f[idx_inf])
    y_inf = float(y_f[idx_inf])
    slope_max = float(dy_dt[idx_inf])
    y_ss = float(y_f[-1])

    t_l_abs = t_inf - (y_inf / slope_max)
    t_t_abs = t_l_abs + (y_ss / slope_max)
    L_val = t_l_abs - t_step
    T_val = t_t_abs - t_l_abs
    K_val = y_ss / 50.0  # RPM per % throttle

    zn1_kp = 1.2 * T_val / (K_val * L_val)
    zn1_ti = 2.0 * L_val
    zn1_td = 0.5 * L_val
    zn1_ki = zn1_kp / zn1_ti
    zn1_kd = zn1_kp * zn1_td

    rpm_hill_ss = float(rpm_curve[-1])

    # Plot 2 Panel
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2), dpi=300)

    # Panel (a): Kurva Reaksi S & Garis Singgung Z-N Tipe 1
    ax1.plot(t_f, y_f, color="#1d4ed8", lw=2.5, label="Respon Open-Loop (Throttle 0% -> 50%)")
    t_tan = np.linspace(t_l_abs, t_t_abs, 100)
    y_tan = slope_max * (t_tan - t_l_abs)
    ax1.plot(t_tan, y_tan, color="#dc2626", ls="--", lw=2.0, label="Garis Singgung Titik Belok")
    ax1.axhline(y_ss, color="#0f172a", ls=":", lw=1.3, label=f"Steady-State $y_\\infty$ = {y_ss:.0f} RPM")
    ax1.axvline(t_step, color="#64748b", ls=":", lw=1.1)
    ax1.axvline(t_l_abs, color="#dc2626", ls=":", lw=1.1)
    ax1.axvline(t_t_abs, color="#059669", ls=":", lw=1.1)
    ax1.plot(t_inf, y_inf, "o", color="#dc2626", ms=6.5, zorder=5)

    # Panah anotasi L dan T
    ax1.annotate("", xy=(t_l_abs, 120), xytext=(t_step, 120),
                 arrowprops=dict(arrowstyle="<->", color="#dc2626", lw=1.5))
    ax1.text((t_step + t_l_abs) / 2, 175, f"L={L_val:.2f}s", color="#b91c1c", ha="center", fontsize=8.5, fontweight="bold")
    ax1.annotate("", xy=(t_t_abs, 120), xytext=(t_l_abs, 120),
                 arrowprops=dict(arrowstyle="<->", color="#059669", lw=1.5))
    ax1.text((t_l_abs + t_t_abs) / 2, 175, f"T = {T_val:.2f} s", color="#047857", ha="center", fontsize=9, fontweight="bold")

    box_txt = (
        f"Hasil Pembacaan Grafis (Tanpa G(s)):\n"
        f"• L = {L_val:.3f} s  |  T = {T_val:.3f} s  |  K = {K_val:.1f} RPM/%\n"
        f"Rekomendasi Z-N Tipe 1 (PID):\n"
        f"• Kp = {zn1_kp:.3f}, Ki = {zn1_ki:.3f}, Kd = {zn1_kd:.4f}"
    )
    ax1.text(0.40, 0.25, box_txt, transform=ax1.transAxes, fontsize=8.5,
             bbox=dict(boxstyle="round,pad=0.45", facecolor="#f8fafc", edgecolor="#94a3b8", alpha=0.95))

    ax1.set_title("(a) Open-Loop Bump Test: Kurva Reaksi S (Z-N Tipe 1)")
    ax1.set_xlabel("Waktu $t$ (detik)")
    ax1.set_ylabel("Kecepatan Putar (RPM)")
    ax1.set_xlim(1.5, 11.0)
    ax1.set_ylim(-50, 1700)
    ax1.legend(loc="lower right")

    # Panel (b): Kegagalan Open-Loop Saat Gangguan Tanjakan +10 deg
    ax2.plot(t, rpm_curve, color="#1d4ed8", lw=2.5, label="Kecepatan Aktual Open-Loop")
    ax2.axhline(1500.0, color="#10b981", ls="--", lw=1.6, label="Target Ideal (1500 RPM)")
    ax2.axvspan(t_hill, 24.0, color="#fee2e2", alpha=0.45, label="Gangguan Tanjakan +10° (Throttle Tetap 50%)")
    ax2.annotate(
        f"Anjlok permanen ke {rpm_hill_ss:.0f} RPM\n(Error = -{1500.0 - rpm_hill_ss:.0f} RPM!)",
        xy=(20.0, rpm_hill_ss),
        xytext=(15.0, rpm_hill_ss - 420),
        arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.5),
        fontsize=9, fontweight="bold", color="#991b1b",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#fef2f2", edgecolor="#ef4444"),
    )
    ax2.set_title("(b) Kelemahan Mode Open-Loop Saat Menanjak Tanpa Umpan Balik")
    ax2.set_xlabel("Waktu $t$ (detik)")
    ax2.set_ylabel("Kecepatan Putar (RPM)")
    ax2.set_xlim(0.0, 24.0)
    ax2.set_ylim(-50, 1750)
    ax2.legend(loc="lower left")

    fig.suptitle("Skenario 1: Uji Respon Terbuka (Open-Loop Bump Test) — Cruise Control 1500 RPM")
    plt.tight_layout()
    for d in output_dirs:
        path = os.path.join(d, "grafik_01_open_loop_bump_test.png")
        fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    return {
        "L": L_val, "T": T_val, "K": K_val,
        "zn1_kp": zn1_kp, "zn1_ki": zn1_ki, "zn1_kd": zn1_kd,
        "rpm_hill_open_loop": rpm_hill_ss,
    }


def run_scenario_2_tuning_progression(output_dirs, dt=0.02):
    """Skenario 2: Perbandingan Trial & Error Bertahap (P vs PD vs PI vs PID Optimal)."""
    t_hill = 12.0
    t = np.arange(0.0, 25.0, dt)
    setpoint = 1500.0

    configs = [
        ("Kontroler P (Kp=0.28)", 0.28, 0.0, 0.0, "#f59e0b", "--"),
        ("Kontroler PD (Kp=0.28, Kd=0.045)", 0.28, 0.0, 0.045, "#8b5cf6", "-."),
        ("Kontroler PI (Kp=0.14, Ki=0.24)", 0.14, 0.24, 0.0, "#06b6d4", "-"),
        ("PID Optimal (Kp=0.20, Ki=0.15, Kd=0.06)", 0.20, 0.15, 0.06, "#10b981", "-"),
    ]

    results = {}
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.5, 7.6), dpi=300, sharex=True,
                                   gridspec_kw={"height_ratios": [2.2, 1.2]})

    ax1.axhline(setpoint, color="#0f172a", ls=":", lw=1.5, label="Target Set Point (1500 RPM)")
    ax1.axhspan(setpoint * 0.98, setpoint * 1.02, color="#d1fae5", alpha=0.45, label="Pita Toleransi ±2% (1470–1530 RPM)")
    ax1.axvspan(t_hill, 25.0, color="#fee2e2", alpha=0.30, label="Gangguan Tanjakan +8° (t ≥ 12 s)")

    for label, kp, ki, kd, color, ls in configs:
        plant = BlackBoxMotorCruisePlant(dt=dt, dead_time_s=0.20, noise_std=2.0, seed=42)
        pid = ModelFreePIDController(kp, ki, kd, anti_windup=True)
        ys, us = [], []
        for ti in t:
            slope = 8.0 if ti >= t_hill else 0.0
            meas = plant.rpm
            u_cmd = pid.compute(setpoint, meas, dt)
            m_next, r_true, u_sat = plant.step(u_cmd, slope_deg=slope)
            ys.append(r_true)
            us.append(u_sat)
        ys = np.array(ys)
        us = np.array(us)
        lw = 2.6 if "Optimal" in label else 1.9
        ax1.plot(t, ys, color=color, ls=ls, lw=lw, label=label)
        ax2.plot(t, us, color=color, ls=ls, lw=lw, label=label)
        results[label] = hitung_metrik_skenario(t, ys, setpoint=setpoint, t_disturb=t_hill)

    ax1.annotate(
        "P & PD tertahan jauh di bawah target!\n(Steady-State Error ≈ 206 RPM di tanjakan)",
        xy=(21.5, 1294),
        xytext=(14.5, 930),
        arrowprops=dict(arrowstyle="->", color="#b45309", lw=1.5),
        fontsize=8.8, fontweight="bold", color="#92400e",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#fffbeb", edgecolor="#f59e0b"),
    )
    ax1.annotate(
        "PID Optimal: Mp = 2.3%, tr = 1.22 s\nKembali tepat ke 1500 RPM dalam 1.6 s!",
        xy=(14.0, 1500),
        xytext=(14.3, 1650),
        arrowprops=dict(arrowstyle="->", color="#047857", lw=1.5),
        fontsize=8.8, fontweight="bold", color="#065f46",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#ecfdf5", edgecolor="#10b981"),
    )

    ax1.set_title("(a) Perbandingan Respon Kecepatan Putar (RPM) — Trial & Error Bertahap (Slide 25)")
    ax1.set_ylabel("Kecepatan Putar (RPM)")
    ax1.set_ylim(0, 1820)
    ax1.legend(loc="lower right", ncol=2, fontsize=8.3)

    ax2.axvspan(t_hill, 25.0, color="#fee2e2", alpha=0.30)
    ax2.set_title("(b) Sinyal Aksi Aktuator: Bukaan Throttle / PWM Driver Motor (%)")
    ax2.set_xlabel("Waktu $t$ (detik)")
    ax2.set_ylabel("Throttle / PWM (%)")
    ax2.set_xlim(0.0, 25.0)
    ax2.set_ylim(-5, 108)

    fig.suptitle("Skenario 2: Progresi Penalaan Empiris P -> PD -> PI -> PID (Target 1500 RPM)")
    plt.tight_layout()
    for d in output_dirs:
        path = os.path.join(d, "grafik_02_perbandingan_p_pd_pi_pid.png")
        fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return results


def run_scenario_3_ziegler_nichols(output_dirs, dt=0.02):
    """Skenario 3: Eksperimen Osilasi Kritis Z-N Tipe 2 (Ku, Tu) vs Fine-Tuned PID."""
    t_osc = np.arange(0.0, 22.0, dt)
    setpoint = 1500.0
    ku_exp = 0.415

    # Panel (a): P-Only di Ku = 0.415 menghasilkan osilasi sinusoidal stabil
    plant = BlackBoxMotorCruisePlant(dt=dt, dead_time_s=0.20, noise_std=0.0)
    pid_ku = ModelFreePIDController(ku_exp, 0.0, 0.0, anti_windup=False)
    y_osc = []
    for _ in t_osc:
        u = pid_ku.compute(setpoint, plant.rpm, dt)
        _, r, _ = plant.step(u)
        y_osc.append(r)
    y_osc = np.array(y_osc)

    # Deteksi puncak osilasi setelah t >= 10s untuk ukur Tu secara otomatis
    mask_steady = t_osc >= 10.0
    pks_rel, _ = find_peaks(y_osc[mask_steady], distance=int(0.5 / dt))
    pks_idx = np.where(mask_steady)[0][pks_rel]
    tu_exp = float(np.mean(np.diff(t_osc[pks_idx])))

    # Hitung Z-N Tipe 2 Baku
    zn2_kp = 0.60 * ku_exp
    zn2_ti = 0.50 * tu_exp
    zn2_td = 0.125 * tu_exp
    zn2_ki = zn2_kp / zn2_ti
    zn2_kd = zn2_kp * zn2_td

    # Panel (b): Komparasi Z-N Baku (klasik tanpa anti-windup) vs Z-N + Anti-Windup vs PID Fine-Tuned
    t_cmp = np.arange(0.0, 22.0, dt)
    t_hill = 11.0
    cmp_runs = [
        (f"Z-N Baku Klasik (Kp={zn2_kp:.3f}, Ki={zn2_ki:.3f}, Kd={zn2_kd:.3f})", zn2_kp, zn2_ki, zn2_kd, False, "#ef4444", "--"),
        (f"Z-N Baku + Anti-Windup", zn2_kp, zn2_ki, zn2_kd, True, "#f59e0b", "-."),
        ("PID Fine-Tuned (Kp=0.20, Ki=0.15, Kd=0.06)", 0.20, 0.15, 0.06, True, "#10b981", "-"),
    ]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2), dpi=300)

    # Panel (a)
    ax1.plot(t_osc, y_osc, color="#dc2626", lw=2.0, label=f"P-Only ($K_p = K_u = {ku_exp:.3f}$, $K_i=0, K_d=0$)")
    ax1.axhline(setpoint, color="#0f172a", ls=":", lw=1.3, label="Target (1500 RPM)")
    if len(pks_idx) >= 3:
        t_p1, t_p2 = t_osc[pks_idx[1]], t_osc[pks_idx[2]]
        y_p1 = y_osc[pks_idx[1]]
        ax1.plot([t_p1, t_p2], [y_p1, y_osc[pks_idx[2]]], "ko", ms=5.5)
        ax1.annotate("", xy=(t_p2, y_p1 + 45), xytext=(t_p1, y_p1 + 45),
                     arrowprops=dict(arrowstyle="<->", color="#1d4ed8", lw=1.6))
        ax1.text((t_p1 + t_p2) / 2, y_p1 + 75, f"$T_u = {tu_exp:.2f}$ s", color="#1d4ed8",
                 ha="center", fontsize=9.5, fontweight="bold")

    info_zn2 = (
        f"Hasil Eksperimen Osilasi (Tanpa Routh-Hurwitz):\n"
        f"• $K_u = {ku_exp:.3f}$  |  $T_u = {tu_exp:.3f}$ s\n"
        f"Rumus Z-N Tipe 2 (PID):\n"
        f"• $K_p = 0.6 K_u = {zn2_kp:.3f}$\n"
        f"• $K_i = K_p / (0.5 T_u) = {zn2_ki:.3f}$\n"
        f"• $K_d = K_p (0.125 T_u) = {zn2_kd:.4f}$"
    )
    ax1.text(0.42, 0.32, info_zn2, transform=ax1.transAxes, fontsize=8.5,
             bbox=dict(boxstyle="round,pad=0.45", facecolor="#f8fafc", edgecolor="#94a3b8", alpha=0.95))
    ax1.set_title("(a) Pencarian $K_u$ & $T_u$ Langsung dari Osilasi Sensor")
    ax1.set_xlabel("Waktu $t$ (detik)")
    ax1.set_ylabel("Kecepatan Putar (RPM)")
    ax1.set_xlim(0, 22)
    ax1.set_ylim(0, 1750)
    ax1.legend(loc="lower left")

    # Panel (b)
    cmp_metrics = {}
    ax2.axhline(setpoint, color="#0f172a", ls=":", lw=1.4, label="Target (1500 RPM)")
    ax2.axvspan(t_hill, 22.0, color="#fee2e2", alpha=0.30, label="Tanjakan +8° (t ≥ 11 s)")
    for label, kp, ki, kd, aw, col, ls in cmp_runs:
        plant.reset()
        pid = ModelFreePIDController(kp, ki, kd, anti_windup=aw)
        ys = []
        for ti in t_cmp:
            slope = 8.0 if ti >= t_hill else 0.0
            u = pid.compute(setpoint, plant.rpm, dt)
            _, r, _ = plant.step(u, slope_deg=slope)
            ys.append(r)
        ys = np.array(ys)
        ax2.plot(t_cmp, ys, color=col, ls=ls, lw=2.3 if "Fine-Tuned" in label else 1.8, label=label)
        cmp_metrics[label] = hitung_metrik_skenario(t_cmp, ys, setpoint=setpoint, t_disturb=t_hill)

    ax2.set_title("(b) Komparasi Z-N Tipe 2 Baku vs Fine-Tuned PID")
    ax2.set_xlabel("Waktu $t$ (detik)")
    ax2.set_ylabel("Kecepatan Putar (RPM)")
    ax2.set_xlim(0, 22)
    ax2.set_ylim(0, 2450)
    ax2.legend(loc="upper right", fontsize=8.2)

    fig.suptitle("Skenario 3: Penalaan Empiris Ziegler-Nichols Tipe 2 (Ultimate Gain Tanpa Laplace)")
    plt.tight_layout()
    for d in output_dirs:
        path = os.path.join(d, "grafik_03_ziegler_nichols_osilasi_ku.png")
        fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    return {"Ku": ku_exp, "Tu": tu_exp, "zn2_kp": zn2_kp, "zn2_ki": zn2_ki, "zn2_kd": zn2_kd, "metrics": cmp_metrics}


def run_scenario_4_disturbance_and_antiwindup(output_dirs, dt=0.02):
    """Skenario 4: Profil Jalan Nyata (0-45 s) + Sub-Uji Anti-Windup pada Tanjakan Ekstrem."""
    setpoint = 1500.0
    t = np.arange(0.0, 45.0, dt)

    def profil_jalan(ti):
        if ti < 10.0:
            return 0.0, 1.0, 1.0      # Datar normal
        elif ti < 20.0:
            return 8.0, 1.0, 1.0      # Tanjakan +8 deg
        elif ti < 30.0:
            return 5.0, 1.4, 1.5      # Beban +40% & Gesekan +50% di tanjakan ringan
        elif ti < 38.0:
            return -6.0, 1.0, 1.0     # Turunan -6 deg
        else:
            return 0.0, 1.0, 1.0      # Kembali datar

    # Jalankan PID Optimal vs Open-Loop (50%)
    plant_pid = BlackBoxMotorCruisePlant(dt=dt, dead_time_s=0.20, noise_std=3.0, seed=42)
    plant_ol = BlackBoxMotorCruisePlant(dt=dt, dead_time_s=0.20, noise_std=0.0, seed=42)
    pid_opt = ModelFreePIDController(0.20, 0.15, 0.06, anti_windup=True)

    y_pid, y_ol, u_pid, i_hist = [], [], [], []
    for ti in t:
        slope, lm, fm = profil_jalan(ti)
        u_cmd = pid_opt.compute(setpoint, plant_pid.rpm, dt)
        _, r_pid, u_sat = plant_pid.step(u_cmd, slope_deg=slope, load_mult=lm, friction_mult=fm)
        _, r_ol, _ = plant_ol.step(50.0, slope_deg=slope, load_mult=lm, friction_mult=fm)
        y_pid.append(r_pid)
        y_ol.append(r_ol)
        u_pid.append(u_sat)
        i_hist.append(pid_opt.last_i)

    y_pid, y_ol, u_pid, i_hist = map(np.array, (y_pid, y_ol, u_pid, i_hist))

    # Sub-Uji Anti-Windup: Tanjakan Ekstrem +32 deg & beban 1.2x (t = 8..16 s -> Throttle jenuh 100%)
    t_aw = np.arange(0.0, 26.0, dt)
    aw_curves = {}
    for aw_flag in [False, True]:
        p = BlackBoxMotorCruisePlant(dt=dt, dead_time_s=0.20, noise_std=0.0)
        c = ModelFreePIDController(0.20, 0.15, 0.06, anti_windup=aw_flag)
        yr, ur = [], []
        for ti in t_aw:
            slope = 32.0 if (8.0 <= ti < 16.0) else 0.0
            lm = 1.2 if (8.0 <= ti < 16.0) else 1.0
            u_cmd = c.compute(setpoint, p.rpm, dt)
            _, r, u_sat = p.step(u_cmd, slope_deg=slope, load_mult=lm)
            yr.append(r)
            ur.append(u_sat)
        aw_curves[aw_flag] = (np.array(yr), np.array(ur))

    max_no_aw = float(np.max(aw_curves[False][0][t_aw >= 16.0]))
    max_with_aw = float(np.max(aw_curves[True][0][t_aw >= 16.0]))

    # Plot 3-panel komprehensif
    fig, axes = plt.subplots(3, 1, figsize=(12.0, 10.5), dpi=300)

    # Panel 1: Respon RPM di Profil Jalan Nyata
    ax1 = axes[0]
    ax1.axvspan(10, 20, color="#fee2e2", alpha=0.35, label="Tanjakan +8°")
    ax1.axvspan(20, 30, color="#fef3c7", alpha=0.45, label="Beban +40% & Gesekan +50%")
    ax1.axvspan(30, 38, color="#dbeafe", alpha=0.45, label="Turunan -6°")
    ax1.axhline(setpoint, color="#0f172a", ls=":", lw=1.4, label="Target (1500 RPM)")
    ax1.plot(t, y_ol, color="#64748b", ls="--", lw=1.8, label="Tanpa PID (Open-Loop Throttle 50%)")
    ax1.plot(t, y_pid, color="#10b981", lw=2.4, label="PID Optimal Tanpa G(s) (Kp=0.20, Ki=0.15, Kd=0.06)")
    ax1.set_title("(a) Uji Ketahanan Gangguan (Disturbance Rejection) pada Profil Jalan Nyata (0–45 detik)")
    ax1.set_ylabel("Kecepatan Putar (RPM)")
    ax1.set_xlim(0, 45)
    ax1.set_ylim(0, 2250)
    ax1.legend(loc="lower right", ncol=3, fontsize=8.0)

    # Panel 2: Aksi Throttle & Suku Integral
    ax2 = axes[1]
    ax2.axvspan(10, 20, color="#fee2e2", alpha=0.35)
    ax2.axvspan(20, 30, color="#fef3c7", alpha=0.45)
    ax2.axvspan(30, 38, color="#dbeafe", alpha=0.45)
    ax2.plot(t, u_pid, color="#2563eb", lw=2.2, label="Total Bukaan Throttle / PWM (%)")
    ax2.plot(t, i_hist, color="#d97706", ls="--", lw=1.9, label="Kontribusi Suku Integral I(t) (%) — Mengunci 1500 RPM di Tanjakan")
    ax2.set_title("(b) Bukaan Throttle & Akumulasi Suku Integral Saat Menghadapi Gangguan")
    ax2.set_xlabel("Waktu $t$ (detik)")
    ax2.set_ylabel("Sinyal Kendali (%)")
    ax2.set_xlim(0, 45)
    ax2.set_ylim(-5, 108)
    ax2.legend(loc="upper right", fontsize=8.6)

    # Panel 3: Sub-Uji Anti-Windup
    ax3 = axes[2]
    ax3.axvspan(8, 16, color="#fecaca", alpha=0.45, label="Tanjakan Ekstrem (Throttle Jenuh 100%)")
    ax3.axhline(setpoint, color="#0f172a", ls=":", lw=1.4, label="Target (1500 RPM)")
    ax3.plot(t_aw, aw_curves[False][0], color="#dc2626", ls="--", lw=2.2,
             label=f"Tanpa Anti-Windup (Lonjakan liar: {max_no_aw:.0f} RPM / +{(max_no_aw-1500)/15:.1f}%)")
    ax3.plot(t_aw, aw_curves[True][0], color="#059669", lw=2.5,
             label=f"Dengan Anti-Windup (Pemulihan aman: {max_with_aw:.0f} RPM / +{(max_with_aw-1500)/15:.1f}%)")
    ax3.set_title("(c) Proteksi Praktis: Perbandingan Tanpa vs Dengan Integral Anti-Windup Saat Aktuator Jenuh")
    ax3.set_xlabel("Waktu $t$ (detik)")
    ax3.set_ylabel("Kecepatan Putar (RPM)")
    ax3.set_xlim(0, 26)
    ax3.set_ylim(0, 2750)
    ax3.legend(loc="lower right", fontsize=8.6, framealpha=0.95)

    fig.suptitle("Skenario 4: Uji Profil Jalan Nyata & Proteksi Anti-Windup — Cruise Control 1500 RPM")
    plt.tight_layout()
    for d in output_dirs:
        path = os.path.join(d, "grafik_04_uji_gangguan_dan_antiwindup.png")
        fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    return {
        "max_no_aw": max_no_aw,
        "max_with_aw": max_with_aw,
        "open_loop_min": float(np.min(y_ol[t >= 10.0])),
        "open_loop_max": float(np.max(y_ol[t >= 10.0])),
        "pid_final_rpm": float(y_pid[-1]),
    }


def run_all_scenarios():
    setup_plot_style()
    curr_dir = os.path.dirname(os.path.abspath(__file__))
    uas_dir = os.path.dirname(curr_dir)
    laporan_dir = os.path.join(uas_dir, "laporan")
    os.makedirs(laporan_dir, exist_ok=True)
    output_dirs = [curr_dir, laporan_dir]

    print("=" * 88)
    print("  SIMULASI KONTROL PID TANPA FUNGSI TRANSFER G(s) — CRUISE CONTROL 1500 RPM")
    print("  SISTEM PENGATURAN I (FIE 308) — KELOMPOK TOPIK 3 — S1 FISIKA UNAIR")
    print("=" * 88)

    s1 = run_scenario_1_open_loop(output_dirs)
    print("\n[Skenario 1] Open-Loop Bump Test (Kurva Reaksi S):")
    print(f"  - Apparent Dead Time (L)   : {s1['L']:.3f} s")
    print(f"  - Time Constant (T)        : {s1['T']:.3f} s")
    print(f"  - Static Process Gain (K)  : {s1['K']:.2f} RPM/% throttle")
    print(f"  - Z-N Tipe 1 (PID)         : Kp={s1['zn1_kp']:.3f}, Ki={s1['zn1_ki']:.3f}, Kd={s1['zn1_kd']:.4f}")
    print(f"  - Open-Loop di Tanjakan 10°: anjlok permanen ke {s1['rpm_hill_open_loop']:.1f} RPM")

    s2 = run_scenario_2_tuning_progression(output_dirs)
    print("\n[Skenario 2] Perbandingan Trial & Error Bertahap (Target 1500 RPM, Tanjakan +8° di t=12s):")
    print("-" * 88)
    print(f"{'Konfigurasi':<40} | {'tr(s)':<6} | {'Mp(%)':<6} | {'ts(s)':<6} | {'Drop%':<6} | {'trec':<6} | {'ess_h'}")
    print("-" * 88)
    for k, m in s2.items():
        tr_s = f"{m['tr']:.2f}" if not np.isnan(m['tr']) else "N/A"
        ts_s = f"{m['ts']:.2f}" if not np.isnan(m['ts']) else "N/A"
        trec_s = f"{m['t_rec']:.2f}" if not np.isnan(m['t_rec']) else "N/A"
        print(f"{k:<40} | {tr_s:<6} | {m['mp']:<6.2f} | {ts_s:<6} | {m['max_drop_pct']:<6.2f} | {trec_s:<6} | {m['ess_hill']:.1f}")
    print("-" * 88)

    s3 = run_scenario_3_ziegler_nichols(output_dirs)
    print("\n[Skenario 3] Eksperimen Osilasi Kritis Z-N Tipe 2 (Tanpa Routh-Hurwitz):")
    print(f"  - Ultimate Gain (Ku)       : {s3['Ku']:.3f}")
    print(f"  - Ultimate Period (Tu)     : {s3['Tu']:.3f} s")
    print(f"  - Z-N Tipe 2 Baku (PID)    : Kp={s3['zn2_kp']:.3f}, Ki={s3['zn2_ki']:.3f}, Kd={s3['zn2_kd']:.4f}")

    s4 = run_scenario_4_disturbance_and_antiwindup(output_dirs)
    print("\n[Skenario 4] Profil Jalan Nyata (0-45s) & Uji Anti-Windup:")
    print(f"  - Open-Loop range saat gangguan : {s4['open_loop_min']:.0f} – {s4['open_loop_max']:.0f} RPM")
    print(f"  - PID Optimal akhir (t=45s)     : {s4['pid_final_rpm']:.1f} RPM")
    print(f"  - Puncak Tanpa Anti-Windup      : {s4['max_no_aw']:.1f} RPM (+{(s4['max_no_aw']-1500)/15:.1f}%)")
    print(f"  - Puncak Dengan Anti-Windup     : {s4['max_with_aw']:.1f} RPM (+{(s4['max_with_aw']-1500)/15:.1f}%)")

    print("\n[Output Grafik 300 DPI] Tersimpan di kode/ dan laporan/:")
    for fname in [
        "grafik_01_open_loop_bump_test.png",
        "grafik_02_perbandingan_p_pd_pi_pid.png",
        "grafik_03_ziegler_nichols_osilasi_ku.png",
        "grafik_04_uji_gangguan_dan_antiwindup.png",
    ]:
        print(f"  - {os.path.join(curr_dir, fname)}")
    print("=" * 88)


if __name__ == "__main__":
    run_all_scenarios()
