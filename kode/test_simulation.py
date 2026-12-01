#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Unit Tests untuk Memverifikasi Simulasi Kontrol PID Tanpa Fungsi Transfer G(s)
Proyek UAS Sistem Pengaturan I (FIE 308) — Topik 3: Cruise Control 1500 RPM
"""

import unittest
import numpy as np

from simulasi_cruise_control_blackbox import (
    BlackBoxMotorCruisePlant,
    ModelFreePIDController,
    hitung_metrik_skenario,
)


class TestModelFreePIDCruiseControl(unittest.TestCase):
    def setUp(self):
        self.dt = 0.02
        self.setpoint = 1500.0

    def test_open_loop_reaches_1500_flat_but_drops_on_hill(self):
        """Mode open-loop 50% mencapai ~1500 RPM di jalan datar, tetapi anjlok di tanjakan."""
        plant = BlackBoxMotorCruisePlant(dt=self.dt, dead_time_s=0.20, noise_std=0.0)
        for _ in range(int(12.0 / self.dt)):
            plant.step(50.0, slope_deg=0.0)
        self.assertAlmostEqual(plant.rpm, 1500.0, delta=5.0)

        for _ in range(int(10.0 / self.dt)):
            plant.step(50.0, slope_deg=10.0)
        self.assertLess(plant.rpm, 1100.0)

    def test_p_only_leaves_steady_state_error_on_hill(self):
        """Kontroler P murni tidak mampu menghapus steady-state error di jalan datar maupun tanjakan."""
        plant = BlackBoxMotorCruisePlant(dt=self.dt, dead_time_s=0.20, noise_std=0.0)
        pid_p = ModelFreePIDController(kp=0.28, ki=0.0, kd=0.0, anti_windup=True)
        for _ in range(int(15.0 / self.dt)):
            u = pid_p.compute(self.setpoint, plant.rpm, self.dt)
            plant.step(u, slope_deg=8.0)
        ess = abs(self.setpoint - plant.rpm)
        self.assertGreater(ess, 150.0)

    def test_optimal_pid_meets_all_six_cruise_control_criteria(self):
        """PID optimal tanpa G(s) memenuhi seluruh 6 kriteria spesifikasi Fase 1."""
        t = np.arange(0.0, 25.0, self.dt)
        t_hill = 12.0
        plant = BlackBoxMotorCruisePlant(dt=self.dt, dead_time_s=0.20, noise_std=0.0)
        pid = ModelFreePIDController(kp=0.20, ki=0.15, kd=0.06, anti_windup=True)

        ys = []
        for ti in t:
            slope = 8.0 if ti >= t_hill else 0.0
            u = pid.compute(self.setpoint, plant.rpm, self.dt)
            _, r, _ = plant.step(u, slope_deg=slope)
            ys.append(r)

        m = hitung_metrik_skenario(t, np.array(ys), setpoint=self.setpoint, t_disturb=t_hill)
        self.assertLess(m["tr"], 3.0)
        self.assertLess(m["mp"], 5.0)
        self.assertLess(m["ts"], 6.0)
        self.assertLess(m["ess_flat"], 7.5)
        self.assertLess(m["max_drop_pct"], 10.0)
        self.assertLess(m["t_rec"], 5.0)
        self.assertLess(m["ess_hill"], 7.5)

    def test_anti_windup_prevents_extreme_overshoot(self):
        """Proteksi Anti-Windup menekan lonjakan liar setelah tanjakan ekstrem jenuh 100%."""
        t = np.arange(0.0, 26.0, self.dt)
        peaks = {}
        for aw in [False, True]:
            plant = BlackBoxMotorCruisePlant(dt=self.dt, dead_time_s=0.20, noise_std=0.0)
            pid = ModelFreePIDController(kp=0.20, ki=0.15, kd=0.06, anti_windup=aw)
            ys = []
            for ti in t:
                slope = 32.0 if (8.0 <= ti < 16.0) else 0.0
                lm = 1.2 if (8.0 <= ti < 16.0) else 1.0
                u = pid.compute(self.setpoint, plant.rpm, self.dt)
                _, r, _ = plant.step(u, slope_deg=slope, load_mult=lm)
                ys.append(r)
            ys = np.array(ys)
            peaks[aw] = float(np.max(ys[t >= 16.0]))

        self.assertGreater(peaks[False], 2000.0)
        self.assertLess(peaks[True], 1650.0)
        self.assertLess(peaks[True], peaks[False] - 500.0)

    def test_pid_output_clamping_respects_actuator_bounds(self):
        """Sinyal keluar PID tidak pernah melampaui batas fisik aktuator [0%, 100%]."""
        pid = ModelFreePIDController(kp=5.0, ki=2.0, kd=1.0, u_min=0.0, u_max=100.0)
        u_high = pid.compute(1500.0, 0.0, self.dt)
        u_low = pid.compute(0.0, 2500.0, self.dt)
        self.assertLessEqual(u_high, 100.0)
        self.assertGreaterEqual(u_low, 0.0)


if __name__ == "__main__":
    unittest.main()
