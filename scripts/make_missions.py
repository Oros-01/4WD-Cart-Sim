#!/usr/bin/env python3
"""
make_missions.py — генератор missions/*.csv (t, tau, delta).

Миссии:
  straight.csv  : tau=5.0 с t=1с, delta=0, T=15с
  turn.csv      : tau=2.0,   delta=0.25 рад с t=6с, T=15с
  curve.csv     : tau=2.0,   delta=0.2*sin(2*pi*(t-3)/10) на [3,13], T=15с
  slip_test.csv : tau=20.0,  delta=0.3 рад с t=2с, T=8с (провокация сноса)
"""

import os
import numpy as np
import pandas as pd


def write_mission(name: str, t_arr, tau_arr, delta_arr):
    os.makedirs("missions", exist_ok=True)
    df = pd.DataFrame({"t": t_arr, "tau": tau_arr, "delta": delta_arr})
    path = f"missions/{name}.csv"
    df.to_csv(path, index=False, float_format="%.6f")
    print(f"[make_missions] {path}  ({len(df)} строк)")


def main():
    # ---- straight ----
    t = np.linspace(0.0, 15.0, 1501)
    tau = np.where(t >= 1.0, 5.0, 0.0)
    delta = np.zeros_like(t)
    write_mission("straight", t, tau, delta)

    # ---- turn ----
    t = np.linspace(0.0, 15.0, 1501)
    tau = np.where(t >= 1.0, 2.0, 0.0)
    delta = np.where(t >= 6.0, 0.25, 0.0)
    write_mission("turn", t, tau, delta)

    # ---- curve ----
    t = np.linspace(0.0, 15.0, 1501)
    tau = np.where(t >= 1.0, 2.0, 0.0)
    delta = np.zeros_like(t)
    mask = (t >= 3.0) & (t <= 13.0)
    delta[mask] = 0.2 * np.sin(2.0 * np.pi * (t[mask] - 3.0) / 10.0)
    write_mission("curve", t, tau, delta)

    # ---- slip_test ----
    t = np.linspace(0.0, 8.0, 801)
    tau = np.where(t >= 0.5, 20.0, 0.0)
    delta = np.where(t >= 2.0, 0.30, 0.0)
    write_mission("slip_test", t, tau, delta)

    print("[make_missions] готово.")


if __name__ == "__main__":
    main()