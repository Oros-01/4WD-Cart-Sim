#!/usr/bin/env python3
"""
compare.py — пост-обработка после прогона.

Выходы:
  results/validation.csv          — 5 скалярных проверок
  results/trajectory_metrics.csv  — RMSE / max_abs по миссиям
  results/compare_<m>_v.png       — v_x(t) эталон vs Gazebo
  results/compare_<m>_psi_dot.png — psi_dot(t)
  results/compare_<m>_path.png    — путь x-y
"""

import argparse
import os

import numpy as np
import pandas as pd
import yaml
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


# =============================================================
# Загрузка параметров
# =============================================================
def load_params(path="config/params.yaml"):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


# =============================================================
# Вспомогательное: безопасное чтение CSV
# =============================================================
def safe_read(path):
    return pd.read_csv(path) if os.path.exists(path) else None


# =============================================================
# 5 скалярных проверок
# =============================================================
def compute_checks(p, missions=None):
    def measure(source, mission, fn):
        if missions is not None and mission not in missions:
            return np.nan
        data = safe_read(f"results/{source}_{mission}.csv")
        if data is None or data.empty:
            return np.nan
        return float(fn(data))

    def speed(data):
        return data.loc[data.t >= 12, "v_x"].mean()

    def radius(data):
        steady = data[data.t >= 10]
        yaw = steady.psi_dot.mean()
        return steady.v_x.mean() / yaw if abs(yaw) > 1e-6 else np.nan

    def sag(data):
        static = data[(data.t >= 0.3) & (data.t < 0.9)]
        return static[["susp_FL", "susp_FR"]].mean().mean() - p["susp_spring_reference"]

    mass = p["m_chassis"] + 4*p["m_wheel"]
    rows = []
    for name, target, mission, fn, tolerance in [
        ("v_ss", 11.44, "straight", speed, 20),
        ("R_ss", p["L"]/np.tan(0.25), "turn", radius, 15),
        ("psi_dot_amp", 0.667, "curve", lambda d: d.psi_dot.abs().max(), 20),
        ("x0", p["susp_x0"], "straight", sag, 20),
    ]:
        ref = (mass*p["g"]/(4*p["susp_k"]) if name == "x0"
               else measure("ref", mission, fn))
        actual = measure("gazebo", mission, fn)
        error = 100*abs(actual-ref)/abs(ref) if abs(ref) > 1e-9 else np.nan
        rows.append({"check": name, "expected": target, "ref": ref, "gazebo": actual,
                     "error_pct": error, "pass": bool(error <= tolerance) if np.isfinite(error) else None})
    # В штатных миссиях нет выбега с отключённым регулятором.
    rows.append({"check": "a_roll", "expected": p["f_roll"]*p["g"],
                 "ref": p["f_roll"]*p["g"]*mass/(mass+2*p["I_wheel"]/p["r"]**2),
                 "gazebo": np.nan, "error_pct": np.nan, "pass": None})
    return rows


def compute_metrics(missions):
    rows = []
    for m in missions:
        ref = safe_read(f"results/ref_{m}.csv")
        gz = safe_read(f"results/gazebo_{m}.csv")
        if ref is None or gz is None or len(gz) < 5:
            continue

        t = gz["t"].values
        vx_ref = np.interp(t, ref["t"].values, ref["v_x"].values)
        w_ref = np.interp(t, ref["t"].values, ref["psi_dot"].values)
        x_ref = np.interp(t, ref["t"].values, ref["x"].values)
        y_ref = np.interp(t, ref["t"].values, ref["y"].values)

        e_vx = gz["v_x"].values - vx_ref
        e_w = gz["psi_dot"].values - w_ref
        e_xy = np.hypot(gz["x"].values - x_ref, gz["y"].values - y_ref)

        rows.append(
            {
                "mission": m,
                "n_samples": int(len(gz)),
                "rmse_v_x": float(np.sqrt(np.mean(e_vx**2))),
                "max_abs_v_x": float(np.max(np.abs(e_vx))),
                "rmse_psi_dot": float(np.sqrt(np.mean(e_w**2))),
                "max_abs_psi_dot": float(np.max(np.abs(e_w))),
                "rmse_e_xy": float(np.sqrt(np.mean(e_xy**2))),
                "max_e_xy": float(np.max(e_xy)),
            }
        )
    return rows


# =============================================================
# Графики
# =============================================================
def make_plots(missions):
    for m in missions:
        ref = safe_read(f"results/ref_{m}.csv")
        gz = safe_read(f"results/gazebo_{m}.csv")
        if ref is None or gz is None or len(gz) < 5:
            continue

        # ---- v_x ----
        fig, ax = plt.subplots(figsize=(8, 4))
        ax.plot(ref["t"], ref["v_x"], "r-", lw=2, label="ref (calc_refs)")
        ax.plot(gz["t"], gz["v_x"], "g-", lw=1.5, label="gazebo (/odom)")
        ax.set_xlabel("t [s]")
        ax.set_ylabel("v_x [m/s]")
        ax.set_title(f"v_x — {m}")
        ax.grid(True)
        ax.legend()
        fig.tight_layout()
        fig.savefig(f"results/compare_{m}_v.png", dpi=110)
        plt.close(fig)

        # ---- psi_dot ----
        fig, ax = plt.subplots(figsize=(8, 4))
        ax.plot(ref["t"], ref["psi_dot"], "r-", lw=2, label="ref")
        ax.plot(gz["t"], gz["psi_dot"], "g-", lw=1.5, label="gazebo")
        ax.set_xlabel("t [s]")
        ax.set_ylabel("psi_dot [rad/s]")
        ax.set_title(f"psi_dot — {m}")
        ax.grid(True)
        ax.legend()
        fig.tight_layout()
        fig.savefig(f"results/compare_{m}_psi_dot.png", dpi=110)
        plt.close(fig)

        # ---- путь ----
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.plot(ref["x"], ref["y"], "r-", lw=2, label="ref")
        ax.plot(gz["x"], gz["y"], "g-", lw=1.5, label="gazebo")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_title(f"Путь — {m}")
        ax.axis("equal")
        ax.grid(True)
        ax.legend()
        fig.tight_layout()
        fig.savefig(f"results/compare_{m}_path.png", dpi=110)
        plt.close(fig)


# =============================================================
# Точка входа
# =============================================================
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", default=None)
    parser.add_argument("--gate", action="store_true")
    parser.add_argument("--mission", default="all")
    args = parser.parse_args()

    p = load_params()
    _mode = args.mode or p["mode"]

    os.makedirs("results", exist_ok=True)

    missions = ["straight", "turn", "curve"]
    if _mode != "noslip":
        missions.append("slip_test")
    if args.gate:
        missions = ["straight"]
    elif args.mission != "all":
        missions = [args.mission]
    checks = compute_checks(p, missions)
    df_chk = pd.DataFrame(checks)
    df_chk.to_csv("results/validation.csv", index=False, float_format="%.6f")
    if args.gate:
        if not checks[0]["pass"]:
            raise SystemExit("straight: нет данных или ошибка скорости выше 20%")
        return
    print("\n=== validation.csv ===")
    for c in checks:
        mark = "—" if not np.isfinite(c["gazebo"]) else ("✓" if c["pass"] else "✗")
        print(
            f"  {mark} {c['check']:12s}  expected={c['expected']:.4f}  "
            f"ref={c['ref']:.4f}  gazebo={c['gazebo']:.4f}"
        )

    metrics = compute_metrics(missions)
    if metrics:
        df_m = pd.DataFrame(metrics)
        df_m.to_csv("results/trajectory_metrics.csv", index=False, float_format="%.6f")
        print("\n=== trajectory_metrics.csv ===")
        for m in metrics:
            print(
                f"  {m['mission']:10s}  rmse_v_x={m['rmse_v_x']:.4f}  "
                f"max_v_x={m['max_abs_v_x']:.4f}  "
                f"rmse_e_xy={m['rmse_e_xy']:.4f}  "
                f"max_e_xy={m['max_e_xy']:.4f}"
            )
    else:
        print("\n[compare] нет данных для trajectory_metrics (gazebo_*.csv не найдены)")

    make_plots(missions)
    print("\n[compare] графики сохранены в results/compare_*.png")


if __name__ == "__main__":
    main()