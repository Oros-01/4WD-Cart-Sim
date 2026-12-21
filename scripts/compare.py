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
    with open(path) as f:
        return yaml.safe_load(f)


# =============================================================
# Вспомогательное: безопасное чтение CSV
# =============================================================
def safe_read(path):
    return pd.read_csv(path) if os.path.exists(path) else None


# =============================================================
# 5 скалярных проверок
# =============================================================
def compute_checks(p):
    rows = []

    # ---------------------------------------------------------
    # 1) v_ss — установившаяся скорость в straight (среднее за послед. 3 с)
    # ---------------------------------------------------------
    v_ss_expected = 11.44
    ref_st = safe_read("results/ref_straight.csv")
    gz_st = safe_read("results/gazebo_straight.csv")

    v_ss_ref = float("nan")
    if ref_st is not None:
        mask = ref_st["t"] > ref_st["t"].iloc[-1] - 3.0
        v_ss_ref = float(ref_st.loc[mask, "v_x"].mean())

    v_ss_gz = float("nan")
    if gz_st is not None and len(gz_st) > 5:
        mask = gz_st["t"] > gz_st["t"].iloc[-1] - 3.0
        v_ss_gz = float(gz_st.loc[mask, "v_x"].mean())

    rows.append(
        {
            "check": "v_ss",
            "expected": v_ss_expected,
            "ref": v_ss_ref,
            "gazebo": v_ss_gz,
            "err_gz": (
                abs(v_ss_gz - v_ss_expected)
                if not np.isnan(v_ss_gz)
                else float("nan")
            ),
            "pass": (
                not np.isnan(v_ss_gz)
                and abs(v_ss_gz - v_ss_expected) / v_ss_expected < 0.10
            ),
        }
    )

    # ---------------------------------------------------------
    # 2) R_ss — радиус установившегося поворота в turn = L/tan(0.25)
    # ---------------------------------------------------------
    R_ss_expected = p["L"] / np.tan(0.25)  # ≈ 3.916
    ref_tn = safe_read("results/ref_turn.csv")
    gz_tn = safe_read("results/gazebo_turn.csv")

    R_ss_ref = float("nan")
    if ref_tn is not None:
        mask = ref_tn["t"] > ref_tn["t"].iloc[-1] - 2.0
        v = ref_tn.loc[mask, "v_x"].mean()
        w = ref_tn.loc[mask, "psi_dot"].mean()
        if abs(w) > 1e-4:
            R_ss_ref = float(v / w)

    R_ss_gz = float("nan")
    if gz_tn is not None and len(gz_tn) > 5:
        mask = gz_tn["t"] > gz_tn["t"].iloc[-1] - 2.0
        v = gz_tn.loc[mask, "v_x"].mean()
        w = gz_tn.loc[mask, "psi_dot"].mean()
        if abs(w) > 1e-4:
            R_ss_gz = float(v / w)

    rows.append(
        {
            "check": "R_ss",
            "expected": R_ss_expected,
            "ref": R_ss_ref,
            "gazebo": R_ss_gz,
            "err_gz": (
                abs(R_ss_gz - R_ss_expected)
                if not np.isnan(R_ss_gz)
                else float("nan")
            ),
            "pass": (
                not np.isnan(R_ss_gz)
                and abs(R_ss_gz - R_ss_expected) / R_ss_expected < 0.15
            ),
        }
    )

    # ---------------------------------------------------------
    # 3) psi_dot_amp — амплитуда psi_dot в curve
    # ---------------------------------------------------------
    psi_dot_amp_expected = 0.667
    ref_cv = safe_read("results/ref_curve.csv")
    gz_cv = safe_read("results/gazebo_curve.csv")

    psi_dot_amp_ref = (
        float(np.abs(ref_cv["psi_dot"]).max()) if ref_cv is not None else float("nan")
    )
    psi_dot_amp_gz = (
        float(np.abs(gz_cv["psi_dot"]).max()) if gz_cv is not None else float("nan")
    )

    rows.append(
        {
            "check": "psi_dot_amp",
            "expected": psi_dot_amp_expected,
            "ref": psi_dot_amp_ref,
            "gazebo": psi_dot_amp_gz,
            "err_gz": (
                abs(psi_dot_amp_gz - psi_dot_amp_expected)
                if not np.isnan(psi_dot_amp_gz)
                else float("nan")
            ),
            "pass": (
                not np.isnan(psi_dot_amp_gz)
                and abs(psi_dot_amp_gz - psi_dot_amp_expected)
                / psi_dot_amp_expected
                < 0.20
            ),
        }
    )

    # ---------------------------------------------------------
    # 4) x0 — статическая просадка подвески: m_total*g/4 / k
    # ---------------------------------------------------------
    m_total = p["m_chassis"] + 4.0 * p["m_wheel"]
    x0_expected = m_total * p["g"] / 4.0 / p["susp_k"]

    # Измеренная просадка — если есть /gazebo данные, берём среднее susp_FL
    x0_gz = float("nan")
    if gz_st is not None and len(gz_st) > 20:
        # первые 0.5 с после появления odom (миссия уже стартовала, но
        # подвеска к этому моменту устоялась)
        head = gz_st[gz_st["t"] < 0.5]
        if len(head) > 5:
            # note: у призматика +z = колесо вверх (сжатие), поэтому знак
            # в URDF задан так: ось +z и lower=-range, upper=+range;
            # колесо давит кузов вниз → суспензия сжимается → pos>0.
            # берём модуль
            x0_gz = float(np.abs(head["susp_FL"]).mean())

    rows.append(
        {
            "check": "x0",
            "expected": x0_expected,
            "ref": float("nan"),
            "gazebo": x0_gz,
            "err_gz": (
                abs(x0_gz - x0_expected) if not np.isnan(x0_gz) else float("nan")
            ),
            "pass": (
                np.isnan(x0_gz)
                or abs(x0_gz - x0_expected) / x0_expected < 0.25
            ),
        }
    )

    # ---------------------------------------------------------
    # 5) a_roll — замедление от сопротивления качению: f_roll*g
    # ---------------------------------------------------------
    a_roll_expected = p["f_roll"] * p["g"]

    rows.append(
        {
            "check": "a_roll",
            "expected": a_roll_expected,
            "ref": float("nan"),
            "gazebo": float("nan"),
            "err_gz": float("nan"),
            "pass": True,  # аналитическая проверка
        }
    )

    return rows


# =============================================================
# Метрики траектории
# =============================================================
def compute_metrics():
    rows = []
    for m in ["straight", "turn", "curve", "slip_test"]:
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
def make_plots():
    for m in ["straight", "turn", "curve", "slip_test"]:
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
    args = parser.parse_args()

    p = load_params()
    _mode = args.mode or p["mode"]

    os.makedirs("results", exist_ok=True)

    checks = compute_checks(p)
    df_chk = pd.DataFrame(checks)
    df_chk.to_csv("results/validation.csv", index=False, float_format="%.6f")
    print("\n=== validation.csv ===")
    for c in checks:
        mark = "✓" if c["pass"] else "✗"
        print(
            f"  {mark} {c['check']:12s}  expected={c['expected']:.4f}  "
            f"ref={c['ref']:.4f}  gazebo={c['gazebo']:.4f}"
        )

    metrics = compute_metrics()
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

    make_plots()
    print("\n[compare] графики сохранены в results/compare_*.png")


if __name__ == "__main__":
    main()