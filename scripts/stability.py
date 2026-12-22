#!/usr/bin/env python3
"""
stability.py — линеаризация slip-модели и карта устойчивости.

Для noslip: тривиально (одно состояние v, всегда устойчиво при tau=0).
Для slip: собираем якобиан A = df/dx вокруг установившегося режима
          (прямая: vy=0, psi_dot=0; поворот: vx, vy, psi_dot постоянны),
          считаем eig(A), строим карту (v, delta) -> max Re(lambda).

Выходы:
  results/stability_map.csv
  results/stability_map.png
  results/stability_summary.txt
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
# Параметры
# =============================================================
def load_params(path="config/params.yaml"):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


# =============================================================
# RHS slip-модели (state = [vx, vy, psi_dot, om_RL, om_RR])
# =============================================================
def make_rhs(p):
    m_total = p["m_chassis"] + 4.0 * p["m_wheel"]
    I_w = p["I_wheel"]
    I_zz = p["Izz_chassis"]
    r = p["r"]
    B = p["B"]
    l_f = p["l_f"]
    l_r = p["l_r"]
    f_roll = p["f_roll"]
    g = p["g"]
    C_kappa = p["C_kappa"]
    C_alpha = p["C_alpha"]
    mu_long = p["mu_long"]
    mu_lat = p["mu_lat"]

    N = m_total * g / 4.0
    eps = 1e-6

    def rhs(state, tau, delta):
        vx, vy, psi_dot, om_RL, om_RR = state

        vx_RL = vx - psi_dot * (B / 2.0)
        vy_RL = vy - psi_dot * l_r
        vx_RR = vx + psi_dot * (B / 2.0)
        vy_RR = vy - psi_dot * l_r
        vx_FL = vx - psi_dot * (B / 2.0)
        vy_FL = vy + psi_dot * l_f
        vx_FR = vx + psi_dot * (B / 2.0)
        vy_FR = vy + psi_dot * l_f

        cd, sd = np.cos(delta), np.sin(delta)
        vl_RL, vt_RL = vx_RL, vy_RL
        vl_RR, vt_RR = vx_RR, vy_RR
        vl_FL = vx_FL * cd + vy_FL * sd
        vt_FL = -vx_FL * sd + vy_FL * cd
        vl_FR = vx_FR * cd + vy_FR * sd
        vt_FR = -vx_FR * sd + vy_FR * cd

        den_RL = max(abs(r * om_RL), abs(vl_RL), eps)
        den_RR = max(abs(r * om_RR), abs(vl_RR), eps)
        kappa_RL = (r * om_RL - vl_RL) / den_RL
        kappa_RR = (r * om_RR - vl_RR) / den_RR

        alpha_RL = np.arctan2(vt_RL, max(abs(vl_RL), eps))
        alpha_RR = np.arctan2(vt_RR, max(abs(vl_RR), eps))
        alpha_FL = np.arctan2(vt_FL, max(abs(vl_FL), eps))
        alpha_FR = np.arctan2(vt_FR, max(abs(vl_FR), eps))

        Fx_RL = np.clip(C_kappa * kappa_RL, -mu_long * N, mu_long * N)
        Fx_RR = np.clip(C_kappa * kappa_RR, -mu_long * N, mu_long * N)
        Fx_FL = 0.0
        Fx_FR = 0.0

        Fy_RL = -np.clip(C_alpha * alpha_RL, -mu_lat * N, mu_lat * N)
        Fy_RR = -np.clip(C_alpha * alpha_RR, -mu_lat * N, mu_lat * N)
        Fy_FL = -np.clip(C_alpha * alpha_FL, -mu_lat * N, mu_lat * N)
        Fy_FR = -np.clip(C_alpha * alpha_FR, -mu_lat * N, mu_lat * N)

        Fx_FL_b = Fx_FL * cd - Fy_FL * sd
        Fy_FL_b = Fx_FL * sd + Fy_FL * cd
        Fx_FR_b = Fx_FR * cd - Fy_FR * sd
        Fy_FR_b = Fx_FR * sd + Fy_FR * cd

        sum_Fx = Fx_RL + Fx_RR + Fx_FL_b + Fx_FR_b
        sum_Fy = Fy_RL + Fy_RR + Fy_FL_b + Fy_FR_b

        M_RL = (-l_r) * Fy_RL - (B / 2.0) * Fx_RL
        M_RR = (-l_r) * Fy_RR - (-B / 2.0) * Fx_RR
        M_FL = l_f * Fy_FL_b - (B / 2.0) * Fx_FL_b
        M_FR = l_f * Fy_FR_b - (-B / 2.0) * Fx_FR_b
        sum_Mz = M_RL + M_RR + M_FL + M_FR

        F_roll_total = f_roll * m_total * g
        F_roll_sign = np.sign(vx) if abs(vx) > 1e-4 else 0.0

        vx_dot = sum_Fx / m_total + vy * psi_dot \
                 - F_roll_total * F_roll_sign / m_total
        vy_dot = sum_Fy / m_total - vx * psi_dot
        psi_ddot = sum_Mz / I_zz

        om_RL_dot = (tau - Fx_RL * r) / I_w
        om_RR_dot = (tau - Fx_RR * r) / I_w

        return np.array([vx_dot, vy_dot, psi_ddot, om_RL_dot, om_RR_dot])

    return rhs


# =============================================================
# Численный якобиан (центральные разности)
# =============================================================
def numerical_jacobian(f, x, args, eps=1e-5):
    n = len(x)
    A = np.zeros((n, n))
    for i in range(n):
        dx = np.zeros(n)
        dx[i] = eps * max(1.0, abs(x[i]))
        fp = f(x + dx, *args)
        fm = f(x - dx, *args)
        A[:, i] = (fp - fm) / (2.0 * dx[i])
    return A


# =============================================================
# Установившийся режим: прямая, скорость v, delta
# =============================================================
def steady_state(p, rhs, v, delta):
    """
    Простая аппроксимация установившегося режима:
      - vx = v
      - psi_dot = v * tan(delta) / L
      - vy ≈ 0 (кинематически, для малых delta)
      - om_RL = om_RR = v / r
    Это не точное равновесие для slip-модели, но достаточная точка
    для оценки локальной устойчивости при малых slip.
    """
    L = p["L"]
    r = p["r"]
    psi_dot = v * np.tan(delta) / L if abs(delta) < 1.5 else 0.0
    state = np.array([v, 0.0, psi_dot, v / r, v / r])
    # tau, обеспечивающий установившийся ход (компенсация качения)
    m_total = p["m_chassis"] + 4.0 * p["m_wheel"]
    tau_eq = p["f_roll"] * m_total * p["g"] * r / 2.0
    return state, tau_eq


# =============================================================
# Карта устойчивости (v, delta)
# =============================================================
def compute_map(p, n_v=20, n_delta=20):
    rhs = make_rhs(p)
    L = p["L"]

    # сетка по v и delta
    v_grid = np.linspace(0.5, 12.0, n_v)
    delta_max = p["delta_max"]
    # учитываем предел поворота по боковому сносу:
    # v^2 * tan(delta)/L < mu_lat * g  ->  delta < atan(mu_lat*g*L/v^2)
    mu_lat = p["mu_lat"]
    g = p["g"]

    rows = []
    z_grid = np.full((n_delta, n_v), np.nan)
    delta_grid = np.linspace(0.0, delta_max, n_delta)

    for j, delta in enumerate(delta_grid):
        for i, v in enumerate(v_grid):
            # физический предел: v^2 * tan(delta)/L <= mu_lat * g
            a_lat_required = v * v * np.tan(delta) / L
            if a_lat_required > mu_lat * g * 1.5:
                # далеко за пределом — пропускаем (модель теряет смысл)
                continue

            state, tau_eq = steady_state(p, rhs, v, delta)
            try:
                A = numerical_jacobian(rhs, state, args=(tau_eq, delta))
                eigvals = np.linalg.eigvals(A)
                max_re = float(np.max(np.real(eigvals)))
            except Exception:
                max_re = float("nan")

            z_grid[j, i] = max_re
            rows.append(
                {
                    "v": float(v),
                    "delta": float(delta),
                    "max_re_eig": max_re,
                    "stable": bool(max_re < 0.0) if not np.isnan(max_re) else False,
                }
            )
    return v_grid, delta_grid, z_grid, rows


# =============================================================
# График карты
# =============================================================
def plot_map(v_grid, delta_grid, z_grid):
    fig, ax = plt.subplots(figsize=(8, 6))
    V, D = np.meshgrid(v_grid, delta_grid)
    pcm = ax.pcolormesh(V, D, z_grid, shading="auto", cmap="RdYlGn_r")
    fig.colorbar(pcm, ax=ax, label="max Re(lambda)")
    ax.set_xlabel("v [m/s]")
    ax.set_ylabel("delta [rad]")
    ax.set_title("Карта устойчивости slip-модели")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig("results/stability_map.png", dpi=110)
    plt.close(fig)


# =============================================================
# Точка входа
# =============================================================
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", default=None)
    args = parser.parse_args()

    p = load_params()
    mode = args.mode or p["mode"]

    os.makedirs("results", exist_ok=True)

    if mode == "noslip":
        print("[stability] noslip: нейтральная продольная линеаризация при v > 0.")
        with open("results/stability_summary.txt", "w") as f:
            f.write(
                "mode=noslip\n"
                "state: [v]\n"
                "v_dot = (2*tau/r - f_roll*m*g) / m_eff\n"
                "При v > 0 производная ускорения по скорости равна нулю.\n"
                "При нулевой тяге сопротивление останавливает тележку.\n"
            )
        # пустые CSV/PNG, чтобы compare-логика не падала
        pd.DataFrame(
            columns=["v", "delta", "max_re_eig", "stable"]
        ).to_csv("results/stability_map.csv", index=False)
        return

    print("[stability] строим карту устойчивости (v, delta)...")
    v_grid, delta_grid, z_grid, rows = compute_map(p)

    df = pd.DataFrame(rows)
    df.to_csv("results/stability_map.csv", index=False, float_format="%.6f")

    n_total = len(rows)
    n_stable = int(sum(1 for r in rows if r["stable"]))
    print(
        f"[stability] точек: {n_total}, устойчивых: {n_stable} "
        f"({100.0 * n_stable / max(n_total, 1):.1f}%)"
    )

    if n_total > 0:
        plot_map(v_grid, delta_grid, z_grid)
        print("[stability] -> results/stability_map.png")

    with open("results/stability_summary.txt", "w") as f:
        f.write(f"mode={mode}\n")
        f.write(f"points_total={n_total}\n")
        f.write(f"points_stable={n_stable}\n")
        f.write(
            f"fraction_stable={n_stable / max(n_total, 1):.4f}\n"
        )

    print("[stability] готово.")


if __name__ == "__main__":
    main()