#!/usr/bin/env python3
"""
calc_refs.py — расчёт эталонных траекторий для режимов noslip / slip.

Использует SymPy для символьного вывода уравнений (noslip) и численное
интегрирование solve_ivp (BDF — для жёсткой slip-модели).

Вход:  config/params.yaml, missions/<m>.csv
Выход: results/ref_<m>.csv
"""

import argparse
import os
import yaml
import numpy as np
import pandas as pd
import sympy as sp
from scipy.integrate import solve_ivp


# ---------------------------------------------------------------
# Загрузка параметров
# ---------------------------------------------------------------
def load_params(path="config/params.yaml"):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


# ---------------------------------------------------------------
# SymPy: символьный вывод для noslip
# ---------------------------------------------------------------
def symbolic_noslip(p):
    """
    Символьный вывод уравнения продольной динамики для неголономной модели.

    Lagrange:
        T = 1/2 * m * v^2 + 1/2 * 2 * I_w * (v/r)^2
        Q = 2*tau/r - f_roll * m * g
        d/dt(dT/dv) = Q
    =>  (m + 2*I_w/r^2) * v_dot = Q
    """
    v_sym, tau_sym, delta_sym = sp.symbols("v tau delta", real=True)

    m_total = p["m_chassis"] + 4.0 * p["m_wheel"]
    I_w = p["I_wheel"]
    r = p["r"]
    L = p["L"]
    f_roll = p["f_roll"]
    g = p["g"]

    # эффективная масса (тело + вращение 2-х ведущих колёс)
    m_eff = m_total + 2.0 * I_w / r**2

    # продольная динамика
    energy = m_total*v_sym**2/2 + I_w*(v_sym/r)**2
    acceleration = sp.Symbol("a")
    force = 2*tau_sym/r - f_roll*m_total*g
    v_dot_sym = sp.solve(sp.diff(energy, v_sym, 2)*acceleration - force, acceleration)[0]

    # кинематика (неголономная редукция)
    psi_dot_sym = v_sym * sp.tan(delta_sym) / L

    f_vdot = sp.lambdify((v_sym, tau_sym, delta_sym), v_dot_sym, "numpy")
    f_psidot = sp.lambdify((v_sym, delta_sym), psi_dot_sym, "numpy")

    return f_vdot, f_psidot


# ---------------------------------------------------------------
# Вспомогательное: интерполяция миссии
# ---------------------------------------------------------------
def make_interp(mission):
    t_arr = mission["t"].values.astype(float)
    tau_arr = mission["tau"].values.astype(float)
    delta_arr = mission["delta"].values.astype(float)

    def tau_fn(t):
        return float(np.interp(t, t_arr, tau_arr))

    def delta_fn(t):
        return float(np.interp(t, t_arr, delta_arr))

    return tau_fn, delta_fn, t_arr


# ---------------------------------------------------------------
# Интегрирование noslip
# ---------------------------------------------------------------
def integrate_noslip(p, mission, out_csv):
    tau_fn, delta_fn, t_arr = make_interp(mission)

    f_vdot, f_psidot = symbolic_noslip(p)

    L = p["L"]
    r = p["r"]

    def rhs(t, state):
        x, y, psi, v = state
        tau = tau_fn(t)
        delta = delta_fn(t)

        v_dot = float(f_vdot(v, tau, delta))
        if v <= 0 and v_dot < 0:
            v_dot = 0.0
        psi_dot = float(f_psidot(v, delta))

        x_dot = v * np.cos(psi)
        y_dot = v * np.sin(psi)

        return [x_dot, y_dot, psi_dot, v_dot]

    y0 = [0.0, 0.0, 0.0, 0.0]
    t_span = (t_arr[0], t_arr[-1])
    t_eval = np.linspace(t_arr[0], t_arr[-1], 1500)

    sol = solve_ivp(
        rhs,
        t_span,
        y0,
        t_eval=t_eval,
        method="RK45",
        rtol=1e-8,
        atol=1e-10,
        max_step=0.01,
    )

    if not sol.success:
        raise RuntimeError(sol.message)
    t = sol.t
    x, y, psi, v = sol.y

    delta_out = np.array([delta_fn(ti) for ti in t])
    psi_dot_out = v * np.tan(delta_out) / L

    df = pd.DataFrame(
        {
            "t": t,
            "v_x": v,
            "v_y": np.zeros_like(v),
            "x": x,
            "y": y,
            "psi": psi,
            "psi_dot": psi_dot_out,
            "omega_RL": v / r,
            "omega_RR": v / r,
            "kappa_RL": np.zeros_like(v),
            "kappa_RR": np.zeros_like(v),
            "alpha_RL": np.zeros_like(v),
            "alpha_RR": np.zeros_like(v),
            "delta": delta_out,
        }
    )
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    df.to_csv(out_csv, index=False, float_format="%.6f")
    print(f"[noslip] -> {out_csv}  ({len(df)} строк)")
    return df


# ---------------------------------------------------------------
# Интегрирование slip
# ---------------------------------------------------------------
def integrate_slip(p, mission, out_csv):
    tau_fn, delta_fn, t_arr = make_interp(mission)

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

    N = m_total * g / 4.0       # статическая нормальная сила на колесо
    eps = 0.05

    def rhs(t, state):
        x, y, psi, vx, vy, psi_dot, om_RL, om_RR = state
        tau = tau_fn(t)
        delta = delta_fn(t)

        # --- скорости точек контакта в body-frame ---
        # RL
        vx_RL = vx - psi_dot * (B / 2.0)
        vy_RL = vy - psi_dot * l_r
        # RR
        vx_RR = vx + psi_dot * (B / 2.0)
        vy_RR = vy - psi_dot * l_r
        # FL
        vx_FL = vx - psi_dot * (B / 2.0)
        vy_FL = vy + psi_dot * l_f
        # FR
        vx_FR = vx + psi_dot * (B / 2.0)
        vy_FR = vy + psi_dot * l_f

        # --- проекции в систему колеса ---
        # задние (delta=0)
        vl_RL, vt_RL = vx_RL, vy_RL
        vl_RR, vt_RR = vx_RR, vy_RR
        # передние (повёрнуты на delta)
        cd, sd = np.cos(delta), np.sin(delta)
        vl_FL = vx_FL * cd + vy_FL * sd
        vt_FL = -vx_FL * sd + vy_FL * cd
        vl_FR = vx_FR * cd + vy_FR * sd
        vt_FR = -vx_FR * sd + vy_FR * cd

        # --- продольное проскальзывание ---
        den_RL = max(abs(r * om_RL), abs(vl_RL), eps)
        den_RR = max(abs(r * om_RR), abs(vl_RR), eps)
        kappa_RL = (r * om_RL - vl_RL) / den_RL
        kappa_RR = (r * om_RR - vl_RR) / den_RR

        # --- углы увода ---
        # alpha = atan2(v_lat, |v_long|); F_y = -C_alpha*alpha (против скольжения)
        alpha_RL = np.arctan2(vt_RL, max(abs(vl_RL), eps))
        alpha_RR = np.arctan2(vt_RR, max(abs(vl_RR), eps))
        alpha_FL = np.arctan2(vt_FL, max(abs(vl_FL), eps))
        alpha_FR = np.arctan2(vt_FR, max(abs(vl_FR), eps))

        # --- продольные силы (только задние ведут) ---
        Fx_RL = np.clip(C_kappa * kappa_RL, -mu_long * N, mu_long * N)
        Fx_RR = np.clip(C_kappa * kappa_RR, -mu_long * N, mu_long * N)
        Fx_FL = 0.0
        Fx_FR = 0.0

        # --- боковые силы ---
        Fy_RL = -np.clip(C_alpha * alpha_RL, -mu_lat * N, mu_lat * N)
        Fy_RR = -np.clip(C_alpha * alpha_RR, -mu_lat * N, mu_lat * N)
        Fy_FL = -np.clip(C_alpha * alpha_FL, -mu_lat * N, mu_lat * N)
        Fy_FR = -np.clip(C_alpha * alpha_FR, -mu_lat * N, mu_lat * N)

        # --- поворот передних сил в body-frame ---
        Fx_FL_b = Fx_FL * cd - Fy_FL * sd
        Fy_FL_b = Fx_FL * sd + Fy_FL * cd
        Fx_FR_b = Fx_FR * cd - Fy_FR * sd
        Fy_FR_b = Fx_FR * sd + Fy_FR * cd

        # --- сумма сил в body-frame ---
        sum_Fx = Fx_RL + Fx_RR + Fx_FL_b + Fx_FR_b
        sum_Fy = Fy_RL + Fy_RR + Fy_FL_b + Fy_FR_b

        # --- момент относительно CG ---
        M_RL = (-l_r) * Fy_RL - (B / 2.0) * Fx_RL
        M_RR = (-l_r) * Fy_RR - (-B / 2.0) * Fx_RR
        M_FL = l_f * Fy_FL_b - (B / 2.0) * Fx_FL_b
        M_FR = l_f * Fy_FR_b - (-B / 2.0) * Fx_FR_b
        sum_Mz = M_RL + M_RR + M_FL + M_FR

        # --- сопротивление качению (против продольной скорости) ---
        F_roll_total = f_roll * m_total * g
        F_roll_sign = np.tanh(vx / 0.01)

        # --- ускорения тела ---
        vx_dot = sum_Fx / m_total + vy * psi_dot - F_roll_total * F_roll_sign / m_total
        vy_dot = sum_Fy / m_total - vx * psi_dot
        psi_ddot = sum_Mz / I_zz

        # --- ускорения колёс ---
        om_RL_dot = (tau - Fx_RL * r) / I_w
        om_RR_dot = (tau - Fx_RR * r) / I_w

        # --- кинематика в world-frame ---
        x_dot = vx * np.cos(psi) - vy * np.sin(psi)
        y_dot = vx * np.sin(psi) + vy * np.cos(psi)

        return [
            x_dot,
            y_dot,
            psi_dot,
            vx_dot,
            vy_dot,
            psi_ddot,
            om_RL_dot,
            om_RR_dot,
        ]

    y0 = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    t_span = (t_arr[0], t_arr[-1])
    t_eval = np.linspace(t_arr[0], t_arr[-1], 2000)

    sol = solve_ivp(
        rhs,
        t_span,
        y0,
        t_eval=t_eval,
        method="BDF",
        rtol=1e-6,
        atol=1e-8,
        max_step=0.005,
    )

    if not sol.success:
        raise RuntimeError(sol.message)
    t = sol.t
    x, y, psi, vx, vy, psi_dot, om_RL, om_RR = sol.y

    # --- пересчёт kappa / alpha для вывода ---
    delta_out = np.array([delta_fn(ti) for ti in t])
    # Координаты центра задней оси, как в noslip.
    x += l_r * (1 - np.cos(psi))
    y -= l_r * np.sin(psi)
    n = len(t)

    kappa_RL = np.zeros(n)
    kappa_RR = np.zeros(n)
    alpha_RL = np.zeros(n)
    alpha_RR = np.zeros(n)

    for i in range(n):
        vxi = vx[i]
        vyi = vy[i]
        psii = psi_dot[i]
        di = delta_out[i]

        vx_RL = vxi - psii * (B / 2.0)
        vy_RL = vyi - psii * l_r
        vx_RR = vxi + psii * (B / 2.0)
        vy_RR = vyi - psii * l_r

        den_RL = max(abs(r * om_RL[i]), abs(vx_RL), eps)
        den_RR = max(abs(r * om_RR[i]), abs(vx_RR), eps)
        kappa_RL[i] = (r * om_RL[i] - vx_RL) / den_RL
        kappa_RR[i] = (r * om_RR[i] - vx_RR) / den_RR

        alpha_RL[i] = np.arctan2(vy_RL, max(abs(vx_RL), eps))
        alpha_RR[i] = np.arctan2(vy_RR, max(abs(vx_RR), eps))

    df = pd.DataFrame(
        {
            "t": t,
            "v_x": vx,
            "v_y": vy,
            "x": x,
            "y": y,
            "psi": psi,
            "psi_dot": psi_dot,
            "omega_RL": om_RL,
            "omega_RR": om_RR,
            "kappa_RL": kappa_RL,
            "kappa_RR": kappa_RR,
            "alpha_RL": alpha_RL,
            "alpha_RR": alpha_RR,
            "delta": delta_out,
        }
    )
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    df.to_csv(out_csv, index=False, float_format="%.6f")
    print(f"[slip]   -> {out_csv}  ({len(df)} строк)")
    return df


# ---------------------------------------------------------------
# Точка входа
# ---------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["noslip", "slip", "full"], default=None)
    ap.add_argument("--mission", default="all")
    args = ap.parse_args()

    p = load_params("config/params.yaml")
    mode = args.mode or p["mode"]

    if mode == "full":
        print("[calc_refs] режим full -> используем slip-математику (без крена)")
        mode_int = "slip"
    else:
        mode_int = mode

    if args.mission == "all":
        missions = ["straight", "turn", "curve"]
        if mode_int != "noslip":
            missions.append("slip_test")
    else:
        missions = [args.mission]

    for m in missions:
        mission_path = f"missions/{m}.csv"
        if not os.path.exists(mission_path):
            raise FileNotFoundError(mission_path)
        mission = pd.read_csv(mission_path)
        out_csv = f"results/ref_{m}.csv"
        if mode_int == "noslip":
            integrate_noslip(p, mission, out_csv)
        else:
            integrate_slip(p, mission, out_csv)

    print("[calc_refs] готово.")


if __name__ == "__main__":
    main()