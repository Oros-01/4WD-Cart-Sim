#!/usr/bin/env python3
"""
sweep.py — параметрическое сканирование по h_cg, susp_k, susp_c, mu.

Для каждой комбинации:
  1. Создаёт временную копию params.yaml.
  2. Запускает calc_refs.py (только straight + slip_test — быстро).
  3. Прогоняет лёгкую «аналитическую» оценку метрик (без Gazebo):
     - максимальная скорость
     - длина тормозного пути (по эталону)
     - max |kappa| в slip_test (насколько модель проскальзывает)
  4. Пишет строку в results/sweep.csv.

Запуск симуляции в Gazebo для каждой точки — по флагу --with-gazebo
(по умолчанию выключено: 4 параметра × 3 значения = 81 точка,
Gazebo-прогон занял бы часы).
"""

import argparse
import itertools
import os
import shutil
import subprocess
import sys

import numpy as np
import pandas as pd
import yaml


# =============================================================
# Работа с params.yaml
# =============================================================
def load_params(path="config/params.yaml"):
    with open(path) as f:
        return yaml.safe_load(f)


def dump_params(p, path):
    with open(path, "w") as f:
        yaml.safe_dump(p, f, sort_keys=False, allow_unicode=True)


# =============================================================
# Метрики по эталону
# =============================================================
def metrics_from_ref(mode):
    """Читает results/ref_straight.csv и results/ref_slip_test.csv (если есть)."""
    out = {
        "v_ss": float("nan"),
        "max_kappa": float("nan"),
        "max_alpha": float("nan"),
        "stop_distance": float("nan"),
    }

    st = "results/ref_straight.csv"
    if os.path.exists(st):
        df = pd.read_csv(st)
        if len(df) > 5:
            mask = df["t"] > df["t"].iloc[-1] - 3.0
            out["v_ss"] = float(df.loc[mask, "v_x"].mean())

    stt = "results/ref_slip_test.csv"
    if os.path.exists(stt):
        df = pd.read_csv(stt)
        if len(df) > 5:
            out["max_kappa"] = float(np.abs(df["kappa_RL"]).max())
            out["max_alpha"] = float(np.abs(df["alpha_RL"]).max())

    # тормозной путь: от начала миссии до остановки v_x < 0.1
    if os.path.exists(st):
        df = pd.read_csv(st)
        # в straight торможения нет; оценим по curve как «разгон + поворот»
        pass

    return out


# =============================================================
# Прогон одного варианта
# =============================================================
def run_variant(base_params, overrides, mode, workdir):
    os.makedirs(workdir, exist_ok=True)

    p = dict(base_params)
    p.update(overrides)

    # временные пути: чтобы не затирать основные файлы
    tmp_params = os.path.join(workdir, "params.yaml")
    dump_params(p, tmp_params)

    # симлинк на missions (не копируем)
    missions_src = os.path.abspath("missions")
    missions_dst = os.path.join(workdir, "missions")
    if not os.path.exists(missions_dst):
        os.symlink(missions_src, missions_dst)

    # results — отдельная папка на вариант
    res_dir = os.path.join(workdir, "results")
    os.makedirs(res_dir, exist_ok=True)

    # запускаем calc_refs с подменённым params.yaml через env-переменную
    # (calc_refs читает "config/params.yaml" — создадим симлинк в workdir)
    cfg_dir = os.path.join(workdir, "config")
    os.makedirs(cfg_dir, exist_ok=True)
    cfg_dst = os.path.join(cfg_dir, "params.yaml")
    if os.path.lexists(cfg_dst):
        os.remove(cfg_dst)
    os.symlink(tmp_params, cfg_dst)

    cmd = [
        sys.executable,
        os.path.abspath("scripts/calc_refs.py"),
        "--mode", mode,
        "--mission", "all",
    ]
    try:
        subprocess.run(
            cmd,
            cwd=workdir,
            check=True,
            timeout=300,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
    except Exception as e:
        return {"error": str(e)[:200]}

    return {}


# =============================================================
# Точка входа
# =============================================================
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", default="slip")
    parser.add_argument("--with-gazebo", action="store_true",
                        help="(опционально) прогнать Gazebo для каждой точки")
    parser.add_argument("--workdir", default="results/sweep_tmp")
    args = parser.parse_args()

    os.makedirs("results", exist_ok=True)
    os.makedirs(args.workdir, exist_ok=True)

    base = load_params()

    # --- сетки параметров ---
    h_grid = [0.25, 0.30, 0.40]
    k_grid = [10000.0, 15000.0, 20000.0]
    c_grid = [100.0, 150.0, 250.0]
    mu_grid = [0.8, 1.2, 1.6]

    combos = list(itertools.product(h_grid, k_grid, c_grid, mu_grid))
    print(f"[sweep] всего комбинаций: {len(combos)}")

    rows = []
    for idx, (h, k, c, mu) in enumerate(combos):
        overrides = {
            "h_cg": h,
            "susp_k": k,
            "susp_c": c,
            "mu_lat": mu,
            "mu_long": mu,
        }
        workdir = os.path.join(args.workdir, f"variant_{idx:03d}")
        print(
            f"[sweep] {idx+1}/{len(combos)}  h={h}  k={k}  c={c}  mu={mu}"
        )

        err = run_variant(base, overrides, args.mode, workdir)
        if err:
            rows.append(
                {
                    "h_cg": h,
                    "susp_k": k,
                    "susp_c": c,
                    "mu_lat": mu,
                    "v_ss": float("nan"),
                    "max_kappa": float("nan"),
                    "max_alpha": float("nan"),
                    "error": err.get("error", ""),
                }
            )
            continue

        # читаем результаты из workdir/results
        metrics = metrics_from_ref(args.mode)
        # metrics_from_ref смотрит в cwd; перечитаем явно
        v_ss = float("nan")
        max_kappa = float("nan")
        max_alpha = float("nan")

        f_st = os.path.join(workdir, "results", "ref_straight.csv")
        if os.path.exists(f_st):
            df = pd.read_csv(f_st)
            if len(df) > 5:
                mask = df["t"] > df["t"].iloc[-1] - 3.0
                v_ss = float(df.loc[mask, "v_x"].mean())

        f_stt = os.path.join(workdir, "results", "ref_slip_test.csv")
        if os.path.exists(f_stt):
            df = pd.read_csv(f_stt)
            if len(df) > 5:
                max_kappa = float(np.abs(df["kappa_RL"]).max())
                max_alpha = float(np.abs(df["alpha_RL"]).max())

        rows.append(
            {
                "h_cg": h,
                "susp_k": k,
                "susp_c": c,
                "mu_lat": mu,
                "v_ss": v_ss,
                "max_kappa": max_kappa,
                "max_alpha": max_alpha,
                "error": "",
            }
        )

    df = pd.DataFrame(rows)
    df.to_csv("results/sweep.csv", index=False, float_format="%.6f")
    print(f"[sweep] -> results/sweep.csv ({len(df)} строк)")

    # --- краткая сводка: лучший/худший по max_kappa ---
    valid = df.dropna(subset=["max_kappa"])
    if len(valid) > 0:
        best = valid.loc[valid["max_kappa"].idxmin()]
        worst = valid.loc[valid["max_kappa"].idxmax()]
        print(
            f"[sweep] min max_kappa={best['max_kappa']:.4f} "
            f"(h={best['h_cg']}, k={best['susp_k']}, c={best['susp_c']}, "
            f"mu={best['mu_lat']})"
        )
        print(
            f"[sweep] max max_kappa={worst['max_kappa']:.4f} "
            f"(h={worst['h_cg']}, k={worst['susp_k']}, c={worst['susp_c']}, "
            f"mu={worst['mu_lat']})"
        )


if __name__ == "__main__":
    main()