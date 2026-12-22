"""Сканирование плоской модели и оценка вертикальной динамики одного угла."""
import argparse
import itertools
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import pandas as pd
from calc_refs import integrate_slip, integrate_noslip, load_params


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["noslip", "slip", "full"], default="slip")
    parser.add_argument("--workdir", default="results")
    args = parser.parse_args()
    base = load_params()
    Path(args.workdir).mkdir(parents=True, exist_ok=True)
    mass = base["m_chassis"] + 4*base["m_wheel"]
    sprung = base["m_chassis"]/4
    rows = []
    integrate = integrate_noslip if args.mode == "noslip" else integrate_slip
    with TemporaryDirectory(dir=args.workdir) as tmp:
        # В плоских уравнениях нет h, k, c. Повторно используем одинаковые решения.
        for mu in [0.8, 1.2, 1.6]:
            params = dict(base, mu_long=mu, mu_lat=mu)
            straight, test = [
                integrate(params, pd.read_csv(f"missions/{name}.csv"), f"{tmp}/{name}.csv")
                for name in ("straight", "slip_test")
            ]
            for h, k, c in itertools.product([0.25, 0.30, 0.40], [10000, 15000, 20000], [100, 150, 250]):
                rows.append(dict(h_cg=h, susp_k=k, susp_c=c, mu_lat=mu,
                    v_ss=straight.loc[straight.t >= 12, "v_x"].mean(),
                    max_kappa=test.kappa_RL.abs().max(), max_alpha=test.alpha_RL.abs().max(),
                    sag_m=sprung*base["g"]/k, damping_ratio=c/(2*np.sqrt(k*sprung)),
                    lateral_limit=base["g"]*base["B"]/(2*h),
                    normal_load_N=mass*base["g"]/4))
    pd.DataFrame(rows).to_csv("results/sweep.csv", index=False, float_format="%.6f")


if __name__ == "__main__":
    main()
