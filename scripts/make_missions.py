import numpy as np
import pandas as pd
import os

os.makedirs("missions", exist_ok=True)

dt = 0.1
T = 15.0
t = np.arange(0, T + dt/2, dt)

# --- straight: без поворота, бокового ускорения нет -> можно оставить 5.0 ---
tau = np.where(t >= 1.0, 5.0, 0.0)
delta = np.zeros_like(t)
pd.DataFrame({"t": t, "tau": tau, "delta": delta}).to_csv("missions/straight.csv", index=False)

# --- turn: уменьшаем тягу до 2.0 Н·м, чтобы v^2/R < mu2*g ---
tau = np.where(t >= 1.0, 2.0, 0.0)
delta = np.where(t >= 6.0, 0.25, 0.0)
pd.DataFrame({"t": t, "tau": tau, "delta": delta}).to_csv("missions/turn.csv", index=False)

# --- curve: тоже 2.0 Н·м ---
tau = np.where(t >= 1.0, 2.0, 0.0)
delta = np.where((t >= 3.0) & (t <= 13.0),
                 0.2 * np.sin(2 * np.pi * (t - 3.0) / 10.0), 0.0)
pd.DataFrame({"t": t, "tau": tau, "delta": delta}).to_csv("missions/curve.csv", index=False)