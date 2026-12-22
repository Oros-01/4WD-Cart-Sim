"""Вынужденные колебания кузова при заданной траектории проезда."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd
import yaml
from scipy.signal import lsim

WHEELS = ["FL", "FR", "RL", "RR"]


def calculate():
    p = yaml.safe_load(Path("config/params.yaml").read_text("utf8"))
    data = pd.read_csv("results/bumps.csv")
    t = data.t.to_numpy()
    if not np.all(np.diff(t) > 0) or data.x.max() < 5.6:
        raise ValueError("Нужен полный заезд с возрастающими метками времени")
    m = p["m_chassis"] - 6*p["m_carrier"]
    k, c = p["susp_k"], p["susp_c"]
    mass = np.diag([m, p["Ixx_chassis"], p["Iyy_chassis"]])
    x = np.repeat([p["l_f"], -p["l_r"]], 2)
    y = np.array([1,-1,1,-1])*p["B"]/2
    H = np.column_stack([np.ones(4), y, -x])
    static = H @ np.linalg.solve(k*H.T@H, [m*p["g"],0,0])
    grid = np.linspace(0, t[-1], int(np.ceil(t[-1]/.002))+1)
    yaw = np.interp(grid,t,data.yaw)[:,None]
    X = np.interp(grid,t,data.x)[:,None] + x*np.cos(yaw) - y*np.sin(yaw)
    Y = np.interp(grid,t,data.y)[:,None] + x*np.sin(yaw) + y*np.cos(yaw)
    road = np.zeros_like(X)
    for model in ET.parse("models/bumps.world").findall(".//model"):
        if not model.get("name").startswith("bump_"):
            continue
        cx,cy,cz = map(float,model.findtext("pose").split()[:3])
        cylinder = model.find(".//collision/geometry/cylinder")
        radius = float(cylinder.findtext("radius"))
        width = float(cylinder.findtext("length"))
        arc = np.sqrt(np.maximum(0,(radius+p["r"])**2 - (X-cx)**2))
        rise = np.where(abs(Y-cy) <= width/2, cz+arc-p["r"], 0)
        road = np.maximum(road,rise)
    dr = np.gradient(road,grid,axis=0)
    P = np.linalg.solve(mass,H.T)
    A = np.block([[np.zeros((3,3)),np.eye(3)],[-k*P@H,-c*P@H]])
    B = np.vstack([np.zeros((3,4)),P])
    _,state,_ = lsim((A,B,np.eye(6),np.zeros((6,4))),k*road+c*dr,grid)
    travel = static + road - state[:,:3]@H.T
    force = k*travel + c*(dr-state[:,3:]@H.T)
    result = pd.DataFrame({"t":t,"x":data.x})
    metrics = []
    for field,values in zip(["z","roll","pitch"],state.T):
        result[field] = np.interp(t,grid,values)
    for j,w in enumerate(WHEELS):
        measured = data[w].to_numpy()*1000
        pred = np.interp(t,grid,travel[:,j])*1000
        result[w+"_mm"] = measured
        result[w+"_calc_mm"] = pred
        result[w+"_road_mm"] = np.interp(t,grid,road[:,j])*1000
        result[w+"_force_N"] = np.interp(t,grid,force[:,j])
        moving = t >= 2
        error = (pred-measured)[moving]
        metrics.append([w,static[j]*1000,measured[(t>.4)&(t<1.9)].mean(),
                        pred.min(),pred.max(),measured.min(),measured.max(),
                        np.sqrt(np.mean(error**2)),abs(error).max(),force[:,j].max()])
    summary = pd.DataFrame(metrics,columns=["wheel","static_mm","rest_gz_mm",
        "min_calc_mm","max_calc_mm","min_gz_mm","max_gz_mm","rmse_mm","max_err_mm","peak_force_N"])
    if not np.isfinite(result.to_numpy()).all():
        raise ValueError("Ошибка интегрирования")
    result.to_csv("results/suspension.csv",index=False,float_format="%.7f")
    summary.to_csv("results/suspension_metrics.csv",index=False,float_format="%.5f")
    return result,summary


if __name__ == "__main__":
    print(calculate()[1].round(3).to_string(index=False))
