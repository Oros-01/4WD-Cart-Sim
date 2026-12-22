"""Публикация CSV-миссии по таймеру узла SimRunner."""
import numpy as np
from geometry_msgs.msg import Twist


class MissionPublisher:
    def __init__(self, node, mission, params):
        self.p = params
        values = mission[["t", "tau", "delta"]].to_numpy(dtype=float)
        self.m_t, self.m_tau, self.m_delta = values.T
        if len(values) < 2 or not np.isfinite(values).all() or np.any(np.diff(self.m_t) <= 0):
            raise ValueError("Нужны конечные значения и строго возрастающее время")
        if np.max(np.abs(self.m_delta)) > params["delta_max"]:
            raise ValueError("Угол руления превышает delta_max")
        self.v_ref_grid = self._compute_vref_grid()
        self.publisher = node.create_publisher(Twist, "/cmd_vel", 10)

    def _compute_vref_grid(self) -> np.ndarray:
        m_total = self.p["m_chassis"] + 4.0 * self.p["m_wheel"]
        I_w = self.p["I_wheel"]
        r = self.p["r"]
        f_roll = self.p["f_roll"]
        g = self.p["g"]
        m_eff = m_total + 2.0 * I_w / r**2

        v = np.zeros_like(self.m_t)
        for i in range(1, len(self.m_t)):
            dt = self.m_t[i] - self.m_t[i - 1]
            tau = self.m_tau[i]
            a = (2.0 * tau / r - f_roll * m_total * g) / m_eff
            v[i] = max(0.0, v[i - 1] + a * dt)
        return v

    def _interp_mission(self, t: float):
        tau = float(np.interp(t, self.m_t, self.m_tau))
        delta = float(np.interp(t, self.m_t, self.m_delta))
        v_ref = float(np.interp(t, self.m_t, self.v_ref_grid))
        return tau, delta, v_ref

    def publish(self, t):
        tau, delta, speed = self._interp_mission(t)
        cmd = Twist()
        # Обратная связь плагина берётся с правого заднего колеса.
        speed *= 1 + self.p["B"] * np.tan(delta) / (2*self.p["L"])
        cmd.linear.x = float(speed)
        cmd.angular.z = delta
        self.publisher.publish(cmd)
        return dict(t=t, tau=tau, delta=delta, v_cmd=speed)

    def stop(self):
        self.publisher.publish(Twist())
