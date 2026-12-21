#!/usr/bin/env python3
"""
sim_runner.py — ROS 2 узел живой симуляции миссии с сравнением и маркерами.

Что делает:
  1. Читает missions/<m>.csv (t, tau, delta).
  2. Интегрирует продольную динамику: m_eff*dv/dt = 2*tau/r - f_roll*m*g,
     получает v_ref(t) — целевую скорость для ackermann_drive.
  3. Публикует /cmd_vel: linear.x = v_ref, angular.z = v_ref*tan(delta)/L.
  4. Подписан на /odom и /joint_states (use_sim_time=true → работа по /clock).
  5. Каждые 0.5 с симуляции печатает:
        t | e_xy | e_psi | v_ref | v_act | kappa_RL | alpha_RL
     и пишет results/live_errors_<m>.csv.
  6. Публикует Marker(LINE_STRIP): /ref_path (красный) и /actual_path (зелёный).
  7. По завершении миссии сохраняет results/gazebo_<m>.csv и выходит.

ВАЖНОЕ ЗАМЕЧАНИЕ ПРО ЗАВИСИМОСТЬ ОТ /odom:
  gazebo_ros_ackermann_drive публикует /odom по колёсным энкодерам (dead reckoning).
  • noslip: энкодеры = ground truth, /odom совпадает с траекторией.
  • slip:   колёса крутятся быстрее, чем едет кузов → /odom «убегает» от ref,
            именно это и показывает разницу моделей.
  Для количественной валидации slip-модели Gazebo (ground truth) — добавить
  в xacro libgazebo_ros_p3d.so (см. примечание в конце части 2).
"""

import argparse
import os
import sys

import numpy as np
import pandas as pd
import yaml

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker


# =============================================================
# Узел
# =============================================================
class SimRunner(Node):
    def __init__(self, mission_name: str, mode: str, params: dict):
        super().__init__(
            "sim_runner",
            parameter_overrides=[
                Parameter("use_sim_time", Parameter.Type.BOOL, True),
            ],
        )
        self.mission_name = mission_name
        self.mode = mode
        self.p = params
        self._done = False
        self._finalized = False

        # --- миссия ---
        mission_path = f"missions/{mission_name}.csv"
        if not os.path.exists(mission_path):
            self.get_logger().error(f"Нет файла миссии {mission_path}")
            self._done = True
            return
        self.mission = pd.read_csv(mission_path)
        self.m_t = self.mission["t"].values.astype(float)
        self.m_tau = self.mission["tau"].values.astype(float)
        self.m_delta = self.mission["delta"].values.astype(float)
        self.t_end = float(self.m_t[-1])

        # --- целевая скорость v_ref(t) из tau(t) ---
        self.v_ref_grid = self._compute_vref_grid()

        # --- эталон ---
        ref_path = f"results/ref_{mission_name}.csv"
        self.ref = pd.read_csv(ref_path) if os.path.exists(ref_path) else None
        if self.ref is None:
            self.get_logger().warn(f"Нет {ref_path}, живое сравнение отключено")

        # --- актуальные точки для маркера ---
        self.actual_points = []

        # --- журналы ---
        self.gazebo_rows = []
        self.error_rows = []

        # --- тайминг ---
        self.t0 = None             # момент старта миссии (sim time)
        self.latest_odom = None
        self.latest_js = None
        self._last_marker_pub_t = -10.0
        self._last_print_t = -10.0

        # --- публикаторы ---
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.ref_marker_pub = self.create_publisher(Marker, "/ref_path", 10)
        self.act_marker_pub = self.create_publisher(Marker, "/actual_path", 10)

        # --- подписчики ---
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

        # --- таймеры ---
        self.create_timer(0.02, self._control_tick)   # 50 Hz
        self.create_timer(0.50, self._status_tick)    # 2 Hz

        # --- один раз публикуем эталонный маркер ---
        self._publish_ref_marker()

        self.get_logger().info(
            f"sim_runner: mission={mission_name} mode={mode} T_end={self.t_end:.2f}s"
        )

    # ---------------------------------------------------------
    # Интегрирование tau → v_ref
    # ---------------------------------------------------------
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

    # ---------------------------------------------------------
    # Время симуляции
    # ---------------------------------------------------------
    def _sim_time(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------
    # Колбэки
    # ---------------------------------------------------------
    def _odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def _js_cb(self, msg: JointState):
        self.latest_js = msg

    # ---------------------------------------------------------
    # Маркеры
    # ---------------------------------------------------------
    def _make_marker(self, points, r, g, b, ns):
        m = Marker()
        m.header.frame_id = "odom"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.03
        m.color.r, m.color.g, m.color.b, m.color.a = float(r), float(g), float(b), 1.0
        m.pose.orientation.w = 1.0
        for (x, y, z) in points:
            m.points.append(Point(x=float(x), y=float(y), z=float(z)))
        return m

    def _publish_ref_marker(self):
        if self.ref is None:
            return
        pts = [(float(r["x"]), float(r["y"]), 0.02) for _, r in self.ref.iterrows()]
        if not pts:
            return
        self.ref_marker_pub.publish(self._make_marker(pts, 1.0, 0.0, 0.0, "ref_path"))

    def _publish_act_marker(self):
        pts = self.actual_points if self.actual_points else [(0.0, 0.0, 0.02)]
        self.act_marker_pub.publish(self._make_marker(pts, 0.0, 1.0, 0.0, "actual_path"))

    # ---------------------------------------------------------
    # Главный такт управления (50 Hz)
    # ---------------------------------------------------------
    def _control_tick(self):
        if self._done:
            return
        if self.latest_odom is None:
            return  # ждём появления /odom

        now = self._sim_time()
        if self.t0 is None:
            self.t0 = now + 1.0  # 1 секунда «устояться» после спавна
            self.get_logger().info(
                f"t0 установлен, миссия стартует через 1 с (sim_time={now:.2f})"
            )
            return

        t_rel = now - self.t0

        # --- предмиссионная пауза: нулевая команда ---
        if t_rel < 0.0:
            self.cmd_pub.publish(Twist())
            return

        # --- завершение ---
        if t_rel > self.t_end + 1.0:
            self._done = True
            return

        t_m = min(t_rel, self.t_end)
        tau, delta, v_ref = self._interp_mission(t_m)

        # --- публикуем cmd_vel ---
        cmd = Twist()
        cmd.linear.x = float(v_ref)
        if abs(delta) > 1e-4 and abs(v_ref) > 1e-6:
            cmd.angular.z = float(v_ref * np.tan(delta) / self.p["L"])
        else:
            cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

        # --- читаем /odom ---
        od = self.latest_odom
        pos = od.pose.pose.position
        q = od.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = float(np.arctan2(siny, cosy))

        vx = float(od.twist.twist.linear.x)
        vy = float(od.twist.twist.linear.y)
        psi_dot = float(od.twist.twist.angular.z)

        # --- читаем /joint_states ---
        omega_RL = omega_RR = 0.0
        steer_FL = steer_FR = 0.0
        susp_FL = susp_FR = 0.0
        if self.latest_js is not None:
            names = self.latest_js.name
            pos_arr = self.latest_js.position
            vel_arr = self.latest_js.velocity
            for i, n in enumerate(names):
                if n == "drive_RL" and i < len(vel_arr):
                    omega_RL = float(vel_arr[i])
                elif n == "drive_RR" and i < len(vel_arr):
                    omega_RR = float(vel_arr[i])
                elif n == "steer_FL" and i < len(pos_arr):
                    steer_FL = float(pos_arr[i])
                elif n == "steer_FR" and i < len(pos_arr):
                    steer_FR = float(pos_arr[i])
                elif n == "susp_FL" and i < len(pos_arr):
                    susp_FL = float(pos_arr[i])
                elif n == "susp_FR" and i < len(pos_arr):
                    susp_FR = float(pos_arr[i])

        # --- пишем в журнал ---
        self.actual_points.append((float(pos.x), float(pos.y), 0.02))
        self.gazebo_rows.append(
            {
                "t": t_rel,
                "v_x": vx,
                "x": float(pos.x),
                "y": float(pos.y),
                "psi": yaw,
                "psi_dot": psi_dot,
                "steer_FL": steer_FL,
                "steer_FR": steer_FR,
                "susp_FL": susp_FL,
                "susp_FR": susp_FR,
                "omega_RL": omega_RL,
                "omega_RR": omega_RR,
            }
        )

        # --- ошибки относительно ref ---
        if self.ref is not None:
            x_ref = float(np.interp(t_rel, self.ref["t"].values, self.ref["x"].values))
            y_ref = float(np.interp(t_rel, self.ref["t"].values, self.ref["y"].values))
            psi_ref = float(
                np.interp(t_rel, self.ref["t"].values, self.ref["psi"].values)
            )
            v_ref_true = float(
                np.interp(t_rel, self.ref["t"].values, self.ref["v_x"].values)
            )

            e_xy = float(np.hypot(pos.x - x_ref, pos.y - y_ref))
            e_psi = float(yaw - psi_ref)

            r_w = self.p["r"]
            B = self.p["B"]
            l_r = self.p["l_r"]
            eps = 1e-6

            vx_RL = vx - psi_dot * B / 2.0
            vx_RR = vx + psi_dot * B / 2.0
            den_RL = max(abs(r_w * omega_RL), abs(vx_RL), eps)
            den_RR = max(abs(r_w * omega_RR), abs(vx_RR), eps)
            kappa_RL = float((r_w * omega_RL - vx_RL) / den_RL)
            kappa_RR = float((r_w * omega_RR - vx_RR) / den_RR)

            vy_RL = vy - psi_dot * l_r
            alpha_RL = float(np.arctan2(vy_RL, max(abs(vx_RL), eps)))

            self.error_rows.append(
                {
                    "t": t_rel,
                    "e_xy": e_xy,
                    "e_psi": e_psi,
                    "v_ref": v_ref_true,
                    "v_act": vx,
                    "kappa_RL": kappa_RL,
                    "alpha_RL": alpha_RL,
                }
            )

    # ---------------------------------------------------------
    # Периодический вывод (2 Hz)
    # ---------------------------------------------------------
    def _status_tick(self):
        if self._done and not self._finalized:
            self._finalize()
            return
        now = self._sim_time()
        # маркер фактического пути
        if now - self._last_marker_pub_t >= 0.3 and self.actual_points:
            self._publish_act_marker()
            self._last_marker_pub_t = now
        # печать в лог
        if now - self._last_print_t >= 0.5 and self.error_rows:
            last = self.error_rows[-1]
            self.get_logger().info(
                f"t={last['t']:6.2f} | e_xy={last['e_xy']:7.4f} | "
                f"e_psi={last['e_psi']:+7.4f} | v_ref={last['v_ref']:6.3f} | "
                f"v_act={last['v_act']:6.3f} | "
                f"kappa_RL={last['kappa_RL']:+7.4f} | "
                f"alpha_RL={last['alpha_RL']:+7.4f}"
            )
            self._last_print_t = now

    # ---------------------------------------------------------
    # Финализация
    # ---------------------------------------------------------
    def _finalize(self):
        if self._finalized:
            return
        self._finalized = True
        os.makedirs("results", exist_ok=True)
        if self.gazebo_rows:
            pd.DataFrame(self.gazebo_rows).to_csv(
                f"results/gazebo_{self.mission_name}.csv",
                index=False,
                float_format="%.6f",
            )
            self.get_logger().info(
                f"-> results/gazebo_{self.mission_name}.csv ({len(self.gazebo_rows)} строк)"
            )
        if self.error_rows:
            pd.DataFrame(self.error_rows).to_csv(
                f"results/live_errors_{self.mission_name}.csv",
                index=False,
                float_format="%.6f",
            )
            self.get_logger().info(
                f"-> results/live_errors_{self.mission_name}.csv "
                f"({len(self.error_rows)} строк)"
            )
        # финальный маркер фактического пути
        self._publish_act_marker()


# =============================================================
# Точка входа
# =============================================================
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mission", default="straight")
    parser.add_argument("--mode", default="slip")
    args, ros_args = parser.parse_known_args()

    with open("config/params.yaml") as f:
        params = yaml.safe_load(f)

    rclpy.init(args=ros_args if ros_args else None)
    node = SimRunner(args.mission, args.mode, params)

    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node._finalize()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    sys.exit(0)


if __name__ == "__main__":
    main()