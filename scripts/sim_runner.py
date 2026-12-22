#!/usr/bin/env python3
"""Публикация заданий Ackermann и запись телеметрии в симуляционном времени."""


import argparse
import os
import sys

import numpy as np
import pandas as pd
import yaml

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from geometry_msgs.msg import Point
from cmd_publisher import MissionPublisher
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
            raise FileNotFoundError(mission_path)
        self.mission = pd.read_csv(mission_path)
        self.t_end = float(self.mission["t"].iloc[-1])

        # --- целевая скорость v_ref(t) из tau(t) ---
        self.driver = MissionPublisher(self, self.mission, params)

        # --- эталон ---
        ref_path = f"results/ref_{mission_name}.csv"
        self.ref = pd.read_csv(ref_path) if os.path.exists(ref_path) else None
        if self.ref is None:
            self.get_logger().warn(f"Нет {ref_path}, живое сравнение отключено")

        # --- актуальные точки для маркера ---
        self.actual_points = []

        # --- журналы ---
        self.gazebo_rows = []
        self.commands = []
        self.error_rows = []

        # --- тайминг ---
        self.t0 = None             # момент старта миссии (sim time)
        self.latest_odom = None
        self.latest_js = None
        self._last_marker_pub_t = -10.0
        self._last_print_t = -10.0

        # --- публикаторы ---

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
        if self.latest_odom is None or self.latest_js is None:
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
            self.driver.stop()
            return

        # --- завершение ---
        if t_rel > self.t_end:
            self.driver.stop()
            self._done = True
            return

        if self.commands and t_rel <= self.commands[-1]["t"]:
            return
        t_m = min(t_rel, self.t_end)
        self.commands.append(self.driver.publish(t_m))

        # --- читаем /odom ---
        od = self.latest_odom
        pos = od.pose.pose.position
        q = od.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = float(np.arctan2(siny, cosy))

        # Сравниваем положения середины задней оси.
        x = pos.x + self.p["l_r"] * (1 - np.cos(yaw))
        y = pos.y - self.p["l_r"] * np.sin(yaw)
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

        if not np.isfinite([vx, vy, x, y, yaw, psi_dot, susp_FL, susp_FR, omega_RL, omega_RR]).all():
            raise RuntimeError("Gazebo вернул нечисловое состояние")

        # --- пишем в журнал ---
        self.actual_points.append((float(x), float(y), 0.02))
        self.gazebo_rows.append(
            {
                "t": t_rel,
                "v_x": vx,
                "v": vx,
                "v_y": vy,
                "x": float(x),
                "y": float(y),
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

            e_xy = float(np.hypot(x - x_ref, y - y_ref))
            e_psi = float((yaw - psi_ref + np.pi) % (2*np.pi) - np.pi)

            r_w = self.p["r"]
            B = self.p["B"]
            l_r = self.p["l_r"]
            eps = 0.05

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
            self._publish_ref_marker()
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
        if self.commands:
            pd.DataFrame(self.commands).to_csv(
                f"results/gazebo_cmd_{self.mission_name}.csv", index=False, float_format="%.6f"
            )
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

    with open("config/params.yaml", encoding="utf-8") as f:
        params = yaml.safe_load(f)

    rclpy.init(args=ros_args if ros_args else None)
    node = SimRunner(args.mission, args.mode, params)

    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node._done and node.gazebo_rows:
            node._finalize()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    sys.exit(0 if node._done and node.gazebo_rows else 1)


if __name__ == "__main__":
    main()