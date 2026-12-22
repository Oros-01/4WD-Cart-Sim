#!/usr/bin/env python3
"""
sim.launch.py — запуск полного цикла симуляции.

Аргументы:
  mission := straight | turn | curve | slip_test
  mode    := slip | noslip | full
  rviz    := true | false
  gui     := true | false     (gzclient)

Что делает:
  1. gzserver + (опционально) gzclient с models/flat.world.
  2. spawn_entity.py — rover_<mode>.urdf на (0,0,0.45).
  3. rviz2 с rviz/rover.rviz (если rviz:=true).
  4. sim_runner.py --mission <m> --mode <mode>.

Все узлы — с use_sim_time:=true.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    mission_val = LaunchConfiguration("mission").perform(context)
    mode_val = LaunchConfiguration("mode").perform(context)
    rviz_val = LaunchConfiguration("rviz").perform(context)
    gui_val = LaunchConfiguration("gui").perform(context)

    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")

    world_path = os.path.abspath("models/flat.world")
    urdf_path = os.path.abspath(f"results/rover_{mode_val}.urdf")
    rviz_cfg = os.path.abspath("rviz/rover.rviz")
    sim_runner_script = os.path.abspath("scripts/sim_runner.py")

    if not os.path.exists(urdf_path):
        raise RuntimeError(
            f"Нет {urdf_path}. Сначала выполните run.sh (шаг сборки URDF)."
        )

    # ---- Gazebo ----
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world_path,
            "verbose": "false",
            "gui": gui_val,
        }.items(),
    )

    # ---- Spawn ----
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "rover",
            "-file", urdf_path,
            "-x", "0", "-y", "0", "-z", "0.45",
            "-robot_namespace", "/",
        ],
        output="screen",
    )

    # ---- RViz ----
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_rover",
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(rviz_val),
        output="screen",
    )

    # ---- sim_runner ----
    sim_runner = ExecuteProcess(
        cmd=[
            "python3", sim_runner_script,
            "--mission", mission_val,
            "--mode", mode_val,
        ],
        on_exit=[Shutdown(reason="Миссия завершена")],
        additional_env={"PYTHONUNBUFFERED": "1"},
        output="screen",
    )

    return [
        gazebo_launch,
        TimerAction(period=3.0, actions=[spawn]),
        TimerAction(period=5.0, actions=[rviz_node]),
        TimerAction(period=6.0, actions=[sim_runner]),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mission", default_value="straight",
                description="straight | turn | curve | slip_test",
            ),
            DeclareLaunchArgument(
                "mode", default_value="slip",
                description="slip | noslip | full",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true",
                description="Запускать ли RViz",
            ),
            DeclareLaunchArgument(
                "gui", default_value="true",
                description="Запускать ли gzclient (GUI Gazebo)",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )