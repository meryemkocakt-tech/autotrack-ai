"""
AutoTrack AI - Hepsini tek komutla baslatma dosyasi (WP7 entegrasyon)
Sorumlu: Meryem Nur Kocak

Once OpenZeka'nin kendi sistemi (kamera, LiDAR, joystick, oncelik secici, VESC)
her zamanki gibi acilir. Sonra proje klasorunde:

    ros2 launch launch/autotrack.launch.py

Secenekler:
    max_speed:=0.6            Esma'nin hiz sinirlayicisinin ust siniri (m/s)
    require_obstacle:=false   Sevval'in engel dugumu olmadan denemek icin
    lb_button:=4              joystick LB tusunun sirasi
    start_button:=7           joystick "Basla" tusunun sirasi

Komut zinciri: karar dugumu -> /drive_raw -> hiz sinirlayici -> /drive
               -> oncelik secici (joystick onde) -> motor
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = os.path.join(ROOT, "src")


def node(script, *params):
    """Bir python dosyasini ROS parametreleriyle baslatir."""
    cmd = ["python3", os.path.join(SRC, script)]
    if params:
        cmd.append("--ros-args")
        for name in params:
            cmd += ["-p", [name, ":=", LaunchConfiguration(name)]]
    return ExecuteProcess(cmd=cmd, output="screen")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("max_speed", default_value="0.6"),
        DeclareLaunchArgument("require_obstacle", default_value="true"),
        DeclareLaunchArgument("lb_button", default_value="4"),
        DeclareLaunchArgument("start_button", default_value="7"),

        # Esma (WP1): hiz sinirlayici, /drive_raw -> /drive
        node("control/speed_limiter_node.py", "max_speed"),

        # Meryem Nur (WP4): karar dugumu, -> /drive_raw, /autotrack/state, /autotrack/reasons
        node("decision/decision_node.py", "require_obstacle", "lb_button", "start_button"),

        # Meryem Nur (WP7, FR-26): telemetri, -> ~/autotrack_logs/run_*.csv
        node("telemetry/telemetry_node.py", "lb_button"),

        # Sevval (WP2): serit dugumu -> /lane_error
        #   Kod GitHub'a gelince bu satir acilacak:
        # node("perception/serit_algilama.py"),

        # Sevval (WP5): engel dugumu -> /autotrack/obstacle
        # node("perception/obstacle_node.py"),

        # Meryem Betul (WP3): taniyici -> /autotrack/detections
        # node("perception/detector_node.py"),
    ])
