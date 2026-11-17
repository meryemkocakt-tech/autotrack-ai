"""
AutoTrack AI - Hepsini tek komutla baslatma dosyasi (WP7 entegrasyon, NFR-07)
Sorumlu: Meryem Nur Kocak

Once OpenZeka'nin kendi sistemi (kamera, LiDAR, joystick, oncelik secici, VESC)
her zamanki gibi acilir. Sonra proje klasorunde:

    ros2 launch launch/autotrack.launch.py

Butun ayarlar configs/autotrack.yaml'dan okunur (NFR-06).

Komut zinciri: karar dugumu -> /drive_raw -> hiz sinirlayici -> /drive
               -> oncelik secici (joystick onde) -> motor
"""

import os

import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = os.path.join(ROOT, "src")
CONFIG = os.path.join(ROOT, "configs", "autotrack.yaml")


def node(script, ros_params=None):
    """Bir python dosyasini (istenirse ROS parametreleriyle) baslatir."""
    cmd = ["python3", os.path.join(SRC, script)]
    if ros_params:
        cmd.append("--ros-args")
        for name, value in ros_params.items():
            cmd += ["-p", "%s:=%s" % (name, value)]
    return ExecuteProcess(cmd=cmd, output="screen")


def generate_launch_description():
    with open(CONFIG) as f:
        cfg = yaml.safe_load(f)
    max_speed = float(cfg["speed_limiter"]["max_speed"])

    return LaunchDescription([
        # Esma (WP1): hiz sinirlayici, /drive_raw -> /drive
        node("control/speed_limiter_node.py", {"max_speed": max_speed}),

        # Meryem Nur (WP4): karar dugumu -> /drive_raw, /autotrack/state, /autotrack/reasons
        node("decision/decision_node.py"),

        # Meryem Nur (WP7, FR-26): telemetri -> ~/autotrack_logs/run_*.csv
        node("telemetry/telemetry_node.py"),

        # Sevval (WP2): serit -> /lane_error
        node("perception/lane_node.py"),

        # Sevval (WP5): engel -> /autotrack/obstacle
        node("perception/obstacle_node.py"),

        # Meryem Betul (WP3): taniyici -> /autotrack/detections
        node("perception/detector_node.py"),

        # Meryem Nur (WP7): Driver Station koprusu -> laptoptaki uygulama (port 5805)
        # Uygulama bagli degilse hicbir sey degistirmez; joystick eskisi gibi calisir.
        node("bridge/ds_bridge_node.py"),
    ])
