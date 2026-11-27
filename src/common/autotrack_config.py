"""
AutoTrack AI - Ayar dosyasini okuma (NFR-06)
Sorumlu: Meryem Nur Kocak

Her dugum ayarlari buradan okur:
    from autotrack_config import load_config
    cfg = load_config()
    cfg["pid"]["Kp"]

Varsayilan dosya: <proje>/configs/autotrack.yaml
Baska bir dosya denemek icin: AUTOTRACK_CONFIG=/yol/deneme.yaml python3 ...
"""

import os

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DEFAULT_PATH = os.path.join(ROOT, "configs", "autotrack.yaml")


def load_config(path=None) -> dict:
    path = path or os.environ.get("AUTOTRACK_CONFIG") or DEFAULT_PATH
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    # Bos birakilan bolumler sozluk olsun
    for key in ("topics", "pid", "speed_limiter", "joystick", "decision",
                "decision_core", "telemetry", "lane", "obstacle", "detector",
                "driver_station", "lane_offset", "bozuk_yol_gecisi"):
        if cfg.get(key) is None:
            cfg[key] = {}
    return cfg


def project_path(relative: str) -> str:
    """Ayar dosyasindaki goreli yolu (ornek models/best.engine) tam yola cevirir."""
    return os.path.join(ROOT, os.path.expanduser(relative))
