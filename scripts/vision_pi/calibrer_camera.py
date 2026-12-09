#!/usr/bin/env python3
"""Lanceur de la calibration hors ROS : python3 scripts/vision_pi/calibrer_camera.py capturer ...
Le code est dans src/droneload_mission/droneload_mission/calibration_camera.py (un seul exemplaire)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "src" / "droneload_mission"))
from droneload_mission.calibration_camera import *  # noqa: E402,F401,F403
from droneload_mission.calibration_camera import main  # noqa: E402

if __name__ == "__main__":
    main()
