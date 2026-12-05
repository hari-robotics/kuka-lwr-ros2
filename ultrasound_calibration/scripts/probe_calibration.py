"""
Probe calibration T_P_to_E: the probe frame P (origin at the top-left pixel of the ultrasound image) in the
end-effector frame E, T_base_P = T_base_E @ T_P_to_E. Written by us_image_frame_calibration to
config/calibrated_transformation.yaml of this package (translation in mm), read here by probe_interface (the online
conversion: /probe/pose and /probe_impedance_controller/{impedance,pose}/command, used by every other node),
us_image_frame_validation
and, offline, by nearlab/controller utils.dataset.db3tolerobot (ROS sourced; saved in meta/probe_calibration.json of
the dataset).
"""
import re
from pathlib import Path

import numpy as np
import yaml

PACKAGE = "ultrasound_calibration"


def find_config_dir() -> Path:
    """
    config/ of the source package (kuka_ws/src/ultrasound_calibration/config), from the source or the install space
    (no --symlink-install needed): the first ancestor of this file with src/ultrasound_calibration/config, else the
    package next to this module (source space)
    """
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidate = parent / "src" / PACKAGE / "config"
        if candidate.is_dir():
            return candidate
    return here.parents[1] / "config"


# Manual parameters of the calibration (landmark position, written by record_landmark) and its result
CONFIG_DIR = find_config_dir()
CALIB_MANUAL = CONFIG_DIR / "calib_manual.yaml"
# Calibration of the current probe mounting
PROBE_CALIBRATION = CONFIG_DIR / "calibrated_transformation.yaml"
CALIBRATION_KEY = "probe_frame_to_ee_frame"
# Pixel spacing [sx, sy] in mm per pixel of /us_image, estimated with the transformation
PIXEL_SPACING_KEY = "pixel_spacing"
# Header comments of the calibration file kept with the dataset ("# generated_at: ...")
HEADER_FIELDS = ("generated_at", "num_points", "singular_values", "rms_residual")


def load_probe_calibration(path: Path = PROBE_CALIBRATION) -> np.ndarray:
    """
    T_P_to_E [4, 4] float64 from the calibration file, translation [mm] -> [m], rotation made exactly orthonormal
    (nearest rotation, SVD)
    """
    if not path.is_file():
        raise FileNotFoundError(f"No probe calibration {path}: "
                                "run ros2 run ultrasound_calibration us_image_frame_calibration")
    content = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if CALIBRATION_KEY not in content:
        raise KeyError(f"{path} has no {CALIBRATION_KEY}")
    T = np.array(content[CALIBRATION_KEY], dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError(f"{path}: {CALIBRATION_KEY} must be 4x4, got {T.shape}")
    u, _, vt = np.linalg.svd(T[:3, :3])
    T[:3, :3] = u @ np.diag([1.0, 1.0, float(np.linalg.det(u @ vt))]) @ vt
    T[:3, 3] /= 1000.0
    return T


def load_pixel_spacing(path: Path = PROBE_CALIBRATION) -> tuple[float, float]:
    """
    (sx, sy) [mm/pixel] of /us_image from the calibration file: a pixel (u, v) (column, row) is the point
    (sx * u, sy * v, 0) of the probe frame [mm]
    """
    content = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if PIXEL_SPACING_KEY not in content:
        raise KeyError(f"{path} has no {PIXEL_SPACING_KEY}: "
                       "run ros2 run ultrasound_calibration us_image_frame_calibration again")
    sx, sy = (float(v) for v in content[PIXEL_SPACING_KEY])
    return sx, sy


def calibration_header(path: Path = PROBE_CALIBRATION) -> dict[str, str]:
    """
    The HEADER_FIELDS of the comments of the calibration file, as written (missing ones left out)
    """
    header: dict[str, str] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        match = re.fullmatch(r"#\s*(\w+):\s*(.*)", line.strip())
        if match and match.group(1) in HEADER_FIELDS:
            header[match.group(1)] = match.group(2).strip()
    return header
