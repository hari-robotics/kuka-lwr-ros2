"""
Records the landmark position for the probe calibration (us_image_frame_calibration / _validation): the
tooltip of /cartesian_position/pose/tooltip (lwr_controllers/PoseRPYStamped, base frame, [m]) averaged over --samples
messages, in mm, written to config/calib_manual.yaml of this package as landmark_position (x, y, z, 2 decimals) under a comment with
today's date. Only that block is rewritten: the rest of the file (comments included) is kept; the block is appended if
missing. The old and new values are printed.

Run (ROS sourced, cartesian_position_node running with the tooltip of the pointer, its tip on the landmark):
    ros2 run ultrasound_calibration record_landmark
    ros2 run ultrasound_calibration record_landmark --samples 20
"""
import argparse
import re
import time
from datetime import date
from pathlib import Path

import numpy as np
import rclpy
import yaml
from lwr_controllers.msg import PoseRPYStamped
from rclpy.node import Node

from ultrasound_calibration.probe_calibration import CALIB_MANUAL

TOOLTIP_TOPIC = "/cartesian_position/pose/tooltip"
MAX_SPREAD_MM = 0.5  # largest std of the samples on an axis before warning that the robot moved

# landmark_position: and its indented x, y, z lines, with the date comment right above it if any
BLOCK = re.compile(r"(?:^# \d{4}-\d{2}-\d{2}[ \t]*\n)?^landmark_position:[ \t]*\n(?:^[ \t]+[xyz]:[^\n]*(?:\n|$))*",
                   re.MULTILINE)


def collect(topic: str, samples: int, timeout: float) -> np.ndarray:
    """
    samples tooltip positions [samples, 3] in m
    """
    rclpy.init()
    node = Node("record_landmark")
    positions: list[tuple[float, float, float]] = []

    def on_pose(msg: PoseRPYStamped) -> None:
        if len(positions) < samples:
            p = msg.pose.position
            positions.append((p.x, p.y, p.z))

    node.create_subscription(PoseRPYStamped, topic, on_pose, 10)
    try:
        end = time.monotonic() + timeout
        while len(positions) < samples and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if len(positions) < samples:
        raise SystemExit(f"{len(positions)} of {samples} messages on {topic} within {timeout:.0f} s: is "
                         f"cartesian_position_node running?")
    return np.array(positions)


def block_text(landmark_mm: np.ndarray) -> str:
    x, y, z = (float(v) for v in landmark_mm)
    return (f"# {date.today().isoformat()}\n"
            f"landmark_position:\n"
            f"  x: {x:.2f}\n"
            f"  y: {y:.2f}\n"
            f"  z: {z:.2f}\n")


def write_landmark(path: Path, landmark_mm: np.ndarray) -> dict[str, float] | None:
    """
    Writes landmark_position [mm] into path; returns the previous one (None if there was none)
    """
    text = path.read_text() if path.exists() else ""
    previous = (yaml.safe_load(text) or {}).get("landmark_position") if text else None
    new_block = block_text(landmark_mm)
    if BLOCK.search(text):
        text = BLOCK.sub(lambda _: new_block, text, count=1)
    else:
        text = (text.rstrip("\n") + "\n\n" if text else "") + \
            "# Position of the landmark in the robot base frame, unit: mm\n" + new_block
    path.write_text(text)
    written = yaml.safe_load(path.read_text())["landmark_position"]  # check: the file still parses, same values
    if not np.allclose([written["x"], written["y"], written["z"]], np.round(landmark_mm, 2)):
        raise RuntimeError(f"{path}: landmark_position reads back as {written}")
    return previous


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--samples", type=int, default=10, help="messages averaged (default 10)")
    parser.add_argument("--topic", default=TOOLTIP_TOPIC)
    parser.add_argument("--timeout", type=float, default=5.0, help="[s] to receive the messages")
    parser.add_argument("--output", type=Path, default=CALIB_MANUAL)
    args = parser.parse_args()
    if args.samples < 1:
        raise SystemExit("--samples must be >= 1")

    positions_mm = collect(args.topic, args.samples, args.timeout) * 1000.0
    landmark = positions_mm.mean(axis=0)
    spread = positions_mm.std(axis=0)
    print(f"{args.samples} samples on {args.topic} [mm]: mean x {landmark[0]:.2f}, y {landmark[1]:.2f}, "
          f"z {landmark[2]:.2f}; std {spread[0]:.3f}, {spread[1]:.3f}, {spread[2]:.3f}")
    if spread.max() > MAX_SPREAD_MM:
        print(f"Warning: std above {MAX_SPREAD_MM} mm, the robot moved during the samples: record again")

    previous = write_landmark(args.output, landmark)
    if previous is not None:
        print(f"Previous landmark_position [mm]: x {previous['x']}, y {previous['y']}, z {previous['z']}")
    print(f"Saved landmark_position to {args.output}")


if __name__ == "__main__":
    main()
