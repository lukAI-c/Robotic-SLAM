#!/usr/bin/env python3
"""Construct blindwave_slope by tilting world gravity by a constant uphill pitch angle.

Default: 4.0-degree uphill ramp (climbs ~7.3 m over the 105 m corridor).
Because FAST-LIO2 initializes camera_init aligned with the robot's initial body frame,
the trajectory in camera_init remains identical to gt.tum while gravity in camera_init
is tilted by R0^T * g_w; this script adds the exact body-frame specific-force delta
df_b = R_wb^T * (g_w - R0^T * g_w) to /imu/data.
"""

import argparse
import math
import os
import shutil

import numpy as np
import rosbag


def quat_to_R(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def build_slope_bag(
    src_dir: str, dst_dir: str, angle_deg: float = 4.0, g_norm: float = 9.801
) -> None:
    os.makedirs(dst_dir, exist_ok=True)

    theta = math.radians(angle_deg)
    c, s = math.cos(theta), math.sin(theta)
    # R0 = Ry(-theta): maps +X -> (cos t, 0, +sin t), +Z -> (-sin t, 0, cos t)
    R0 = np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])
    g_w = np.array([0.0, 0.0, -g_norm])
    dg_w = g_w - R0.T @ g_w  # world-frame specific-force delta

    gt = np.loadtxt(os.path.join(src_dir, "gt.tum"))
    gt_t = gt[:, 0]
    gt_q = gt[:, 4:8]  # qx, qy, qz, qw

    for fname in ("gt.tum", "complete"):
        src_f = os.path.join(src_dir, fname)
        if os.path.exists(src_f):
            shutil.copy2(src_f, os.path.join(dst_dir, fname))

    in_path = os.path.join(src_dir, "data.bag")
    out_path = os.path.join(dst_dir, "data.bag")
    with rosbag.Bag(in_path, "r") as inbag, rosbag.Bag(out_path, "w") as outbag:
        for topic, msg, t in inbag.read_messages():
            if topic == "/imu/data":
                ts = msg.header.stamp.to_sec()
                idx = int(np.clip(np.searchsorted(gt_t, ts), 0, len(gt_t) - 1))
                R_wb = quat_to_R(gt_q[idx])
                df_b = R_wb.T @ dg_w
                msg.linear_acceleration.x += float(df_b[0])
                msg.linear_acceleration.y += float(df_b[1])
                msg.linear_acceleration.z += float(df_b[2])
            outbag.write(topic, msg, t)

    print(
        f"Created {dst_dir} ({angle_deg:.1f}-deg uphill ramp, g={g_norm}) from {src_dir}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--src-dir",
        default="/workspace/u/bags/blindwave",
        help="Source bag directory containing data.bag and gt.tum",
    )
    parser.add_argument(
        "--dst-dir",
        default="/workspace/u/bags/blindwave_slope",
        help="Output bag directory",
    )
    parser.add_argument(
        "--angle-deg",
        type=float,
        default=4.0,
        help="Constant uphill slope angle in degrees (default: 4.0)",
    )
    parser.add_argument(
        "--g-norm",
        type=float,
        default=9.801,
        help="Gravity magnitude in m/s^2 (default: 9.801)",
    )
    args = parser.parse_args()
    build_slope_bag(args.src_dir, args.dst_dir, args.angle_deg, args.g_norm)


if __name__ == "__main__":
    main()
