#!/usr/bin/env python3
"""Construct blindwave_tall_slope by shifting /velodyne_points Z on blindwave_slope.

Combines the +0.35 m LiDAR height shift (dz = -0.35 m in sensor frame) with the
4-degree uphill ramp gravity tilt.
"""

import argparse
import os
import shutil

import numpy as np
import rosbag


def build_tall_slope_bag(src_dir: str, dst_dir: str, dz: float = -0.35) -> None:
    os.makedirs(dst_dir, exist_ok=True)
    in_path = os.path.join(src_dir, "data.bag")
    out_path = os.path.join(dst_dir, "data.bag")

    with rosbag.Bag(in_path, "r") as inbag, rosbag.Bag(out_path, "w") as outbag:
        for topic, msg, t in inbag.read_messages():
            if topic == "/velodyne_points":
                z_off = next(f.offset for f in msg.fields if f.name == "z")
                buf = bytearray(msg.data)
                arr = np.frombuffer(buf, dtype=np.uint8).reshape(-1, msg.point_step)
                arr[:, z_off : z_off + 4].view(np.float32)[:] += np.float32(dz)
                msg.data = bytes(buf)
            outbag.write(topic, msg, t)

    for fname in ("gt.tum", "complete"):
        src_f = os.path.join(src_dir, fname)
        if os.path.exists(src_f):
            shutil.copy2(src_f, os.path.join(dst_dir, fname))

    print(f"Created {dst_dir} (dz={dz:+.2f} m on slope bag) from {src_dir}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--src-dir",
        default="/workspace/u/bags/blindwave_slope",
        help="Source slope bag directory containing data.bag and gt.tum",
    )
    parser.add_argument(
        "--dst-dir",
        default="/workspace/u/bags/blindwave_tall_slope",
        help="Output bag directory",
    )
    parser.add_argument(
        "--dz",
        type=float,
        default=-0.35,
        help="Point cloud Z shift in meters (default: -0.35)",
    )
    args = parser.parse_args()
    build_tall_slope_bag(args.src_dir, args.dst_dir, args.dz)


if __name__ == "__main__":
    main()
