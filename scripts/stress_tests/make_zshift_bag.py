#!/usr/bin/env python3
"""Construct blindwave_tall by shifting /velodyne_points Z by dz (default -0.35 m).

Simulates mounting the LiDAR 0.35 m higher (floor at z = -0.7477 m instead of -0.3977 m)
without changing LIO_FLOOR_Z. Preserves the exact transformation used in the HW3
generalized degeneracy stress tests.
"""

import argparse
import os
import shutil

import numpy as np
import rosbag


def build_zshift_bag(src_dir: str, dst_dir: str, dz: float = -0.35) -> None:
    os.makedirs(dst_dir, exist_ok=True)
    in_path = os.path.join(src_dir, "data.bag")
    out_path = os.path.join(dst_dir, "data.bag")

    with rosbag.Bag(in_path, "r") as inbag, rosbag.Bag(out_path, "w") as outbag:
        for topic, msg, t in inbag.read_messages():
            if topic == "/velodyne_points":
                z_off = next(f.offset for f in msg.fields if f.name == "z")
                step = msg.point_step
                buf = bytearray(msg.data)
                arr = np.frombuffer(buf, dtype=np.uint8).reshape(-1, step)
                z_view = arr[:, z_off : z_off + 4].view(np.float32)
                z_view += np.float32(dz)
                msg.data = bytes(buf)
            outbag.write(topic, msg, t)

    for fname in ("gt.tum", "complete"):
        src_f = os.path.join(src_dir, fname)
        if os.path.exists(src_f):
            shutil.copy2(src_f, os.path.join(dst_dir, fname))

    print(f"Created {dst_dir} (dz={dz:+.2f} m) from {src_dir}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--src-dir",
        default="/workspace/u/bags/blindwave",
        help="Source bag directory containing data.bag and gt.tum",
    )
    parser.add_argument(
        "--dst-dir",
        default="/workspace/u/bags/blindwave_tall",
        help="Output bag directory",
    )
    parser.add_argument(
        "--dz",
        type=float,
        default=-0.35,
        help="Point cloud Z shift in meters (default: -0.35 for +0.35 m LiDAR mount)",
    )
    args = parser.parse_args()
    build_zshift_bag(args.src_dir, args.dst_dir, args.dz)


if __name__ == "__main__":
    main()
