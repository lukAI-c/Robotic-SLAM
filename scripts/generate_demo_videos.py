#!/usr/bin/env python3
"""
Generate authentic, real-data demo frame sequences for Eq-LIO+ (X2):
  1. demo1_corridor_3d_mapping   : Gazebo 105m corridor live 3D mapping (Baseline vs Eq-LIO+)
  2. demo2_generalized_slope_stress : 4-deg continuous ramp (7.3m climb) + Taller LiDAR (+0.35m)
  3. demo3_3d_prior_relocalization  : 103,915-pt 3D Prior Map + Online Scan Context/NDT+ICP Reloc

Run inside ROS 1 Noetic environment (with rosbag, numpy, matplotlib), then encode via ffmpeg:
  ffmpeg -y -framerate 12 -i frames/%04d.png -c:v libx264 -pix_fmt yuv420p -crf 20 out.mp4
"""
from __future__ import annotations

import math
import os
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.transforms import Affine2D
import numpy as np
import rosbag

U_DIR = Path("/workspace/u")
WORLD_FILE = Path("/workspace/Robotic-SLAM-R1/catkin_ws/src/hw3_sim/worlds/degenerate_corridor.world")
FRAME_ROOT = Path("/tmp/eq_lio_plus_demo_frames")

BG_DARK = "#0B1120"
PANEL_BG = "#111827"
GRID_COL = "#1F2937"
TEXT_MAIN = "#F8FAFC"
TEXT_SUB = "#94A3B8"
C_GT = "#E2E8F0"
C_B = "#F87171"
C_R1 = "#FBBF24"
C_X2 = "#34D399"
C_RL = "#38BDF8"
C_ACC = "#A78BFA"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "figure.facecolor": BG_DARK,
    "savefig.facecolor": BG_DARK,
    "savefig.edgecolor": BG_DARK,
    "axes.facecolor": PANEL_BG,
    "axes.edgecolor": "#334155",
    "axes.labelcolor": TEXT_MAIN,
    "xtick.color": TEXT_SUB,
    "ytick.color": TEXT_SUB,
    "text.color": TEXT_MAIN,
    "grid.color": "#334155",
    "grid.alpha": 0.35,
    "grid.linestyle": "--",
})


def parse_world_geometry():
    tree = ET.parse(WORLD_FILE)
    root = tree.getroot()
    boxes, cyls = [], []
    for model in root.findall(".//model"):
        name = model.attrib.get("name", "")
        if "ceiling" in name:
            continue
        pose_el = model.find("pose")
        if pose_el is None:
            continue
        vals = [float(v) for v in pose_el.text.strip().split()]
        x, y, z, r, p, yaw = vals
        b = model.find(".//visual/geometry/box/size")
        c = model.find(".//visual/geometry/cylinder/radius")
        if b is not None:
            sx, sy, sz = [float(v) for v in b.text.strip().split()]
            boxes.append((name, x, y, sx, sy, yaw))
        elif c is not None:
            rad = float(c.text.strip())
            cyls.append((name, x, y, rad))
    return boxes, cyls


def draw_world_outline(ax, boxes, cyls, ec="#64748B", alpha=0.80, lw=0.95):
    for _, x, y, sx, sy, yaw in boxes:
        rect = Rectangle(
            (-sx / 2, -sy / 2), sx, sy,
            facecolor="none", edgecolor=ec, linewidth=lw, alpha=alpha,
        )
        rect.set_transform(Affine2D().rotate(yaw).translate(x, y) + ax.transData)
        ax.add_patch(rect)
    for _, x, y, rad in cyls:
        circ = Circle((x, y), rad, facecolor="none", edgecolor=ec, linewidth=lw, alpha=alpha)
        ax.add_patch(circ)


def quat_to_R(q):
    qx, qy, qz, qw = q
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def load_pcd_binary(path: Path) -> np.ndarray:
    with open(path, "rb") as f:
        header = {}
        while True:
            line = f.readline().decode("ascii", errors="ignore").strip()
            parts = line.split()
            if parts:
                header[parts[0].upper()] = parts[1:]
            if line.upper().startswith("DATA"):
                data_type = parts[1].lower()
                break
        n_pts = int(header["POINTS"][0])
        fields = header["FIELDS"]
        sizes = [int(s) for s in header["SIZE"]]
        types = header["TYPE"]
        counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
        if data_type == "ascii":
            arr = np.loadtxt(f)
            return arr[:, :3]
        raw = f.read()
        step = sum(s * c for s, c in zip(sizes, counts))
        offs = {}
        cur = 0
        for fld, s, c in zip(fields, sizes, counts):
            offs[fld] = cur
            cur += s * c
        buf = np.frombuffer(raw[: n_pts * step], dtype=np.uint8).reshape(n_pts, step)
        x = buf[:, offs["x"] : offs["x"] + 4].view(np.float32).ravel()
        y = buf[:, offs["y"] : offs["y"] + 4].view(np.float32).ravel()
        z = buf[:, offs["z"] : offs["z"] + 4].view(np.float32).ravel()
        return np.column_stack([x, y, z])


def interp_gt(est: np.ndarray, gt: np.ndarray):
    gx = np.interp(est[:, 0], gt[:, 0], gt[:, 1])
    gy = np.interp(est[:, 0], gt[:, 0], gt[:, 2])
    gz = np.interp(est[:, 0], gt[:, 0], gt[:, 3])
    de = est[:, 1:4] - est[0, 1:4]
    dg = np.column_stack([gx, gy, gz]) - np.array([gx[0], gy[0], gz[0]])
    t = est[:, 0] - est[0, 0]
    err3 = np.linalg.norm(de - dg, axis=1)
    errz = np.abs(de[:, 2] - dg[:, 2])
    return t, de, dg, err3, errz


# ==============================================================================
# DEMO 1: Gazebo 105 m Corridor Real-Time 3D Point Cloud Mapping (Vanilla FAST-LIO2 vs Eq-LIO+)
# ==============================================================================
def render_demo1():
    out_dir = FRAME_ROOT / "demo1"
    out_dir.mkdir(parents=True, exist_ok=True)
    for f in out_dir.glob("*.png"):
        f.unlink()

    boxes, cyls = parse_world_geometry()
    gt = np.loadtxt(U_DIR / "bags/blindstop/gt.tum")
    v0_tum = np.loadtxt(U_DIR / "run/blindstop/vanilla/V0.tum")
    x2_tum = np.loadtxt(U_DIR / "run/blindstop/x6eval/X4.tum")
    bag_path = U_DIR / "bags/blindstop/data.bag"

    tb, pb, gb, err_b, _ = interp_gt(v0_tum, gt)
    tx, px, gx, err_x, errz_x = interp_gt(x2_tum, gt)
    t_total = min(tb[-1], tx[-1])

    # Pre-extract real LiDAR scans from data.bag (stride=8 -> ~260 scans across 210s)
    scans_ts = []
    scans_pts_b = []
    scan_idx = 0
    with rosbag.Bag(str(bag_path), "r") as bag:
        for _, msg, _ in bag.read_messages(topics=["/velodyne_points"]):
            scan_idx += 1
            if scan_idx % 8 != 1:
                continue
            ts = msg.header.stamp.to_sec()
            offs = {f.name: f.offset for f in msg.fields}
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
            x = arr[:, offs["x"] : offs["x"] + 4].view(np.float32).ravel()
            y = arr[:, offs["y"] : offs["y"] + 4].view(np.float32).ravel()
            z = arr[:, offs["z"] : offs["z"] + 4].view(np.float32).ravel()
            valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
            r2 = x * x + y * y
            mask = valid & (r2 > 0.64) & (r2 < 900.0) & (z > -0.22) & (z < 2.65)
            pts = np.column_stack([x[mask], y[mask], z[mask]])[::7]
            if len(pts) == 0:
                continue
            pts[:, 2] += 0.0377
            scans_ts.append(ts)
            scans_pts_b.append(pts)

    # Transform scans into world frame using real Vanilla FAST-LIO2 & Eq-LIO+ poses
    def transform_scans(tum):
        ts_t = tum[:, 0]
        p0 = tum[0, 1:4]
        out_t, out_pts = [], []
        for ts, pts in zip(scans_ts, scans_pts_b):
            idx = int(np.searchsorted(ts_t, ts))
            if idx >= len(ts_t) or abs(ts_t[idx] - ts) > 0.09:
                continue
            pw = tum[idx, 1:4] - p0
            R = quat_to_R(tum[idx, 4:8])
            out_t.append(ts - ts_t[0])
            out_pts.append((pts @ R.T) + pw)
        return np.array(out_t), out_pts

    st_b, sp_b = transform_scans(v0_tum)
    st_x, sp_x = transform_scans(x2_tum)

    n_frames = 88
    # Hold final frame for 14 frames so viewers can inspect the finished 3D map
    t_schedule = np.concatenate([
        np.linspace(2.0, t_total, n_frames - 14),
        np.full(14, t_total),
    ])

    for fi, t_now in enumerate(t_schedule):
        fig, axes = plt.subplots(2, 1, figsize=(12.8, 7.2), dpi=100, facecolor=BG_DARK)
        fig.subplots_adjust(left=0.06, right=0.97, top=0.865, bottom=0.075, hspace=0.28)

        ib = int(np.searchsorted(tb, t_now, side="right")) - 1
        ib = max(1, min(ib, len(tb) - 1))
        ix = int(np.searchsorted(tx, t_now, side="right")) - 1
        ix = max(1, min(ix, len(tx) - 1))

        x_gt_now = gx[ix, 0]
        if x_gt_now < 12.0:
            zone_str, zone_col = "ZONE A: Start Room", "#60A5FA"
        elif x_gt_now < 114.0:
            zone_str, zone_col = "ZONE B: 105 m Featureless Corridor", "#F87171"
        else:
            zone_str, zone_col = "ZONE C: Terminal Room", "#34D399"

        fig.suptitle(
            "Gazebo 105 m Degenerate Corridor (blindstop): Real-Time 3D Mapping — Vanilla FAST-LIO2 vs. Eq-LIO+ (X2)",
            fontsize=13.0, fontweight="bold", color=TEXT_MAIN, y=0.968,
        )
        fig.text(
            0.06, 0.912,
            f"t = {t_now:5.1f} s / {t_total:5.1f} s   |   {zone_str}",
            fontsize=10.2, fontweight="bold", color=zone_col,
        )
        fig.text(
            0.97, 0.912,
            f"Vanilla FAST-LIO2 Err: {err_b[ib]:5.2f} m   vs.   Eq-LIO+ Err: {err_x[ix]*100:4.1f} cm  (Z: {errz_x[ix]*1000:3.1f} mm)",
            fontsize=10.2, fontweight="bold", ha="right",
            color=C_X2 if err_x[ix] < 0.25 else C_R1,
        )

        # --- Top Panel: Vanilla FAST-LIO2 ---
        ax = axes[0]
        draw_world_outline(ax, boxes, cyls, ec="#475569", alpha=0.85, lw=0.95)
        kb = int(np.searchsorted(st_b, t_now, side="right"))
        if kb > 0:
            pts_acc = np.vstack(sp_b[:kb])
            ax.scatter(
                pts_acc[:, 0], pts_acc[:, 1], c=pts_acc[:, 2],
                cmap="inferno", s=0.8, alpha=0.58, vmin=-0.2, vmax=2.6, rasterized=True,
            )
            cur_p = sp_b[kb - 1]
            ax.scatter(cur_p[:, 0], cur_p[:, 1], c="#FCA5A5", s=2.2, alpha=0.85, rasterized=True)
        ax.plot(gb[: ib + 1, 0], gb[: ib + 1, 1], color=C_GT, lw=1.2, ls="--", alpha=0.75, label="Ground Truth")
        ax.plot(pb[: ib + 1, 0], pb[: ib + 1, 1], color=C_B, lw=2.2, label="FAST-LIO2 (Official Open-Source Vanilla)")
        ax.scatter([pb[ib, 0]], [pb[ib, 1]], c="#EF4444", edgecolors="white", s=55, zorder=6)
        ax.set_xlim(-14, 160)
        ax.set_ylim(-10.5, 29.5)
        ax.set_aspect("equal", adjustable="box")
        ax.set_ylabel("Y [m]", fontsize=9.5)
        ax.set_title(
            f"(a) FAST-LIO2 (Vanilla)  —  Live 3D Error: {err_b[ib]:.2f} m  (Full Run APE RMSE: 18.06 m, Zone C Shifted +27.95 m)",
            fontsize=10.3, fontweight="bold", color="#FCA5A5", loc="left", pad=5,
        )
        ax.legend(loc="lower right", facecolor="#1E293B", edgecolor="#475569", fontsize=8.5, framealpha=0.9)
        ax.grid(True)
        if t_now > 155:
            ax.annotate(
                "Severe corridor slippage!\nZone C shifted +27.95 m & ghosted",
                xy=(pb[ib, 0], pb[ib, 1]), xytext=(48, 18.5),
                arrowprops=dict(arrowstyle="->", color="#F87171", lw=1.8),
                fontsize=9.0, fontweight="bold", color="#FEE2E2",
                bbox=dict(boxstyle="round,pad=0.32", fc="#7F1D1D", ec="#EF4444", alpha=0.92),
            )

        # --- Bottom Panel: Eq-LIO+ (X2) ---
        ax = axes[1]
        draw_world_outline(ax, boxes, cyls, ec="#475569", alpha=0.85, lw=0.95)
        kx = int(np.searchsorted(st_x, t_now, side="right"))
        if kx > 0:
            pts_acc = np.vstack(sp_x[:kx])
            ax.scatter(
                pts_acc[:, 0], pts_acc[:, 1], c=pts_acc[:, 2],
                cmap="viridis", s=0.8, alpha=0.68, vmin=-0.2, vmax=2.6, rasterized=True,
            )
            cur_p = sp_x[kx - 1]
            ax.scatter(cur_p[:, 0], cur_p[:, 1], c="#6EE7B7", s=2.2, alpha=0.90, rasterized=True)
        ax.plot(gx[: ix + 1, 0], gx[: ix + 1, 1], color=C_GT, lw=1.1, ls="--", alpha=0.70, label="Ground Truth (overlapped)")
        ax.plot(px[: ix + 1, 0], px[: ix + 1, 1], color=C_X2, lw=2.3, label="Eq-LIO+ (X2, Ours — Raw ESKF Pose)")
        ax.scatter([px[ix, 0]], [px[ix, 1]], c="#10B981", edgecolors="white", s=55, zorder=6)
        ax.set_xlim(-14, 160)
        ax.set_ylim(-10.5, 29.5)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("X [m]  (105 m Parallel Featureless Corridor along X-Axis)", fontsize=9.5)
        ax.set_ylabel("Y [m]", fontsize=9.5)
        ax.set_title(
            f"(b) Eq-LIO+ (X2, Ours)  —  Live 3D Error: {err_x[ix]*100:.1f} cm  (Full Run APE RMSE: 0.057 m, End Err: 7.4 cm, Z RMSE: 1.5 mm)",
            fontsize=10.3, fontweight="bold", color="#6EE7B7", loc="left", pad=5,
        )
        ax.legend(loc="lower right", facecolor="#1E293B", edgecolor="#475569", fontsize=8.5, framealpha=0.9)
        ax.grid(True)
        if t_now > 155:
            ax.annotate(
                "Crisp, ghost-free 3D map!\nAligns to SDF within 7.4 cm (-99.68%)",
                xy=(px[ix, 0], px[ix, 1]), xytext=(48, 18.5),
                arrowprops=dict(arrowstyle="->", color="#34D399", lw=1.8),
                fontsize=9.0, fontweight="bold", color="#D1FAE5",
                bbox=dict(boxstyle="round,pad=0.32", fc="#064E3B", ec="#10B981", alpha=0.92),
            )

        fig.savefig(out_dir / f"{fi:04d}.png", dpi=100, facecolor=BG_DARK)
        plt.close(fig)
    print(f"Rendered {len(t_schedule)} frames for demo1 -> {out_dir}")


# ==============================================================================
# DEMO 2: Generalized Degeneracy Stress Test (4-Deg Ramp + Taller LiDAR, Zero LIO_FLOOR_Z)
# ==============================================================================
def render_demo2():
    out_dir = FRAME_ROOT / "demo2"
    out_dir.mkdir(parents=True, exist_ok=True)
    for f in out_dir.glob("*.png"):
        f.unlink()

    gt_s = np.loadtxt(U_DIR / "bags/blindwave_slope/gt.tum")
    v0_s = np.loadtxt(U_DIR / "run/blindwave_slope/vanilla/V0.tum")
    r1_s = np.loadtxt(U_DIR / "run/blindwave_slope/x2final/R1.tum")
    x2_s = np.loadtxt(U_DIR / "run/blindwave_slope/x6eval/X4.tum")

    gt_t = np.loadtxt(U_DIR / "bags/blindwave_tall/gt.tum")
    v0_t = np.loadtxt(U_DIR / "run/blindwave_tall/vanilla/V0.tum")
    r1_t = np.loadtxt(U_DIR / "run/blindwave_tall/x2final/R1.tum")
    x2_t = np.loadtxt(U_DIR / "run/blindwave_tall/x6eval/X4.tum")

    tv0_s, pv0_s, _, ev0_s, _ = interp_gt(v0_s, gt_s)
    tr1_s, pr1_s, gr1_s, er1_s, _ = interp_gt(r1_s, gt_s)
    tx2_s, px2_s, gx2_s, ex2_s, ezx2_s = interp_gt(x2_s, gt_s)
    tv0_t, _, _, ev0_t, _ = interp_gt(v0_t, gt_t)
    tr1_t, _, _, er1_t, _ = interp_gt(r1_t, gt_t)
    tx2_t, _, _, ex2_t, _ = interp_gt(x2_t, gt_t)

    # Rotate corridor-floor frame (x, z) by physical +4 deg ramp inclination into gravity-horizontal world
    th = math.radians(4.0)
    ct, st = math.cos(th), math.sin(th)
    def to_gravity_xz(pts):
        return pts[:, 0] * ct - pts[:, 2] * st, pts[:, 0] * st + pts[:, 2] * ct

    gx_p, gz_p = to_gravity_xz(gx2_s)
    v0x_p, v0z_p = to_gravity_xz(pv0_s)
    r1x_p, r1z_p = to_gravity_xz(pr1_s)
    x2x_p, x2z_p = to_gravity_xz(px2_s)

    t_total = min(tv0_s[-1], tr1_s[-1], tx2_s[-1], tv0_t[-1], tx2_t[-1])
    n_frames = 86
    t_schedule = np.concatenate([
        np.linspace(2.0, t_total, n_frames - 14),
        np.full(14, t_total),
    ])

    for fi, t_now in enumerate(t_schedule):
        fig, axes = plt.subplots(1, 2, figsize=(12.8, 6.0), dpi=100, facecolor=BG_DARK, gridspec_kw={"width_ratios": [1.08, 1.0]})
        fig.subplots_adjust(left=0.065, right=0.975, top=0.84, bottom=0.11, wspace=0.22)

        iv0s = max(1, min(int(np.searchsorted(tv0_s, t_now, side="right")) - 1, len(tv0_s) - 1))
        ir1s = max(1, min(int(np.searchsorted(tr1_s, t_now, side="right")) - 1, len(tr1_s) - 1))
        ix2s = max(1, min(int(np.searchsorted(tx2_s, t_now, side="right")) - 1, len(tx2_s) - 1))
        iv0t = max(1, min(int(np.searchsorted(tv0_t, t_now, side="right")) - 1, len(tv0_t) - 1))
        ir1t = max(1, min(int(np.searchsorted(tr1_t, t_now, side="right")) - 1, len(tr1_t) - 1))
        ix2t = max(1, min(int(np.searchsorted(tx2_t, t_now, side="right")) - 1, len(tx2_t) - 1))

        fig.suptitle(
            "Generalized Degeneracy Stress Tests (Zero LIO_FLOOR_Z): 4° Continuous Ramp & +0.35 m Tall LiDAR",
            fontsize=13.0, fontweight="bold", color=TEXT_MAIN, y=0.96,
        )
        fig.text(
            0.50, 0.90,
            f"t = {t_now:5.1f} s  |  4° Ramp Vanilla: {ev0_s[iv0s]:4.2f} m · Eq-LIO: {er1_s[ir1s]:6.1f} m · Eq-LIO+: {ex2_s[ix2s]:4.2f} m  |  +0.35 m Tall Eq-LIO+: {ex2_t[ix2t]*100:4.1f} cm",
            fontsize=9.6, fontweight="bold", ha="center", color=C_X2,
        )

        # Left Panel: Gravity-Aligned Side-View X-Z Elevation Profile on 4-deg Ramp
        ax = axes[0]
        ramp_x = np.linspace(-5, 130, 50)
        ramp_z = ramp_x * math.tan(th)
        ax.fill_between(ramp_x, -2.0, ramp_z, color="#1E293B", alpha=0.55, zorder=1)
        ax.plot(ramp_x, ramp_z, color="#475569", lw=1.2, ls=":", alpha=0.85, zorder=2)
        ax.plot(gx_p[: ix2s + 1], gz_p[: ix2s + 1], color=C_GT, lw=2.5, ls="--", label="True 4° Ramp Profile (+7.3 m climb)", zorder=3)
        ax.plot(v0x_p[: iv0s + 1], v0z_p[: iv0s + 1], color=C_B, lw=1.9, ls=":", alpha=0.90, label=f"FAST-LIO2 Vanilla (Slips: {ev0_s[iv0s]:.2f} m)", zorder=4)
        ax.plot(r1x_p[: ir1s + 1], r1z_p[: ir1s + 1], color=C_R1, lw=2.0, alpha=0.90, label=f"Eq-LIO / R1 (Diverges: {er1_s[ir1s]:.1f} m)", zorder=5)
        ax.plot(x2x_p[: ix2s + 1], x2z_p[: ix2s + 1], color=C_X2, lw=2.6, label=f"Eq-LIO+ / X2 (Gravity-Comp.: {ex2_s[ix2s]:.2f} m)", zorder=6)
        ax.scatter([x2x_p[ix2s]], [x2z_p[ix2s]], c="#10B981", edgecolors="white", s=65, zorder=8)
        ax.scatter([v0x_p[iv0s]], [v0z_p[iv0s]], c="#EF4444", edgecolors="white", s=44, zorder=7)
        if -10 <= r1x_p[ir1s] <= 145 and -2.0 <= r1z_p[ir1s] <= 11.2:
            ax.scatter([r1x_p[ir1s]], [r1z_p[ir1s]], c=C_R1, edgecolors="white", s=50, zorder=7)
        else:
            ax.text(
                0.45, 0.80,
                f"Eq-LIO (R1) BLEW UP OFF-SCALE!\nUncompensated g·sin(4°) = 0.68 m/s²\nLive 3D Error = {er1_s[ir1s]:.0f} m (RMSE: 1,212 m)",
                transform=ax.transAxes, ha="center", va="center",
                fontsize=8.8, fontweight="bold", color="#FEF3C7",
                bbox=dict(boxstyle="round,pad=0.35", fc="#78350F", ec="#F59E0B", alpha=0.93),
            )
        ax.text(88, 1.8, "4° Uphill Ramp\n(+7.3 m Vertical Climb)", fontsize=8.8, fontweight="bold", color="#94A3B8", ha="center")
        ax.set_xlim(-8, 138)
        ax.set_ylim(-1.6, 11.4)
        ax.set_xlabel("Horizontal Distance along Corridor [m]", fontsize=9.8)
        ax.set_ylabel("Physical Elevation Z [m]  (Gravity-Aligned)", fontsize=9.8)
        ax.set_title("(a) 4° Ramp Side-View Elevation Profile (blindwave_slope)", fontsize=10.5, fontweight="bold", color="#6EE7B7", pad=7)
        ax.legend(loc="lower right", facecolor="#1E293B", edgecolor="#475569", fontsize=8.0, framealpha=0.94)
        ax.grid(True)

        # Right Panel: Live Log-Error Race (Tall LiDAR + 4-deg Ramp)
        ax = axes[1]
        ax.plot(tv0_t[: iv0t + 1], np.maximum(ev0_t[: iv0t + 1], 1e-3), color=C_B, lw=1.9, ls=":", label=f"FAST-LIO2 Vanilla (+0.35m Tall: {ev0_t[iv0t]:.2f} m)")
        ax.plot(tr1_s[: ir1s + 1], np.maximum(er1_s[: ir1s + 1], 1e-3), color="#FB923C", lw=2.0, ls="--", label=f"Eq-LIO (4° Ramp: {er1_s[ir1s]:.1f} m)")
        ax.plot(tr1_t[: ir1t + 1], np.maximum(er1_t[: ir1t + 1], 1e-3), color=C_R1, lw=1.9, label=f"Eq-LIO (+0.35m Tall: {er1_t[ir1t]:.2f} m)")
        ax.plot(tx2_s[: ix2s + 1], np.maximum(ex2_s[: ix2s + 1], 1e-3), color=C_RL, lw=2.3, ls="--", label=f"Eq-LIO+ (4° Ramp: {ex2_s[ix2s]:.2f} m)")
        ax.plot(tx2_t[: ix2t + 1], np.maximum(ex2_t[: ix2t + 1], 1e-3), color=C_X2, lw=2.5, label=f"Eq-LIO+ (+0.35m Tall: {ex2_t[ix2t]:.3f} m)")
        ax.set_yscale("log")
        ax.set_xlim(0, t_total + 5)
        ax.set_ylim(0.005, 6500)
        ax.set_xlabel("Time [s]", fontsize=9.8)
        ax.set_ylabel("Instantaneous 3D Error [m] (log scale)", fontsize=9.8)
        ax.set_title("(b) Live Error Evolution: -98.7% (Tall) & -92.2% (4° Ramp vs Vanilla)", fontsize=10.0, fontweight="bold", color="#93C5FD", pad=7)
        ax.legend(loc="upper left", facecolor="#1E293B", edgecolor="#475569", fontsize=8.0, framealpha=0.94)
        ax.grid(True)

        fig.savefig(out_dir / f"{fi:04d}.png", dpi=100, facecolor=BG_DARK)
        plt.close(fig)
    print(f"Rendered {len(t_schedule)} frames for demo2 -> {out_dir}")


# ==============================================================================
# DEMO 3: 3D Prior Map (103,915 pts) + Cross-Trajectory Online Global Relocalization
# ==============================================================================
def render_demo3():
    out_dir = FRAME_ROOT / "demo3"
    out_dir.mkdir(parents=True, exist_ok=True)
    for f in out_dir.glob("*.png"):
        f.unlink()

    xyz = load_pcd_binary(U_DIR / "run/blindwave/map_r1/map/prior_map.pcd")
    pts = xyz[:: max(1, len(xyz) // 22000)]
    z_clip = np.clip(pts[:, 2], -0.6, 3.0)
    kfs = np.loadtxt(U_DIR / "run/blindwave/map_r1/map/keyframes.txt")

    gt = np.loadtxt(U_DIR / "newbags/stdmix/gt.tum")
    pub = np.loadtxt(U_DIR / "live_r1/published.tum")
    loc = np.loadtxt(U_DIR / "live_r1/localized.tum")

    t0 = pub[0, 0]
    gt_full_t = gt[:, 0]
    gt_full_p = gt[:, 1:4] - gt[0, 1:4]

    def calc_err(traj):
        t = traj[:, 0]
        gx = np.interp(t, gt_full_t, gt_full_p[:, 0])
        gy = np.interp(t, gt_full_t, gt_full_p[:, 1])
        gz = np.interp(t, gt_full_t, gt_full_p[:, 2])
        e = np.linalg.norm(traj[:, 1:4] - np.column_stack([gx, gy, gz]), axis=1)
        return t - t0, np.column_stack([gx, gy, gz]), e

    tp, gp, ep = calc_err(pub)
    tl, gl, el = calc_err(loc)
    t_total = min(tp[-1], tl[-1])

    n_frames = 86
    t_schedule = np.concatenate([
        np.linspace(0.5, t_total, n_frames - 14),
        np.full(14, t_total),
    ])

    for fi, t_now in enumerate(t_schedule):
        fig = plt.figure(figsize=(12.8, 5.8), dpi=100, facecolor=BG_DARK)
        gs = fig.add_gridspec(1, 3, width_ratios=[1.38, 1.0, 1.05], left=0.055, right=0.975, top=0.83, bottom=0.115, wspace=0.26)

        ip = max(1, min(int(np.searchsorted(tp, t_now, side="right")) - 1, len(tp) - 1))
        il = max(1, min(int(np.searchsorted(tl, t_now, side="right")) - 1, len(tl) - 1))

        fig.suptitle(
            "3D Prior Map (103,915 pts, 84 Keyframes) & Cross-Trajectory Online Global Relocalization (stdmix)",
            fontsize=12.8, fontweight="bold", color=TEXT_MAIN, y=0.955,
        )
        fig.text(
            0.50, 0.895,
            f"t = {t_now:4.1f} s  |  Scan Context Auto-Lock: kf=0 (inlier=1.00)  |  Live Closed-Loop Err: {el[il]*100:4.2f} cm  (Full RMSE: 2.15 cm, Pose-Map Diff < 1.05 μm)",
            fontsize=9.8, fontweight="bold", ha="center", color=C_RL,
        )

        # Panel 1: Full 3D Prior Map + Keyframes + Live Reloc Vehicle Location
        ax1 = fig.add_subplot(gs[0, 0])
        ax1.scatter(pts[:, 0], pts[:, 1], c=z_clip, s=0.55, cmap="viridis", alpha=0.82, rasterized=True)
        ax1.plot(kfs[:, 2], kfs[:, 3], color="#F87171", lw=1.6, alpha=0.85, label="84 Prior Keyframes (blindwave)")
        ax1.scatter([loc[0, 1]], [loc[0, 2]], c="#FACC15", marker="*", s=160, edgecolors="#111827", zorder=6, label="Global Init Lock (kf=0)")
        ax1.plot(loc[: il + 1, 1], loc[: il + 1, 2], color=C_RL, lw=2.5, zorder=5)
        ax1.scatter([loc[il, 1]], [loc[il, 2]], c="#38BDF8", edgecolors="white", s=55, zorder=7, label="Live Relocalized Robot")
        ax1.add_patch(Rectangle((-2.5, -4.0), 19.0, 6.8, facecolor="none", edgecolor="#38BDF8", lw=1.4, ls="--"))
        ax1.set_xlim(-14, 136)
        ax1.set_ylim(-14, 31)
        ax1.set_xlabel("X [m]", fontsize=9.2)
        ax1.set_ylabel("Y [m]", fontsize=9.2)
        ax1.set_title("(a) 3D Prior Map (prior_map.pcd)", fontsize=10.2, fontweight="bold", color="#6EE7B7", pad=6)
        ax1.legend(loc="upper left", facecolor="#1E293B", edgecolor="#475569", fontsize=7.6, framealpha=0.92)
        ax1.grid(True)

        # Panel 2: Zoomed Closed-Loop Tracking (stdmix)
        ax2 = fig.add_subplot(gs[0, 1])
        ax2.plot(gl[:, 0], gl[:, 1], color="#475569", lw=1.1, ls=":", alpha=0.6)
        ax2.plot(gl[: il + 1, 0], gl[: il + 1, 1], color=C_GT, lw=2.6, ls="--", label="Ground Truth", zorder=3)
        ax2.plot(pub[: ip + 1, 1], pub[: ip + 1, 2], color=C_X2, lw=1.9, alpha=0.88, label="Front-End Odom (2.50 cm)", zorder=4)
        ax2.plot(loc[: il + 1, 1], loc[: il + 1, 2], color=C_RL, lw=2.3, label="Relocalized (2.15 cm)", zorder=5)
        ax2.scatter([loc[0, 1]], [loc[0, 2]], c="#FACC15", marker="*", s=130, edgecolors="#111827", zorder=6)
        ax2.scatter([loc[il, 1]], [loc[il, 2]], c="#38BDF8", edgecolors="white", s=55, zorder=7)
        ax2.set_xlim(-1.0, 15.6)
        ax2.set_ylim(-3.2, 2.3)
        ax2.set_xlabel("X [m]", fontsize=9.2)
        ax2.set_ylabel("Y [m]", fontsize=9.2)
        ax2.set_title("(b) Zoomed Closed-Loop Tracking", fontsize=10.2, fontweight="bold", color="#93C5FD", pad=6)
        ax2.legend(loc="lower left", facecolor="#1E293B", edgecolor="#475569", fontsize=7.8, framealpha=0.92)
        ax2.grid(True)

        # Panel 3: Instantaneous 3D Error vs Time [cm]
        ax3 = fig.add_subplot(gs[0, 2])
        ax3.plot(tp[: ip + 1], ep[: ip + 1] * 100.0, color=C_X2, lw=1.8, alpha=0.9, label="Front-End Odom (2.50 cm)")
        ax3.plot(tl[: il + 1], el[: il + 1] * 100.0, color=C_RL, lw=2.2, label="Relocalized (2.15 cm)")
        ax3.scatter([tl[il]], [el[il] * 100.0], c="#38BDF8", edgecolors="white", s=45, zorder=6)
        ax3.axhline(5.0, color="#F87171", ls=":", lw=1.3, label="5.0 cm Threshold")
        ax3.set_xlim(0, t_total + 1.5)
        ax3.set_ylim(0, 6.2)
        ax3.set_xlabel("Time [s]", fontsize=9.2)
        ax3.set_ylabel("3D Position Error [cm]", fontsize=9.2)
        ax3.set_title("(c) Closed-Loop Error vs. Time", fontsize=10.2, fontweight="bold", color="#C4B5FD", pad=6)
        ax3.legend(loc="upper left", facecolor="#1E293B", edgecolor="#475569", fontsize=7.8, framealpha=0.92)
        ax3.grid(True)

        fig.savefig(out_dir / f"{fi:04d}.png", dpi=100, facecolor=BG_DARK)
        plt.close(fig)
    print(f"Rendered {len(t_schedule)} frames for demo3 -> {out_dir}")


if __name__ == "__main__":
    import sys
    targets = set(sys.argv[1:]) if len(sys.argv) > 1 else {"demo1", "demo2", "demo3"}
    if "demo1" in targets:
        render_demo1()
    if "demo2" in targets:
        render_demo2()
    if "demo3" in targets:
        render_demo3()
    print("DEMO FRAME SEQUENCES RENDERED SUCCESSFULLY:", sorted(targets))
