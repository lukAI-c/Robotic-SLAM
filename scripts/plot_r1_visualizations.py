#!/usr/bin/env python3
"""Generate publication-quality Baseline vs F1 vs U2 vs R1 comparison figures."""
import os, json, csv, glob, math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
from scipy.spatial.transform import Rotation as R

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 11.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 10,
    "legend.fontsize": 8.8,
    "xtick.labelsize": 9,
    "ytick.labelsize": 9,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "grid.linestyle": "--",
    "figure.dpi": 200,
    "savefig.dpi": 200,
    "savefig.bbox": "tight",
})

U_DIR = Path("/workspace/u")
OUT_DIR = Path("/workspace/Robotic-SLAM-R1/results/r1_evaluation/figures")
OUT_DIR.mkdir(parents=True, exist_ok=True)

# Clean color palette (colorblind-friendly)
C_GT = "#1F2937"
C_B  = "#DC2626"   # Red: Baseline
C_F1 = "#D97706"   # Amber: F1
C_U2 = "#2563EB"   # Blue: U2
C_R1 = "#059669"   # Emerald: R1 (Ours Final)
C_RL = "#7C3AED"   # Purple: Relocalized

def load_tum(path):
    return np.loadtxt(path)

def umeyama_se3(src, dst):
    """Align src (N,3) to dst (N,3) via rigid SE(3) (Kabsch)."""
    mu_s = src.mean(0)
    mu_d = dst.mean(0)
    H = (src - mu_s).T @ (dst - mu_d)
    U, S, Vt = np.linalg.svd(H)
    rot = Vt.T @ U.T
    if np.linalg.det(rot) < 0:
        Vt[-1, :] *= -1
        rot = Vt.T @ U.T
    t = mu_d - rot @ mu_s
    return (src @ rot.T) + t

def align_to_gt(tum_path, gt_path):
    v = load_tum(tum_path)
    g = load_tum(gt_path)
    idx = np.searchsorted(v[:, 0], g[:, 0])
    ok = (idx < len(v)) & (np.abs(v[np.minimum(idx, len(v)-1), 0] - g[:, 0]) < 2e-2)
    idx = idx[ok]; g = g[ok]
    p_al = umeyama_se3(v[idx, 1:4], g[:, 1:4])
    return g[:, 0], g[:, 1:4], p_al

def load_pcd_binary(path):
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline().decode("ascii", errors="ignore").strip()
            header.append(line)
            if line.startswith("DATA"):
                break
        raw = f.read()
    pts = np.frombuffer(raw, dtype=np.float32).reshape(-1, 8)
    xyz = pts[:, :3]
    mask = np.isfinite(xyz).all(axis=1)
    return xyz[mask]

def find_tum(seq, mode, prefer_tags):
    for tag in prefer_tags:
        p = U_DIR / "run" / seq / tag / f"{mode}.tum"
        if p.exists():
            return p
    ps = sorted((U_DIR / "run" / seq).glob(f"*/{mode}.tum"))
    return ps[0] if ps else None

# =====================================================================
# FIGURE 1: Gazebo 105m Degenerate Corridor (Trajectories + 5-Scenario Bar)
# =====================================================================
def make_fig1():
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6), gridspec_kw={"width_ratios": [1.15, 1.15, 1.25]})

    for ax, seq, title in [
        (axes[0], "blindwave", "Gazebo Corridor: blindwave (Variable Speed)"),
        (axes[1], "stdmix", "Gazebo Holdout: stdmix (3-Stop Mixed)"),
    ]:
        folder = "newbags" if seq == "stdmix" else "bags"
        gt = load_tum(U_DIR / folder / seq / "gt.tum")
        # World coordinates (subtract initial offset to align start at (0,0) as in metrics.in_world)
        g_xy = gt[:, 1:3] - gt[0, 1:3]
        b_tum = load_tum(find_tum(seq, "B", ["test", "ref", "pair"]))
        r1_tum = load_tum(find_tum(seq, "R1", ["r1final"]))
        b_xy = b_tum[:, 1:3] - b_tum[0, 1:3]
        r1_xy = r1_tum[:, 1:3] - r1_tum[0, 1:3]

        # Highlight 105m degenerate corridor zone (approx x in [12, 117])
        ax.axvspan(12, 115, color="#FEF3C7", alpha=0.45, label="105m Degenerate Corridor")
        ax.plot(g_xy[:, 0], g_xy[:, 1], color=C_GT, lw=2.4, ls="--", label="Ground Truth", zorder=4)
        ax.plot(b_xy[:, 0], b_xy[:, 1], color=C_B, lw=1.8, alpha=0.9, label="Baseline (B)", zorder=3)
        ax.plot(r1_xy[:, 0], r1_xy[:, 1], color=C_R1, lw=2.0, alpha=0.95, label="Eq-LIO (R1, Ours)", zorder=5)
        ax.set_title(title)
        ax.set_xlabel("X [m]")
        ax.set_ylabel("Y [m]")
        ax.legend(loc="best", framealpha=0.9)

    # Panel 3: 5-scenario APE RMSE bar chart (log scale)
    ax = axes[2]
    scens = ["std1", "rev1", "blindstop", "blindwave", "stdmix\n(Holdout)"]
    b_vals  = [16.2119, 0.5350, 19.2897, 20.7237, 41.3464]
    u2_vals = [0.0359,  0.0183, 0.0571,  0.0759,  0.1256]
    r1_vals = [0.0355,  0.0179, 0.0571,  0.0757,  0.1232]
    x = np.arange(len(scens))
    w = 0.27
    bars_b  = ax.bar(x - w, b_vals,  width=w, color=C_B,  alpha=0.88, label="Baseline (B)")
    bars_u2 = ax.bar(x,     u2_vals, width=w, color=C_U2, alpha=0.88, label="Uncert-LIO (U2)")
    bars_r1 = ax.bar(x + w, r1_vals, width=w, color=C_R1, alpha=0.95, label="Eq-LIO (R1, Ours)")
    ax.set_yscale("log")
    ax.set_ylim(0.008, 420)
    ax.set_xticks(x)
    ax.set_xticklabels(scens)
    ax.set_ylabel("3D APE RMSE [m] (log scale)")
    ax.set_title("5 Gazebo Corridor Scenarios (-96.7% to -99.8%)")
    for i, (bv, rv) in enumerate(zip(b_vals, r1_vals)):
        ax.text(x[i] - w, bv * 1.18, f"{bv:.1f}" if bv >= 1 else f"{bv:.2f}", ha="center", va="bottom", fontsize=7.5, color=C_B, fontweight="bold")
        ax.text(x[i] + w, rv * 1.18, f"{rv:.3f}", ha="center", va="bottom", fontsize=7.5, color=C_R1, fontweight="bold")
    ax.legend(loc="upper center", ncol=3, fontsize=7.2, framealpha=0.92)

    fig.suptitle("Gazebo 105m Degenerate Corridor: Baseline vs. Eq-LIO (R1)", fontsize=13, fontweight="bold", y=1.02)
    fig.tight_layout()
    fig.savefig(OUT_DIR / "fig1_gazebo_corridor_comparison.png")
    plt.close(fig)
    print("Saved fig1_gazebo_corridor_comparison.png")

# =====================================================================
# FIGURE 2: KITTI Real-World Trajectories (k0016 & k0011) + 8-Seq Summary
# =====================================================================
def make_fig2():
    fig, axes = plt.subplots(1, 3, figsize=(15.8, 4.7), gridspec_kw={"width_ratios": [1.05, 1.05, 1.45]})

    # Panel 1: k0016 3D Position Error vs Time (Baseline 113.3m loss vs R1 0.598m)
    ax = axes[0]
    gt_p = U_DIR / "k0016.ref.tum"
    t16, g_k16, b_k16  = align_to_gt(find_tum("k0016", "B", ["ref", "pair"]), gt_p)
    _,   _,     r1_k16 = align_to_gt(find_tum("k0016", "R1", ["rdev1"]), gt_p)
    t16 = t16 - t16[0]
    ax.plot(t16, np.linalg.norm(b_k16 - g_k16, axis=1),  color=C_B,  lw=1.9, alpha=0.9, label="Baseline (RMSE 113.3 m)")
    ax.plot(t16, np.linalg.norm(r1_k16 - g_k16, axis=1), color=C_R1, lw=2.2, label="Eq-LIO / R1 (RMSE 0.598 m)")
    ax.set_yscale("log")
    ax.set_ylim(0.05, 500)
    ax.set_title("KITTI 0016: Eliminating Tracking Loss")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("3D Position Error [m] (log scale)")
    ax.legend(loc="upper left", framealpha=0.92)

    # Panel 2: k0011 Holdout 3D Position Error vs Time (B 17.05m, F1 31.42m, U2 1.59m -> R1 0.615m!)
    ax = axes[1]
    gt_p = U_DIR / "k0011.ref.tum"
    t11, g_k11, b_k11  = align_to_gt(find_tum("k0011", "B", ["test"]), gt_p)
    _,   _,     f1_k11 = align_to_gt(find_tum("k0011", "F1", ["test"]), gt_p)
    _,   _,     u2_k11 = align_to_gt(find_tum("k0011", "U2", ["rdev1", "test"]), gt_p)
    _,   _,     r1_k11 = align_to_gt(find_tum("k0011", "R1", ["rdev1"]), gt_p)
    t11 = t11 - t11[0]
    ax.plot(t11, np.linalg.norm(b_k11 - g_k11, axis=1),  color=C_B,  lw=1.6, alpha=0.85, label="Baseline (17.05 m)")
    ax.plot(t11, np.linalg.norm(f1_k11 - g_k11, axis=1), color=C_F1, lw=1.6, alpha=0.85, label="Gate-LIO / F1 (31.42 m)")
    ax.plot(t11, np.linalg.norm(u2_k11 - g_k11, axis=1), color=C_U2, lw=1.8, alpha=0.9,  label="Uncert-LIO / U2 (1.59 m)")
    ax.plot(t11, np.linalg.norm(r1_k11 - g_k11, axis=1), color=C_R1, lw=2.2, label="Eq-LIO / R1 (0.615 m, -61.4%)")
    ax.set_yscale("log")
    ax.set_ylim(0.05, 250)
    ax.set_title("KITTI 0011 (Holdout): Error Over Time")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("3D Position Error [m] (log scale)")
    ax.legend(loc="upper left", framealpha=0.92)

    # Panel 3: All 8 KITTI Sequences ATE RMSE (log scale)
    ax = axes[2]
    seqs = ["k0016", "k0020", "k0027", "k0034", "k0091*", "k0011*", "k0051*", "k0033*"]
    b_ate  = [113.26, 2.204, 0.970, 2.548, 0.260, 17.048, 17.136, 5.577]
    f1_ate = [0.593,  0.961, 0.800, 2.330, 0.259, 31.415, 41.650, 2.167]
    u2_ate = [0.611,  0.962, 0.630, 2.281, 0.265,  1.592,  1.208, 2.031]
    r1_ate = [0.598,  0.956, 0.649, 2.253, 0.265,  0.615,  1.578, 2.479]
    x = np.arange(len(seqs))
    w = 0.20
    ax.bar(x - 1.5*w, b_ate,  width=w, color=C_B,  alpha=0.88, label="Baseline (B)")
    ax.bar(x - 0.5*w, f1_ate, width=w, color=C_F1, alpha=0.85, label="Gate-LIO (F1)")
    ax.bar(x + 0.5*w, u2_ate, width=w, color=C_U2, alpha=0.88, label="Uncert-LIO (U2)")
    ax.bar(x + 1.5*w, r1_ate, width=w, color=C_R1, alpha=0.95, label="Eq-LIO (R1, Ours)")
    ax.set_yscale("log")
    ax.set_ylim(0.15, 220)
    ax.set_xticks(x)
    ax.set_xticklabels(seqs, rotation=20)
    ax.set_ylabel("SE(3) ATE RMSE [m] (log scale)")
    ax.set_title("All 8 KITTI Sequences (* = Frozen Holdout)")
    ax.legend(loc="upper right", ncol=2, fontsize=7.6, framealpha=0.92)

    fig.suptitle("KITTI Real-World Generalization: Baseline / Gate-LIO / Uncert-LIO / Eq-LIO", fontsize=13, fontweight="bold", y=1.02)
    fig.tight_layout()
    fig.savefig(OUT_DIR / "fig2_kitti_real_world_comparison.png")
    plt.close(fig)
    print("Saved fig2_kitti_real_world_comparison.png")

# =====================================================================
# FIGURE 3: R1 vs U2 Normalized Improvement + Cross-Platform Aerial Safety
# =====================================================================
def make_fig3():
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 4.5), gridspec_kw={"width_ratios": [1.3, 1.0]})

    # Panel 1: 8-KITTI Geometric Mean Relative Error Reduction (R1 vs U2)
    ax = axes[0]
    metrics_lbl = [
        "SE(3) ATE\nRMSE",
        "Dense 100m\nDrift (%)",
        "Disjoint 100m\nDrift (%)",
        "1s RPE\nTrans (m)",
        "1s RPE\nRot (deg)",
    ]
    # Exact geometric mean ratios computed from all 8 KITTI sequences (rdev1)
    u2_norm = [1.0, 1.0, 1.0, 1.0, 1.0]
    r1_norm = [0.9400, 0.9234, 0.9359, 0.9246, 0.9616]
    x = np.arange(len(metrics_lbl))
    w = 0.34
    ax.bar(x - w/2, u2_norm, width=w, color=C_U2, alpha=0.85, label="Uncert-LIO / U2 (Before Equalization)")
    ax.bar(x + w/2, r1_norm, width=w, color=C_R1, alpha=0.95, label="Eq-LIO / R1 (Equalization + IMU Clip)")
    ax.axhline(1.0, color="#6B7280", ls=":", lw=1.2)
    ax.set_ylim(0.82, 1.06)
    ax.set_xticks(x)
    ax.set_xticklabels(metrics_lbl)
    ax.set_ylabel("Error Ratio vs. Uncert-LIO (Lower = Better)")
    ax.set_title("Eq-LIO (R1) vs. Uncert-LIO (U2) on 8 KITTI")
    for i, rv in enumerate(r1_norm):
        pct = (rv - 1.0) * 100.0
        ax.text(x[i] + w/2, rv + 0.005, f"{pct:.1f}%", ha="center", va="bottom", fontsize=9, fontweight="bold", color=C_R1)
    ax.legend(loc="lower right", fontsize=8.0, framealpha=0.92)

    # Panel 2: NTU VIRAL Aerial Stress Test (Zero False Trigger & Accuracy)
    ax = axes[1]
    v_seqs = ["spms_03\n(Aerial)", "sbs_02\n(Aerial)"]
    b_v  = [0.3684, 0.0342]
    t2_v = [0.3309, 0.0331]
    u2_v = [0.0907, 0.0629]
    r1_v = [0.0901, 0.0337]
    x2 = np.arange(len(v_seqs))
    w2 = 0.19
    ax.bar(x2 - 1.5*w2, b_v,  width=w2, color=C_B,  alpha=0.88, label="Baseline (B)")
    ax.bar(x2 - 0.5*w2, t2_v, width=w2, color="#9CA3AF", alpha=0.85, label="Smooth-LIO / T2 (121 False Trig.)")
    ax.bar(x2 + 0.5*w2, u2_v, width=w2, color=C_U2, alpha=0.88, label="Uncert-LIO / U2 (0 False Trig.)")
    ax.bar(x2 + 1.5*w2, r1_v, width=w2, color=C_R1, alpha=0.95, label="Eq-LIO / R1 (0 False Trig.)")
    ax.set_ylim(0, 0.43)
    ax.set_xticks(x2)
    ax.set_xticklabels(v_seqs)
    ax.set_ylabel("3D ATE RMSE [m]")
    ax.set_title("Cross-Platform Aerial Stress Test (NTU VIRAL)")
    ax.text(x2[0] + 1.5*w2, r1_v[0] + 0.008, "0.090", ha="center", fontsize=8.5, fontweight="bold", color=C_R1)
    ax.text(x2[1] + 1.5*w2, r1_v[1] + 0.008, "0.034\n(-46%)", ha="center", fontsize=8.5, fontweight="bold", color=C_R1)
    ax.legend(loc="upper right", fontsize=7.8, framealpha=0.92)

    fig.suptitle("Ablation Efficiency & Cross-Platform Safety Verification", fontsize=13, fontweight="bold", y=1.02)
    fig.tight_layout()
    fig.savefig(OUT_DIR / "fig3_ablation_and_cross_platform.png")
    plt.close(fig)
    print("Saved fig3_ablation_and_cross_platform.png")

# =====================================================================
# FIGURE 4: R1 3D Prior Map (prior_map.pcd) + Online Relocalization Closed-Loop
# =====================================================================
def make_fig4():
    fig = plt.figure(figsize=(15.5, 4.8))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.35, 1.0, 1.0])

    # Panel 1: R1 3D Prior Map (Top-Down colored by Z)
    ax1 = fig.add_subplot(gs[0, 0])
    xyz = load_pcd_binary(U_DIR / "run/blindwave/map_r1/map/prior_map.pcd")
    # Subsample slightly for crisp scatter rendering
    step = max(1, len(xyz) // 45000)
    pts = xyz[::step]
    z_clip = np.clip(pts[:, 2], -0.6, 3.2)
    sc = ax1.scatter(pts[:, 0], pts[:, 1], c=z_clip, s=0.35, cmap="viridis", alpha=0.85, rasterized=True)
    # Overlay R1 keyframes trajectory
    kf_path = U_DIR / "run/blindwave/map_r1/map/keyframes.txt"
    kfs = np.loadtxt(kf_path)
    if kfs.ndim == 2 and kfs.shape[1] >= 4:
        ax1.plot(kfs[:, 2], kfs[:, 3], color="#EF4444", lw=2.0, label=f"Eq-LIO Keyframes (N={len(kfs)})")
    ax1.set_xlim(-14, 136)
    ax1.set_ylim(-14, 32)
    cb = plt.colorbar(sc, ax=ax1, fraction=0.046, pad=0.03)
    cb.set_label("Height Z [m]")
    ax1.set_title("Eq-LIO 3D Prior Map (103,915 pts)")
    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.legend(loc="upper right", framealpha=0.9)

    # Panel 2: Online Relocalization Trajectory (stdmix)
    ax2 = fig.add_subplot(gs[0, 1])
    gt = load_tum(U_DIR / "newbags/stdmix/gt.tum")
    pub = load_tum(U_DIR / "live_r1/published.tum")
    loc = load_tum(U_DIR / "live_r1/localized.tum")
    # Match GT to localized time window
    t0, t1 = pub[0, 0], pub[-1, 0]
    g_mask = (gt[:, 0] >= t0 - 0.1) & (gt[:, 0] <= t1 + 0.1)
    g_seg = gt[g_mask]
    # Shift GT to world origin consistent with metrics.in_world (gt - gt[0])
    g_xyz = g_seg[:, 1:4] - gt[0, 1:4]
    ax2.plot(g_xyz[:, 0], g_xyz[:, 1], color=C_GT, lw=2.6, ls="--", label="Ground Truth", zorder=4)
    ax2.plot(pub[:, 1], pub[:, 2], color=C_R1, lw=1.8, alpha=0.9, label="Eq-LIO /Odometry (0.0250 m)", zorder=3)
    ax2.plot(loc[:, 1], loc[:, 2], color=C_RL, lw=1.9, alpha=0.95, label="Relocalized (0.0215 m)", zorder=5)
    ax2.scatter([loc[0, 1]], [loc[0, 2]], color=C_RL, s=55, marker="*", zorder=6, label="Auto-Reloc Lock (inlier=1.00)")
    ax2.set_title("Online Relocalization on Eq-LIO Map")
    ax2.set_xlabel("X [m]")
    ax2.set_ylabel("Y [m]")
    ax2.legend(loc="best", framealpha=0.9)

    # Panel 3: Online Position Error Over Time (Relocalized vs R1 Odom)
    ax3 = fig.add_subplot(gs[0, 2])
    gt_full_t = gt[:, 0]
    gt_full_p = gt[:, 1:4] - gt[0, 1:4]
    def err_curve(traj):
        t = traj[:, 0]
        gx = np.interp(t, gt_full_t, gt_full_p[:, 0])
        gy = np.interp(t, gt_full_t, gt_full_p[:, 1])
        gz = np.interp(t, gt_full_t, gt_full_p[:, 2])
        e = np.linalg.norm(traj[:, 1:4] - np.column_stack([gx, gy, gz]), axis=1)
        return t - t0, e
    tp, ep = err_curve(pub)
    tl, el = err_curve(loc)
    ax3.plot(tp, ep * 100.0, color=C_R1, lw=1.7, alpha=0.9, label=f"R1 /Odometry (RMSE {np.sqrt(np.mean(ep**2))*100:.2f} cm)")
    ax3.plot(tl, el * 100.0, color=C_RL, lw=1.9, alpha=0.95, label=f"Relocalized (RMSE {np.sqrt(np.mean(el**2))*100:.2f} cm)")
    ax3.axhline(5.0, color="#6B7280", ls=":", lw=1.1, label="5 cm Reference")
    ax3.set_title("Closed-Loop Relocalization Error vs. Time")
    ax3.set_xlabel("Time [s]")
    ax3.set_ylabel("3D Position Error [cm]")
    ax3.set_ylim(0, max(6.5, np.max(ep) * 115))
    ax3.legend(loc="upper left", framealpha=0.9)

    fig.suptitle("3D Prior Mapping & Online Relocalization Closed-Loop — Eq-LIO (R1)", fontsize=13, fontweight="bold", y=1.02)
    fig.tight_layout()
    fig.savefig(OUT_DIR / "fig4_3d_mapping_and_relocalization.png")
    plt.close(fig)
    print("Saved fig4_3d_mapping_and_relocalization.png")

if __name__ == "__main__":
    make_fig1()
    make_fig2()
    make_fig3()
    make_fig4()
    print("ALL 4 FIGURES GENERATED!")
