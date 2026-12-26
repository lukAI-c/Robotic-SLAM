#!/usr/bin/env python3
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams.update({
    'font.family': 'DejaVu Sans',
    'font.size': 9.5,
    'axes.titlesize': 10.8,
    'axes.titleweight': 'bold',
    'axes.labelsize': 9.5,
    'legend.fontsize': 8.0,
    'xtick.labelsize': 8.4,
    'ytick.labelsize': 8.6,
    'axes.grid': True,
    'grid.alpha': 0.25,
    'grid.linestyle': '--',
    'figure.dpi': 220,
    'savefig.dpi': 220,
    'savefig.bbox': 'tight',
})

U_DIR = Path('/workspace/u')
OUT = Path('/workspace/Robotic-SLAM-R1/results/r1_evaluation/figures/fig2_kitti_real_world_comparison.png')

C_B  = '#DC2626'
C_F1 = '#D97706'
C_U2 = '#2563EB'
C_R1 = '#7C3AED'
C_X2 = '#059669'

def umeyama_se3(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    H = (src - mu_s).T @ (dst - mu_d)
    U, S, Vt = np.linalg.svd(H)
    rot = Vt.T @ U.T
    if np.linalg.det(rot) < 0:
        Vt[-1, :] *= -1
        rot = Vt.T @ U.T
    return (src @ rot.T) + (mu_d - rot @ mu_s)

def err_vs_time(tum_path, gt_path):
    v = np.loadtxt(tum_path)
    g = np.loadtxt(gt_path)
    idx = np.searchsorted(v[:, 0], g[:, 0])
    ok = (idx < len(v)) & (np.abs(v[np.minimum(idx, len(v)-1), 0] - g[:, 0]) < 2.5e-2)
    idx = idx[ok]; g = g[ok]
    p_al = umeyama_se3(v[idx, 1:4], g[:, 1:4])
    return g[:, 0] - g[0, 0], np.linalg.norm(p_al - g[:, 1:4], axis=1)

fig, axes = plt.subplots(1, 3, figsize=(16.8, 4.7))
fig.suptitle('Real-World KITTI Road Generalization: Eliminating Divergence & Reducing Drift (Baseline -> Eq-LIO+)',
             fontsize=12.2, fontweight='bold', y=1.03)

# (a) k0016 error vs time (log)
ax = axes[0]
gt16 = U_DIR / 'k0016.ref.tum'
for lbl, p, col, ls, lw in [
    ('Baseline (113.3 m div.)', U_DIR/'run/k0016/ref/B.tum', C_B, ':', 1.7),
    ('Uncert-LIO (0.611 m)',    U_DIR/'run/k0016/pair/U2.tum', C_U2, '--', 1.6),
    ('Eq-LIO+ (0.594 m)',       U_DIR/'run/k0016/xdev1/X2.tum', C_X2, '-', 2.1),
]:
    if p.exists():
        t, e = err_vs_time(p, gt16)
        ax.plot(t, np.maximum(e, 1e-2), color=col, ls=ls, lw=lw, label=lbl)
ax.set_yscale('log'); ax.set_ylim(0.05, 500)
ax.set_xlabel('Time [s]'); ax.set_ylabel('SE(3)-Aligned 3D Error [m] (log)')
ax.set_title('(a) KITTI k0016 (12 m/s Start, Divergence Fixed)')
ax.legend(loc='upper left', framealpha=0.92)

# (b) k0011 holdout error vs time (log)
ax = axes[1]
gt11 = U_DIR / 'k0011.ref.tum'
for lbl, p, col, ls, lw in [
    ('Baseline (17.05 m)',   U_DIR/'run/k0011/diagnose/B.tum', C_B, ':', 1.6),
    ('Gate-LIO (31.42 m)',   U_DIR/'run/k0011/diagnose/F1.tum', C_F1, '-.', 1.5),
    ('Uncert-LIO (1.592 m)', U_DIR/'run/k0011/diagnose/U2.tum', C_U2, '--', 1.7),
    ('Eq-LIO (0.615 m)',     U_DIR/'run/k0011/xdev1/R1.tum', C_R1, '--', 1.7),
    ('Eq-LIO+ (0.236 m)',    U_DIR/'run/k0011/xdev1/X2.tum', C_X2, '-', 2.2),
]:
    if p.exists():
        t, e = err_vs_time(p, gt11)
        ax.plot(t, np.maximum(e, 1e-2), color=col, ls=ls, lw=lw, label=lbl)
ax.set_yscale('log'); ax.set_ylim(0.03, 180)
ax.set_xlabel('Time [s]'); ax.set_ylabel('SE(3)-Aligned 3D Error [m] (log)')
ax.set_title('(b) KITTI k0011 Holdout (-98.6% vs Baseline)')
ax.legend(loc='upper left', framealpha=0.92, fontsize=7.5)

# (c) Multi-sequence KITTI + NCLT n10 ATE comparison (log)
ax = axes[2]
seqs = ['k0016\n(Dev)', 'k0020\n(Dev)', 'k0027\n(Dev)', 'k0011\n(Hold)', 'k0051\n(Hold)', 'n10\n(4.5km)']
vB  = [113.26, 2.204, 0.970, 17.05, 17.14, 1298.0]
vU2 = [0.611,  0.962, 0.630, 1.592, 1.208, 6.463]
vR1 = [0.598,  0.956, 0.674, 0.615, 1.578, 6.778]
vX2 = [0.594,  0.967, 0.620, 0.236, 1.179, 6.778]

x = np.arange(len(seqs)); w = 0.20
ax.bar(x - 1.5*w, vB,  w, label='Baseline', color=C_B, alpha=0.88)
ax.bar(x - 0.5*w, vU2, w, label='Uncert-LIO (U2)', color=C_U2, alpha=0.85)
ax.bar(x + 0.5*w, vR1, w, label='Eq-LIO (R1)', color=C_R1, alpha=0.85)
bx = ax.bar(x + 1.5*w, vX2, w, label='Eq-LIO+ (X2)', color=C_X2, alpha=0.95)
ax.set_yscale('log'); ax.set_ylim(0.12, 8000)
ax.set_xticks(x); ax.set_xticklabels(seqs)
ax.set_ylabel('SE(3)-Aligned ATE RMSE [m] (log)')
ax.set_title('(c) KITTI & NCLT 4.5 km Long-Range Comparison')
ax.legend(loc='upper left', ncol=2, framealpha=0.92, fontsize=7.5)
for bar in bx:
    h = bar.get_height()
    ax.text(bar.get_x()+bar.get_width()/2, h*1.16, f'{h:.2f}' if h<10 else f'{h:.1f}',
            ha='center', va='bottom', fontsize=7.0, fontweight='bold', color='#065F46')

plt.tight_layout()
plt.savefig(OUT)
print('Updated', OUT)
