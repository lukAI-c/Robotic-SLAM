#!/usr/bin/env python3
"""Generate Fig 5: Sensor- & Slope-Agnostic Eq-LIO+ (X2) Degeneracy Generalization Figure."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams.update({
    'font.family': 'DejaVu Sans',
    'font.size': 9.8,
    'axes.titlesize': 10.8,
    'axes.titleweight': 'bold',
    'axes.labelsize': 9.8,
    'legend.fontsize': 8.3,
    'xtick.labelsize': 8.6,
    'ytick.labelsize': 8.8,
    'axes.grid': True,
    'grid.alpha': 0.25,
    'grid.linestyle': '--',
    'figure.dpi': 200,
    'savefig.dpi': 200,
    'savefig.bbox': 'tight',
})

U_DIR = Path('/workspace/u')
OUT = Path('/workspace/Robotic-SLAM-R1/results/r1_evaluation/figures/fig5_generalized_degeneracy_stress_test.png')
OUT.parent.mkdir(parents=True, exist_ok=True)

C_B  = '#DC2626'
C_U2 = '#2563EB'
C_R1 = '#D97706'
C_X2 = '#059669'

fig, axes = plt.subplots(1, 3, figsize=(17.0, 4.9))
fig.suptitle('Eq-LIO+ (X2): Sensor-Height & Slope-Agnostic Degeneracy Generalization + SPD Covariance Sync',
             fontsize=12.6, fontweight='bold', y=1.03)

# --- Panel 1: Generalized Corridor Stress Tests ---
ax = axes[0]
scenes = ['Standard\n(blindwave)', 'Taller LiDAR\n(+0.35 m)', '4° Ramp\n(7.3 m climb)', 'Taller +\n4° Ramp']
v_B  = [20.725, 29.374, 23.366, 25.146]
v_U2 = [0.0756, 0.6950, 1166.8, 68.065]
v_R1 = [0.0755, 4.8824, 1212.3, 72.744]
v_X2 = [0.0766, 0.0776, 0.4579, 0.4640]

x = np.arange(len(scenes))
w = 0.19
ax.bar(x - 1.5*w, v_B,  w, label='Baseline', color=C_B, alpha=0.88)
ax.bar(x - 0.5*w, v_U2, w, label='Uncert-LIO (U2)', color=C_U2, alpha=0.88)
b3 = ax.bar(x + 0.5*w, v_R1, w, label='Eq-LIO (R1)', color=C_R1, alpha=0.88)
b4 = ax.bar(x + 1.5*w, v_X2, w, label='Eq-LIO+ (X2, Final)', color=C_X2, alpha=0.95)

ax.set_yscale('log')
ax.set_ylim(0.03, 28000)
ax.set_xticks(x)
ax.set_xticklabels(scenes)
ax.set_ylabel('3D Trajectory APE RMSE [m] (log scale)')
ax.set_title('(a) Degenerate Corridor Generalization (Zero LIO_FLOOR_Z)')
ax.legend(loc='upper left', ncol=2, framealpha=0.92)

for idx, (bar3, bar4) in enumerate(zip(b3, b4)):
    h3, h4 = bar3.get_height(), bar4.get_height()
    lbl3 = f'{h3:.0f}' if h3 >= 10 else (f'{h3:.2f}' if h3 >= 0.5 else f'{h3:.3f}')
    lbl4 = f'{h4:.0f}' if h4 >= 10 else (f'{h4:.2f}' if h4 >= 0.5 else f'{h4:.3f}')
    if idx == 0:
        # Stagger vertically on tie so zero overlap
        ax.text(bar3.get_x() + bar3.get_width()/2, h3 * 1.15, lbl3, ha='center', va='bottom', fontsize=7.2, fontweight='bold', color='#92400E')
        ax.text(bar4.get_x() + bar4.get_width()/2 + 0.04, h4 * 2.15, lbl4, ha='center', va='bottom', fontsize=7.2, fontweight='bold', color='#065F46')
    else:
        ax.text(bar3.get_x() + bar3.get_width()/2, h3 * 1.18, lbl3, ha='center', va='bottom', fontsize=7.3, fontweight='bold', color='#92400E')
        ax.text(bar4.get_x() + bar4.get_width()/2, h4 * 1.18, lbl4, ha='center', va='bottom', fontsize=7.3, fontweight='bold', color='#065F46')

# --- Panel 2: Error vs Time ---
ax = axes[1]
def err_curve(seq, tag, mode):
    gt = np.loadtxt(U_DIR / f'bags/{seq}/gt.tum')
    est = np.loadtxt(U_DIR / f'run/{seq}/{tag}/{mode}.tum')
    gx = np.interp(est[:,0], gt[:,0], gt[:,1])
    gy = np.interp(est[:,0], gt[:,0], gt[:,2])
    gz = np.interp(est[:,0], gt[:,0], gt[:,3])
    de = est[:,1:4] - est[0,1:4]
    dg = np.column_stack([gx,gy,gz]) - np.array([gx[0],gy[0],gz[0]])
    t = est[:,0] - est[0,0]
    return t, np.linalg.norm(de - dg, axis=1)

t, e_b_tall  = err_curve('blindwave_tall', 'tdev1', 'B')
_, e_r1_tall = err_curve('blindwave_tall', 'x2final', 'R1')
_, e_x2_tall = err_curve('blindwave_tall', 'x2v3', 'X2')
_, e_r1_slp  = err_curve('blindwave_tall_slope', 'x2final', 'R1')
_, e_x2_slp  = err_curve('blindwave_tall_slope', 'x2v3', 'X2')

ax.plot(t, np.maximum(e_b_tall, 1e-3),  color=C_B,  lw=1.5, ls=':',  label='Baseline (Taller, 29.4 m)')
ax.plot(t, np.maximum(e_r1_slp, 1e-3),  color='#B45309', lw=1.6, ls='--', label='Eq-LIO (Taller+4° Ramp, 72.7 m)')
ax.plot(t, np.maximum(e_r1_tall, 1e-3), color=C_R1, lw=1.6, ls='-',  label='Eq-LIO (Taller, 4.88 m)')
ax.plot(t, np.maximum(e_x2_slp, 1e-3),  color='#0D9488', lw=2.0, ls='--', label='Eq-LIO+ (Taller+4° Ramp, 0.46 m)')
ax.plot(t, np.maximum(e_x2_tall, 1e-3), color=C_X2, lw=2.2, ls='-',  label='Eq-LIO+ (Taller, 0.078 m)')

ax.set_yscale('log')
ax.set_ylim(0.004, 550)
ax.set_xlabel('Time [s]')
ax.set_ylabel('Instantaneous 3D Position Error [m] (log)')
ax.set_title('(b) Error Growth Under Shifted Height & 4° Ramp')
ax.legend(loc='upper left', fontsize=7.6, framealpha=0.92)

# --- Panel 3: Real-World KITTI Semi-Degenerate & Normal-Scene Improvement ---
ax = axes[2]
kseqs = ['k0011\n(Semi-Deg)', 'k0051\n(Highway)', 'k0027\n(Hilly Urban)', 'k0016\n(12 m/s Start)']
ku2 = [1.5917, 1.2083, 0.6301, 0.6108]
kr1 = [0.6147, 1.5777, 0.6738, 0.5980]
kx2 = [0.2362, 1.1793, 0.6204, 0.5940]

xk = np.arange(len(kseqs))
wk = 0.25
k1 = ax.bar(xk - wk, ku2, wk, label='Uncert-LIO (U2)', color=C_U2, alpha=0.88)
k2 = ax.bar(xk,      kr1, wk, label='Eq-LIO (R1)', color=C_R1, alpha=0.88)
k3 = ax.bar(xk + wk, kx2, wk, label='Eq-LIO+ (X2, Final)', color=C_X2, alpha=0.95)

ax.set_ylim(0, 2.08)
ax.set_xticks(xk)
ax.set_xticklabels(kseqs)
ax.set_ylabel('SE(3)-Aligned ATE RMSE [m]')
ax.set_title('(c) KITTI Zero-False-Trigger Gains (8-Seq Geomean -10.6%)')
ax.legend(loc='upper right', framealpha=0.92)

for bars, col in [(k1, '#1E40AF'), (k2, '#92400E'), (k3, '#065F46')]:
    for bar in bars:
        h = bar.get_height()
        ax.text(bar.get_x() + bar.get_width()/2, h + 0.03, f'{h:.2f}',
                ha='center', va='bottom', fontsize=7.6, fontweight='bold', color=col)

ax.annotate('-61.6%\nvs Eq-LIO', xy=(0 + wk, kx2[0] + 0.14), xytext=(0.18, 0.88),
            arrowprops=dict(arrowstyle='->', color='#065F46', lw=1.2),
            fontsize=8.0, fontweight='bold', color='#065F46', ha='center')
ax.annotate('-25.3%', xy=(1 + wk, kx2[1] + 0.14), xytext=(1.32, 1.80),
            arrowprops=dict(arrowstyle='->', color='#065F46', lw=1.2),
            fontsize=8.0, fontweight='bold', color='#065F46', ha='center')

plt.tight_layout()
plt.savefig(OUT)
print('Saved polished', OUT)
