#!/usr/bin/env python3
"""Generate publication-quality figures for HW3 report (Eq-LIO+ / X2 final)."""
import math, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Circle
from matplotlib.transforms import Affine2D
import rosbag

plt.rcParams.update({
    'font.family': 'DejaVu Sans',
    'font.size': 9.5,
    'axes.titlesize': 10.8,
    'axes.titleweight': 'bold',
    'axes.labelsize': 9.5,
    'legend.fontsize': 8.2,
    'xtick.labelsize': 8.6,
    'ytick.labelsize': 8.6,
    'axes.grid': True,
    'grid.alpha': 0.25,
    'grid.linestyle': '--',
    'figure.dpi': 220,
    'savefig.dpi': 220,
    'savefig.bbox': 'tight',
})

U_DIR = Path('/workspace/u')
OUT_DIR = Path('/workspace/Robotic-SLAM-R1/results/r1_evaluation/figures')
OUT_DIR.mkdir(parents=True, exist_ok=True)
WORLD_FILE = Path('/workspace/Robotic-SLAM-R1/catkin_ws/src/hw3_sim/worlds/degenerate_corridor.world')

C_GT = '#1F2937'
C_B  = '#DC2626'
C_F1 = '#D97706'
C_U2 = '#2563EB'
C_R1 = '#7C3AED'
C_X2 = '#059669'

# ==============================================================================
# FIG 0: System Architecture Block Diagram (Clean IEEE/TRO Style)
# ==============================================================================
def make_fig0():
    fig, ax = plt.subplots(figsize=(14.0, 5.4))
    ax.set_xlim(0, 14.0)
    ax.set_ylim(0, 5.4)
    ax.axis('off')

    def box(x, y, w, h, title, body, fc, ec, tc='#111827', lw=1.6):
        p = FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.08,rounding_size=0.14',
                           facecolor=fc, edgecolor=ec, linewidth=lw)
        ax.add_patch(p)
        ax.text(x + w/2, y + h*0.72, title, ha='center', va='center',
                fontsize=9.2, fontweight='bold', color=tc)
        if body:
            ax.text(x + w/2, y + h*0.30, body, ha='center', va='center',
                    fontsize=7.6, color='#374151', linespacing=1.28)

    def arrow(x1, y1, x2, y2, col='#374151', rad=0.0):
        a = FancyArrowPatch((x1, y1), (x2, y2),
                            connectionstyle=f'arc3,rad={rad}',
                            arrowstyle='-|>,head_length=6,head_width=3.5',
                            color=col, linewidth=1.45)
        ax.add_patch(a)

    # Section background frames
    ax.add_patch(FancyBboxPatch((2.35, 2.75), 8.20, 2.25, boxstyle='round,pad=0.08,rounding_size=0.18',
                                facecolor='#ECFDF5', edgecolor='#10B981', linewidth=1.2, linestyle='--', alpha=0.55))
    ax.text(6.45, 4.86, 'Unified 23-DoF Manifold ESKF Front-End (Eq-LIO+)', ha='center', va='center',
            fontsize=9.5, fontweight='bold', color='#065F46')

    ax.add_patch(FancyBboxPatch((2.35, 0.25), 8.20, 2.15, boxstyle='round,pad=0.08,rounding_size=0.18',
                                facecolor='#EFF6FF', edgecolor='#3B82F6', linewidth=1.2, linestyle='--', alpha=0.55))
    ax.text(6.45, 2.26, 'Sensor- & Slope-Agnostic Degeneracy Adaptation + SPD Covariance Sync', ha='center', va='center',
            fontsize=9.5, fontweight='bold', color='#1E40AF')

    ax.add_patch(FancyBboxPatch((10.90, 0.25), 2.90, 4.75, boxstyle='round,pad=0.08,rounding_size=0.18',
                                facecolor='#F5F3FF', edgecolor='#7C3AED', linewidth=1.2, linestyle='--', alpha=0.55))
    ax.text(12.35, 4.86, '3D Mapping & Reloc', ha='center', va='center',
            fontsize=9.5, fontweight='bold', color='#5B21B6')

    # Inputs
    box(0.15, 3.30, 1.85, 1.15, 'Raw Sensors', 'LiDAR Scans (10 Hz)\nIMU (100-200 Hz)', '#F3F4F6', '#4B5563')
    box(0.15, 0.75, 1.85, 1.15, 'Scan-Boundary\nIMU Clipping', 'Exact [t_beg, t_end]\nClip + Deskewing', '#FEF3C7', '#D97706')

    # Top row (Normal / Semi-Degenerate Accurate Front-End)
    box(2.55, 3.25, 2.35, 1.25, '1. Centered PCA\nPlane Uncertainty', 'Orthogonal Regression\nEigengap + Lever-Arm Var', '#FFFFFF', '#059669', '#065F46')
    box(5.25, 3.25, 2.40, 1.25, '2. Zero-Hyperparam\nFisher Equalization', 'H_tt = V diag(l0,l1,l2) V^T\nSet l2_eff = l1 (Order-Pres.)', '#FFFFFF', '#059669', '#065F46')
    box(8.00, 3.25, 2.35, 1.25, '3. Manifold IEKF +\nHybrid-ESKF NHC', 'Schur Lateral Observability\n2-Branch Moment Matching', '#FFFFFF', '#059669', '#065F46')

    # Bottom row (Generalized Degeneracy Adaptation)
    box(2.55, 0.65, 2.35, 1.25, '4a. Online Ground &\nWall Self-Calibration', 'Histogram z0 (No LIO_FLOOR_Z)\naxes.stable + |v|<0.5 Gate', '#FFFFFF', '#2563EB', '#1E40AF')
    box(5.25, 0.65, 2.40, 1.25, '4b. Gravity-Comp.\nSlope Kinematics', 'a_kin,x = f_b,x + (R^T g_w)_x\nUp to 12 deg Ramp Support', '#FFFFFF', '#2563EB', '#1E40AF')
    box(8.00, 0.65, 2.35, 1.25, '5. SPD Subspace\nCovariance Sync', 'P_sync = P+ + Q(P- - P+)_+ Q^T\nLDLT Positive-Definite Check', '#FFFFFF', '#2563EB', '#1E40AF')

    # Right column (Mapping + Reloc)
    box(11.10, 3.15, 2.50, 1.35, 'ikd-Tree 3D Map &\nKeyframe Export', 'prior_map.pcd (0.15 m)\n84 Keyframes + SC DB', '#FFFFFF', '#7C3AED', '#5B21B6')
    box(11.10, 1.40, 2.50, 1.35, 'Two-Stage Global\nRelocalization', 'Stage 1: Scan Context\nStage 2: NDT + ICP', '#FFFFFF', '#7C3AED', '#5B21B6')
    box(11.10, 0.38, 2.50, 0.72, 'Closed-Loop Pose', 'map -> odom (2.15 cm)', '#EDE9FE', '#6D28D9', '#4C1D95')

    # Arrows
    arrow(1.08, 3.30, 1.08, 1.98)
    arrow(2.05, 1.55, 2.55, 3.65, rad=-0.12)
    arrow(2.05, 1.25, 2.55, 1.25)
    arrow(4.95, 3.88, 5.22, 3.88, '#059669')
    arrow(7.70, 3.88, 7.97, 3.88, '#059669')
    arrow(4.95, 1.28, 5.22, 1.28, '#2563EB')
    arrow(7.70, 1.28, 7.97, 1.28, '#2563EB')
    arrow(9.18, 3.22, 9.18, 1.96, '#2563EB')
    arrow(9.50, 1.96, 9.50, 3.22, '#059669')
    arrow(10.40, 3.88, 11.07, 3.88, '#7C3AED')
    arrow(12.35, 3.12, 12.35, 2.80, '#7C3AED')
    arrow(12.35, 1.37, 12.35, 1.14, '#7C3AED')

    ax.set_title('Eq-LIO+ Overall System Architecture: Accurate Front-End, Generalized Degeneracy Handling & Relocalization',
                 fontsize=11.8, fontweight='bold', pad=8)
    plt.savefig(OUT_DIR / 'fig0_system_architecture.png')
    plt.close(fig)
    print('Saved fig0_system_architecture.png')

# ==============================================================================
# FIG_SIM: Gazebo 105m Corridor World + Real 3D Point Cloud Map Comparison (Baseline vs Eq-LIO+)
# ==============================================================================
def parse_world_geometry():
    tree = ET.parse(WORLD_FILE)
    root = tree.getroot()
    boxes, cyls = [], []
    for model in root.findall('.//model'):
        name = model.attrib.get('name', '')
        if 'ceiling' in name:
            continue
        pose_el = model.find('pose')
        if pose_el is None:
            continue
        vals = [float(v) for v in pose_el.text.strip().split()]
        x, y, z, r, p, yaw = vals
        b = model.find('.//visual/geometry/box/size')
        c = model.find('.//visual/geometry/cylinder/radius')
        if b is not None:
            sx, sy, sz = [float(v) for v in b.text.strip().split()]
            boxes.append((name, x, y, sx, sy, yaw))
        elif c is not None:
            rad = float(c.text.strip())
            cyls.append((name, x, y, rad))
    return boxes, cyls

def draw_world_outline(ax, boxes, cyls, fc='#E5E7EB', ec='#6B7280', alpha=0.85, lw=0.7, fill=True):
    for name, x, y, sx, sy, yaw in boxes:
        rect = Rectangle((-sx/2, -sy/2), sx, sy,
                         facecolor=fc if fill else 'none',
                         edgecolor=ec, linewidth=lw, alpha=alpha)
        tr = Affine2D().rotate(yaw).translate(x, y) + ax.transData
        rect.set_transform(tr)
        ax.add_patch(rect)
    for name, x, y, rad in cyls:
        circ = Circle((x, y), rad, facecolor='#9CA3AF' if fill else 'none',
                      edgecolor=ec, linewidth=lw, alpha=alpha)
        ax.add_patch(circ)

def quat_to_R(q):
    qx, qy, qz, qw = q
    return np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)]
    ])

def reconstruct_map_from_bag(bag_path, tum_path, stride=14):
    tum = np.loadtxt(tum_path)
    ts_tum = tum[:, 0]
    pts_all = []
    scan_idx = 0
    with rosbag.Bag(str(bag_path), 'r') as bag:
        for topic, msg, t in bag.read_messages(topics=['/velodyne_points']):
            scan_idx += 1
            if scan_idx % stride != 1:
                continue
            ts = msg.header.stamp.to_sec()
            idx = int(np.searchsorted(ts_tum, ts))
            if idx >= len(ts_tum) or abs(ts_tum[idx] - ts) > 0.08:
                continue
            p_w = tum[idx, 1:4]
            R_wb = quat_to_R(tum[idx, 4:8])
            # Extract x,y,z from PointCloud2
            offs = {f.name: f.offset for f in msg.fields}
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
            x = arr[:, offs['x']:offs['x']+4].view(np.float32).ravel()
            y = arr[:, offs['y']:offs['y']+4].view(np.float32).ravel()
            z = arr[:, offs['z']:offs['z']+4].view(np.float32).ravel()
            valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
            r2 = x*x + y*y
            # Filter out floor (z < -0.25) and ceiling (z > 2.8) to clearly show walls/pillars/rooms!
            mask = valid & (r2 > 0.64) & (r2 < 900.0) & (z > -0.22) & (z < 2.65)
            pts_b = np.column_stack([x[mask], y[mask], z[mask]])[::5]
            if len(pts_b) == 0:
                continue
            # lidar_T_imu z offset = 0.0377
            pts_b[:, 2] += 0.0377
            pts_w = (pts_b @ R_wb.T) + p_w
            pts_all.append(pts_w)
    return np.vstack(pts_all)

def make_fig_sim_and_3d_map():
    boxes, cyls = parse_world_geometry()
    gt = np.loadtxt(U_DIR / 'bags/blindwave/gt.tum')
    b_tum = np.loadtxt(U_DIR / 'run/blindwave/tdev1/B.tum')
    x2_tum = np.loadtxt(U_DIR / 'run/blindwave/x2v3/X2.tum')
    bag_path = U_DIR / 'bags/blindwave/data.bag'

    # Offset gt to start at origin (matching TUM world frame)
    gt_xyz = gt[:, 1:4] - gt[0, 1:4]
    pts_B  = reconstruct_map_from_bag(bag_path, U_DIR / 'run/blindwave/tdev1/B.tum', stride=14)
    pts_X2 = reconstruct_map_from_bag(bag_path, U_DIR / 'run/blindwave/x2v3/X2.tum', stride=14)

    fig, axes = plt.subplots(3, 1, figsize=(13.5, 9.6), gridspec_kw={'height_ratios': [1.0, 1.05, 1.05]})
    fig.suptitle('Gazebo 105 m Degenerate Corridor Simulation & Real 3D Point Cloud Mapping: Baseline vs. Eq-LIO+ (blindwave)',
                 fontsize=12.4, fontweight='bold', y=0.995)

    # Panel (a): Gazebo SDF World Layout + Ground Truth Path
    ax = axes[0]
    draw_world_outline(ax, boxes, cyls, fc='#CBD5E1', ec='#334155', alpha=0.95, lw=0.9, fill=True)
    ax.plot(gt_xyz[:, 0], gt_xyz[:, 1], color='#059669', lw=2.2, label='Ground-Truth Path (blindwave, ~135 m)')
    ax.scatter([gt_xyz[0,0]], [gt_xyz[0,1]], c='#2563EB', s=55, zorder=5, label='Start (Zone A)')
    ax.scatter([gt_xyz[-1,0]], [gt_xyz[-1,1]], c='#DC2626', marker='*', s=95, zorder=5, label='End (Zone C)')
    ax.text(3.0, -5.5, 'Zone A: Feature-Rich\nStart Room (26.5 x 14 m)', fontsize=8.5, fontweight='bold', color='#1E3A8A',
            bbox=dict(boxstyle='round,pad=0.25', fc='#DBEAFE', ec='#3B82F6', alpha=0.9))
    ax.text(62.0, 13.8, 'Zone B: 105 m Featureless Parallel Corridor (Width 4.4 m, Severe X-Axis Degeneracy)',
            ha='center', fontsize=8.8, fontweight='bold', color='#991B1B',
            bbox=dict(boxstyle='round,pad=0.25', fc='#FEE2E2', ec='#EF4444', alpha=0.9))
    ax.text(117.0, 27.6, 'Zone C: End Room\n(22 x 15.6 m)', ha='center', fontsize=8.5, fontweight='bold', color='#065F46',
            bbox=dict(boxstyle='round,pad=0.25', fc='#D1FAE5', ec='#10B981', alpha=0.9))
    ax.set_xlim(-14, 166); ax.set_ylim(-11, 31)
    ax.set_aspect('equal', adjustable='box')
    ax.set_ylabel('Y [m]')
    ax.set_title('(a) Gazebo Simulation World Layout (degenerate_corridor.world, VLP-16 + 200 Hz IMU)')
    ax.legend(loc='lower center', ncol=3, framealpha=0.92)

    # Panel (b): Baseline 3D Map (Severely Compressed & Ghosted!)
    ax = axes[1]
    draw_world_outline(ax, boxes, cyls, fc='none', ec='#9CA3AF', alpha=0.85, lw=0.9, fill=False)
    ax.scatter(pts_B[:, 0], pts_B[:, 1], c=pts_B[:, 2], cmap='inferno', s=0.55, alpha=0.55, vmin=-0.2, vmax=2.6, rasterized=True)
    ax.plot(b_tum[:, 1], b_tum[:, 2], color=C_B, lw=1.8, label='Baseline Trajectory (APE RMSE = 20.73 m, End Error = 34.48 m)')
    ax.plot(gt_xyz[:, 0], gt_xyz[:, 1], color='#111827', lw=1.1, ls='--', label='Ground Truth')
    ax.annotate('Severe corridor slippage:\nZone C shifted by ~34.5 m\n& walls heavily ghosted',
                xy=(149, 17), xytext=(42, 18.5),
                arrowprops=dict(arrowstyle='->', color='#B91C1C', lw=1.5),
                fontsize=8.6, fontweight='bold', color='#991B1B',
                bbox=dict(boxstyle='round,pad=0.3', fc='#FEF2F2', ec='#DC2626', alpha=0.95))
    ax.set_xlim(-14, 166); ax.set_ylim(-11, 31)
    ax.set_aspect('equal', adjustable='box')
    ax.set_ylabel('Y [m]')
    ax.set_title('(b) Original FAST-LIO2 Baseline 3D Point Cloud Map (Gray Dashed = True SDF Walls)')
    ax.legend(loc='lower center', ncol=2, framealpha=0.92)

    # Panel (c): Eq-LIO+ (X2) 3D Map (Crisp, Ghost-Free, Exact SDF Alignment!)
    ax = axes[2]
    draw_world_outline(ax, boxes, cyls, fc='none', ec='#9CA3AF', alpha=0.85, lw=0.9, fill=False)
    sc = ax.scatter(pts_X2[:, 0], pts_X2[:, 1], c=pts_X2[:, 2], cmap='viridis', s=0.55, alpha=0.62, vmin=-0.2, vmax=2.6, rasterized=True)
    ax.plot(x2_tum[:, 1], x2_tum[:, 2], color=C_X2, lw=1.9, label='Eq-LIO+ (X2) Trajectory (APE RMSE = 0.077 m, End Error = 2.1 cm, Z RMSE = 1.6 mm)')
    ax.plot(gt_xyz[:, 0], gt_xyz[:, 1], color='#111827', lw=1.0, ls='--', label='Ground Truth (overlapped)')
    ax.annotate('Crisp, ghost-free 3D map:\nZone C aligns with SDF\nwithin 2.1 cm (-99.6% err)',
                xy=(116, 18), xytext=(68, 19),
                arrowprops=dict(arrowstyle='->', color='#065F46', lw=1.5),
                fontsize=8.6, fontweight='bold', color='#065F46',
                bbox=dict(boxstyle='round,pad=0.3', fc='#ECFDF5', ec='#059669', alpha=0.95))
    ax.set_xlim(-14, 166); ax.set_ylim(-11, 31)
    ax.set_aspect('equal', adjustable='box')
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.set_title('(c) Eq-LIO+ (X2) 3D Point Cloud Map (Colored by Height Z; Exact Alignment with True SDF Walls)')
    ax.legend(loc='lower center', ncol=2, framealpha=0.92)

    plt.tight_layout(rect=[0, 0, 0.945, 0.975])
    cax = fig.add_axes([0.952, 0.06, 0.012, 0.25])
    cbar = fig.colorbar(sc, cax=cax)
    cbar.set_label('Height Z [m]', fontsize=8.5)
    plt.savefig(OUT_DIR / 'fig_gazebo_scene_and_3d_mapping.png')
    plt.close(fig)
    print('Saved fig_gazebo_scene_and_3d_mapping.png')

# ==============================================================================
# Updated FIG 1: Gazebo 5-Scenario Standard Benchmark (Baseline vs Gate vs Uncert vs Eq-LIO vs Eq-LIO+)
# ==============================================================================
def make_fig1_updated():
    fig, axes = plt.subplots(1, 3, figsize=(16.8, 4.7))
    fig.suptitle('Gazebo 105 m Degenerate Corridor Benchmark (5 Scenarios): Baseline vs. Eq-LIO+ (X2)',
                 fontsize=12.4, fontweight='bold', y=1.03)

    # (a) 5-scenario log bar chart
    ax = axes[0]
    seqs = ['std1\n(Cruise)', 'rev1\n(Reverse)', 'blindstop\n(Stop-Go)', 'blindwave\n(Var-Speed)', 'stdmix\n(Holdout)']
    vB  = [16.212, 0.535, 19.290, 20.725, 41.348]
    vF1 = [0.0361, 0.0185, 0.0580, 0.0764, 0.1319]
    vU2 = [0.0359, 0.0183, 0.0571, 0.0756, 0.1238]
    vX2 = [0.0378, 0.0170, 0.0582, 0.0766, 0.1267]

    x = np.arange(len(seqs)); w = 0.20
    b1 = ax.bar(x - 1.5*w, vB,  w, label='Baseline', color=C_B, alpha=0.88)
    ax.bar(x - 0.5*w, vF1, w, label='Gate-LIO (F1)', color=C_F1, alpha=0.85)
    ax.bar(x + 0.5*w, vU2, w, label='Uncert-LIO (U2)', color=C_U2, alpha=0.85)
    b4 = ax.bar(x + 1.5*w, vX2, w, label='Eq-LIO+ (X2, Final)', color=C_X2, alpha=0.95)
    ax.set_yscale('log'); ax.set_ylim(0.008, 350)
    ax.set_xticks(x); ax.set_xticklabels(seqs)
    ax.set_ylabel('3D Trajectory APE RMSE [m] (log)')
    ax.set_title('(a) 5-Scenario APE RMSE (-96.8% to -99.8%)')
    ax.legend(loc='upper left', ncol=2, framealpha=0.92, fontsize=7.8)
    for bar in b1:
        h = bar.get_height()
        ax.text(bar.get_x()+bar.get_width()/2, h*1.15, f'{h:.1f}' if h>=1 else f'{h:.2f}',
                ha='center', va='bottom', fontsize=7.3, fontweight='bold', color='#991B1B')
    for bar in b4:
        h = bar.get_height()
        ax.text(bar.get_x()+bar.get_width()/2, h*1.18, f'{h:.3f}',
                ha='center', va='bottom', fontsize=7.0, fontweight='bold', color='#065F46')

    # (b) blindwave instant 3D error vs time
    def err_curve(seq, gt_p, b_p, x2_p):
        gt = np.loadtxt(gt_p)
        out = []
        for p in [b_p, x2_p]:
            est = np.loadtxt(p)
            gx = np.interp(est[:,0], gt[:,0], gt[:,1])
            gy = np.interp(est[:,0], gt[:,0], gt[:,2])
            gz = np.interp(est[:,0], gt[:,0], gt[:,3])
            de = est[:,1:4] - est[0,1:4]
            dg = np.column_stack([gx,gy,gz]) - np.array([gx[0],gy[0],gz[0]])
            out.append((est[:,0]-est[0,0], np.linalg.norm(de-dg, axis=1), np.abs(de[:,2]-dg[:,2])))
        return out

    (tb, eb, zb), (tx, ex, zx) = err_curve('blindwave', U_DIR/'bags/blindwave/gt.tum',
                                           U_DIR/'run/blindwave/tdev1/B.tum', U_DIR/'run/blindwave/x2v3/X2.tum')
    ax = axes[1]
    ax.plot(tb, np.maximum(eb, 1e-3), color=C_B, lw=1.8, label='Baseline 3D Err (20.73 m)')
    ax.plot(tx, np.maximum(ex, 1e-3), color=C_X2, lw=2.0, label='Eq-LIO+ 3D Err (0.077 m)')
    ax.plot(tx, np.maximum(zx, 1e-4), color='#0EA5E9', lw=1.4, ls='--', label='Eq-LIO+ Z Err (1.6 mm)')
    ax.set_yscale('log'); ax.set_ylim(5e-4, 80)
    ax.set_xlabel('Time [s]'); ax.set_ylabel('Position Error [m] (log)')
    ax.set_title('(b) blindwave Error Evolution (2108 Frames)')
    ax.legend(loc='upper left', framealpha=0.92)

    # (c) stdmix holdout instant 3D error vs time
    (tb2, eb2, _), (tx2, ex2, zx2) = err_curve('stdmix', U_DIR/'newbags/stdmix/gt.tum',
                                               U_DIR/'run/stdmix/tdev1/B.tum', U_DIR/'run/stdmix/xdev1/X2.tum')
    ax = axes[2]
    ax.plot(tb2, np.maximum(eb2, 1e-3), color=C_B, lw=1.8, label='Baseline 3D Err (41.35 m)')
    ax.plot(tx2, np.maximum(ex2, 1e-3), color=C_X2, lw=2.0, label='Eq-LIO+ 3D Err (0.127 m)')
    ax.plot(tx2, np.maximum(zx2, 1e-4), color='#0EA5E9', lw=1.4, ls='--', label='Eq-LIO+ Z Err (1.9 mm)')
    ax.set_yscale('log'); ax.set_ylim(5e-4, 150)
    ax.set_xlabel('Time [s]'); ax.set_ylabel('Position Error [m] (log)')
    ax.set_title('(c) stdmix (Holdout) Error Evolution (2300 Frames)')
    ax.legend(loc='upper left', framealpha=0.92)

    plt.tight_layout()
    plt.savefig(OUT_DIR / 'fig1_gazebo_corridor_comparison.png')
    plt.close(fig)
    print('Updated fig1_gazebo_corridor_comparison.png')

# ==============================================================================
# Updated FIG 3: Full Ablation Ladder (U2 -> Eq-LIO -> Eq-LIO+) & Cross-Platform Safety
# ==============================================================================
def make_fig3_updated():
    fig, axes = plt.subplots(1, 2, figsize=(13.6, 4.7))
    fig.suptitle('Front-End Ablation Progression (KITTI 8-Seq Geomean) & Cross-Platform Aerial Safety (NTU VIRAL)',
                 fontsize=12.0, fontweight='bold', y=1.03)

    # (a) Ablation ladder relative to Uncert-LIO (U2 = 1.000)
    ax = axes[0]
    metrics = ['ATE RMSE\n(8-Seq Geomean)', '100m Dense Drift\n(8-Seq Geomean)']
    # Exact verified ratios:
    # Eq-LIO (R1) vs U2: ATE = 0.9400 (-6.0%), Drift100 = 0.9234 (-7.7%)
    # Eq-LIO+ (X2) vs R1: ATE = 0.8939 (-10.6%), Drift100 = 0.9287 (-7.1%)
    # Cumulative X2 vs U2: ATE = 0.9400*0.8939 = 0.8403 (-16.0%), Drift100 = 0.9234*0.9287 = 0.8576 (-14.2%)
    u2_v = [1.000, 1.000]
    r1_v = [0.940, 0.923]
    x2_v = [0.840, 0.858]

    x = np.arange(len(metrics)); w = 0.23
    b1 = ax.bar(x - w, u2_v, w, label='Uncert-LIO (U2, Ref=1.00)', color=C_U2, alpha=0.88)
    b2 = ax.bar(x,     r1_v, w, label='Eq-LIO (R1: +Fisher Eq & Clip)', color=C_R1, alpha=0.88)
    b3 = ax.bar(x + w, x2_v, w, label='Eq-LIO+ (X2: +Self-Calib & Gate)', color=C_X2, alpha=0.95)
    ax.axhline(1.0, color='#6B7280', lw=1.0, ls='--')
    ax.set_ylim(0.70, 1.12)
    ax.set_xticks(x); ax.set_xticklabels(metrics)
    ax.set_ylabel('Geometric Mean Ratio vs. Uncert-LIO (Lower is Better)')
    ax.set_title('(a) Cumulative Front-End Ablation on 8 KITTI Sequences')
    ax.legend(loc='upper right', framealpha=0.92, fontsize=8.0)
    for bars, col, deltas in [(b1, '#1E40AF', ['Ref', 'Ref']),
                              (b2, '#5B21B6', ['-6.0%', '-7.7%']),
                              (b3, '#065F46', ['-16.0%', '-14.2%'])]:
        for bar, d in zip(bars, deltas):
            h = bar.get_height()
            ax.text(bar.get_x()+bar.get_width()/2, h + 0.008, f'{h:.3f}\n({d})',
                    ha='center', va='bottom', fontsize=8.0, fontweight='bold', color=col)

    # (b) NTU VIRAL Aerial Stress Test (0 False Triggers!)
    ax = axes[1]
    aseqs = ['spms_03\n(Outdoor UAV, 381 s)', 'sbs_02\n(Indoor/Outdoor UAV, 320 s)']
    aB  = [0.3684, 0.0342]
    aF1 = [0.0850, 0.0352]
    aU2 = [0.0907, 0.0629]
    aX2 = [0.0901, 0.0335]

    xa = np.arange(len(aseqs)); wa = 0.19
    ax.bar(xa - 1.5*wa, aB,  wa, label='Baseline', color=C_B, alpha=0.88)
    ax.bar(xa - 0.5*wa, aF1, wa, label='Gate-LIO (F1)', color=C_F1, alpha=0.85)
    bu = ax.bar(xa + 0.5*wa, aU2, wa, label='Uncert-LIO (U2)', color=C_U2, alpha=0.85)
    bx = ax.bar(xa + 1.5*wa, aX2, wa, label='Eq-LIO+ (X2, 0 False Trig.)', color=C_X2, alpha=0.95)
    ax.set_ylim(0, 0.44)
    ax.set_xticks(xa); ax.set_xticklabels(aseqs)
    ax.set_ylabel('SE(3)-Aligned ATE RMSE [m]')
    ax.set_title('(b) Cross-Platform Aerial Safety (0 NHC / 0 Plane False Triggers)')
    ax.legend(loc='upper right', framealpha=0.92, fontsize=8.0)
    for bar in bx:
        h = bar.get_height()
        ax.text(bar.get_x()+bar.get_width()/2, h + 0.008, f'{h:.4f}',
                ha='center', va='bottom', fontsize=8.2, fontweight='bold', color='#065F46')
    ax.annotate('-46.8%\nvs Uncert-LIO', xy=(1 + 1.5*wa, 0.055), xytext=(1.05, 0.22),
                arrowprops=dict(arrowstyle='->', color='#065F46', lw=1.4),
                fontsize=8.3, fontweight='bold', color='#065F46', ha='center')
    ax.text(0.5, 0.36, 'Smooth-LIO: 121 false triggers\nEq-LIO+: 0 false triggers (all UAV)',
            ha='center', fontsize=8.0, color='#065F46',
            bbox=dict(boxstyle='round,pad=0.3', fc='#ECFDF5', ec='#10B981', alpha=0.92))

    plt.tight_layout()
    plt.savefig(OUT_DIR / 'fig3_ablation_and_cross_platform.png')
    plt.close(fig)
    print('Updated fig3_ablation_and_cross_platform.png')

if __name__ == '__main__':
    make_fig0()
    make_fig_sim_and_3d_map()
    make_fig1_updated()
    make_fig3_updated()
