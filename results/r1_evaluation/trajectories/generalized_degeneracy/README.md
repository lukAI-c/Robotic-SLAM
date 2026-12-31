# Generalized Degeneracy Stress-Test Trajectories (`.tum`)

This directory archives the raw evaluated trajectory files (TUM format: `timestamp tx ty tz qx qy qz qw`) for the 4 Gazebo 105 m corridor scenarios reported in [`generalized_degeneracy_metrics.csv`](../../generalized_degeneracy_metrics.csv) and Table 4-3 of the HW3 report, all run with unified default parameters (`filter_size_surf = 0.5 m`, `filter_size_map = 0.5 m`, `cube_side_length = 1000 m`, zero `LIO_FLOOR_Z`, no output post-smoothing).

## Directory Structure

- `gt_blindwave.tum`: Shared 50 Hz P3D ground-truth trajectory in `camera_init` (MD5 `7ebeda4a844bf2d35cd9ee859c1eef9c`, 10,561 poses; identical across `blindwave`, `blindwave_tall`, `blindwave_slope`, and `blindwave_tall_slope`).
- `<scenario>/` (`blindwave`, `blindwave_tall`, `blindwave_slope`, `blindwave_tall_slope`), each containing 2,108 estimated poses per method:
  - `fast_lio2.tum` — Official **FAST-LIO2** baseline (`vanilla/V0.tum`)
  - `uncert_lio.tum` — **Uncert-LIO** (Ablation I, `tdev1/U2.tum`)
  - `eq_lio.tum` — **Eq-LIO** (Ablation II, `x2final/R1.tum`)
  - `eq_lio_plus.tum` — **Eq-LIO+** (Full `mode:=X2`, `x6eval/X4.tum`, byte-identical to final `x2smoke/X2.tum`)

## Stress-Test Bag Construction Scripts

The rosbag construction scripts that generate `blindwave_tall`, `blindwave_slope`, and `blindwave_tall_slope` from the base `blindwave` bag are organized in [`scripts/stress_tests/`](../../../../scripts/stress_tests/):

- [`make_zshift_bag.py`](../../../../scripts/stress_tests/make_zshift_bag.py): Shifts `/velodyne_points` Z by `-0.35 m` (`blindwave_tall`, simulating `+0.35 m` LiDAR height).
- [`make_slope_bag.py`](../../../../scripts/stress_tests/make_slope_bag.py): Adds 4° constant uphill gravity specific-force delta to `/imu/data` (`blindwave_slope`, 7.3 m vertical climb over 105 m).
- [`make_tall_slope_bag.py`](../../../../scripts/stress_tests/make_tall_slope_bag.py): Combines the `-0.35 m` point-cloud Z shift on top of `blindwave_slope` (`blindwave_tall_slope`).

## One-Command Verification

```bash
python3 scripts/stress_tests/verify_generalized_tum.py
```
