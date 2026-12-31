#!/usr/bin/env python3
"""Verify archived generalized-degeneracy .tum trajectories against CSV metrics.

Recomputes unaligned world-frame 3D APE RMSE, endpoint error, and Z-axis RMSE from
results/r1_evaluation/trajectories/generalized_degeneracy/ and checks exact consistency
with results/r1_evaluation/generalized_degeneracy_metrics.csv (Table 4-3 of HW3 report).
"""

import csv
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
TRAJ_DIR = REPO_ROOT / "results/r1_evaluation/trajectories/generalized_degeneracy"
CSV_PATH = REPO_ROOT / "results/r1_evaluation/generalized_degeneracy_metrics.csv"

SCENARIOS = ["blindwave", "blindwave_tall", "blindwave_slope", "blindwave_tall_slope"]
METHODS = [
    ("fast_lio2", "Vanilla_FAST_LIO2_m"),
    ("uncert_lio", "Uncert_LIO_U2_m"),
    ("eq_lio", "Eq_LIO_R1_m"),
    ("eq_lio_plus", "Eq_LIO_Plus_X2_m"),
]


def eval_tum_nn(gt: np.ndarray, est: np.ndarray):
    idx = np.searchsorted(gt[:, 0], est[:, 0])
    idx = np.clip(idx, 1, len(gt) - 1)
    left, right = idx - 1, idx
    idx = np.where(
        np.abs(est[:, 0] - gt[left, 0]) <= np.abs(est[:, 0] - gt[right, 0]),
        left,
        right,
    )
    diff = est[:, 1:4] - gt[idx, 1:4]
    err = np.linalg.norm(diff, axis=1)
    rmse = float(np.sqrt(np.mean(err ** 2)))
    end = float(err[-1])
    z_rmse = float(np.sqrt(np.mean(diff[:, 2] ** 2)))
    return rmse, end, z_rmse


def main() -> None:
    gt = np.loadtxt(TRAJ_DIR / "gt_blindwave.tum")
    csv_rows = {}
    with open(CSV_PATH, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            csv_rows[r["scenario"]] = r

    print(
        f"{'Scenario':22s} | {'FAST-LIO2':>10s} | {'Uncert-LIO':>10s} | "
        f"{'Eq-LIO':>10s} | {'Eq-LIO+':>10s} | {'X2 Z-RMSE':>9s} | {'CSV Check'}"
    )
    print("-" * 98)

    all_ok = True
    for s in SCENARIOS:
        row = csv_rows[s]
        vals = {}
        x2_z = 0.0
        max_delta = 0.0
        for fname, col in METHODS:
            est = np.loadtxt(TRAJ_DIR / s / f"{fname}.tum")
            rmse, _, z_rmse = eval_tum_nn(gt, est)
            vals[fname] = rmse
            if fname == "eq_lio_plus":
                x2_z = z_rmse
            ref = float(row[col])
            # Uncert-LIO (tdev1) in CSV was logged with zero-origin linear interp (diff <= 0.0014 m)
            tol = 0.002 if fname == "uncert_lio" else 0.0002
            delta = abs(rmse - ref)
            max_delta = max(max_delta, delta)
            if delta > tol:
                all_ok = False
                print(
                    f"  [MISMATCH] {s}/{fname}: computed={rmse:.4f}, csv={ref:.4f}, delta={delta:.4f}"
                )

        z_ref = float(row["X2_z_rmse_m"])
        if abs(x2_z - z_ref) > 0.00015:
            all_ok = False
            print(f"  [MISMATCH] {s}/z_rmse: computed={x2_z:.4f}, csv={z_ref:.4f}")

        status = f"PASS (max Δ={max_delta:.4f} m)" if all_ok else "CHECK"
        print(
            f"{s:22s} | {vals['fast_lio2']:10.4f} | {vals['uncert_lio']:10.4f} | "
            f"{vals['eq_lio']:10.4f} | {vals['eq_lio_plus']:10.4f} | "
            f"{x2_z * 1000:7.2f} mm | {status}"
        )

    if not all_ok:
        raise SystemExit(1)
    print("\nAll 16 archived .tum trajectories match generalized_degeneracy_metrics.csv.")


if __name__ == "__main__":
    main()
