#!/usr/bin/env python3
"""Plot quantitative mission KPIs from /tmp/lab_mission_metrics_<color>.csv."""

import argparse
import csv
import math
import os


def main() -> None:
    parser = argparse.ArgumentParser(description='Generate KPI plots from lab mission CSV.')
    parser.add_argument('csv_file', help='Path to /tmp/lab_mission_metrics_<color>.csv')
    parser.add_argument('--out-dir', default='docs/figures', help='Output folder for PNG plot')
    args = parser.parse_args()

    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise SystemExit(
            'matplotlib is required: install with `sudo apt install python3-matplotlib`'
        ) from exc

    rows = []
    with open(args.csv_file, 'r', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            rows.append({k: float(v) for k, v in row.items()})

    if not rows:
        raise SystemExit('CSV file is empty.')

    t = [r['time_s'] for r in rows]
    err_mm = [r['arm_pos_err_m'] * 1000.0 for r in rows]
    tau = [r['arm_torque_norm_nm'] for r in rows]
    dist = [r['fra2mo_beacon_dist_m'] for r in rows]
    u_norm = [r['fra2mo_u_norm'] for r in rows]
    lidar = [r['fra2mo_min_lidar_m'] for r in rows]

    rmse_mm = math.sqrt(sum(e * e for e in err_mm) / len(err_mm))
    max_tau = max(tau)
    min_lidar = min(lidar)

    os.makedirs(args.out_dir, exist_ok=True)
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.5))
    fig.suptitle(
        f'Biology Lab Automated Sample Logistics KPIs  |  Duration={t[-1]:.1f}s  |  '
        f'Arm RMSE={rmse_mm:.1f}mm  |  Max ||tau||={max_tau:.2f}Nm  |  Min LiDAR={min_lidar:.2f}m',
        fontsize=11,
        fontweight='bold',
    )

    axes[0, 0].plot(t, err_mm, color='#d62728', linewidth=1.6)
    axes[0, 0].axhline(25.0, color='gray', linestyle='--', linewidth=1.0, label='KPI Threshold (25 mm)')
    axes[0, 0].set_title('Armando Cartesian Tracking Error (Effort Control)')
    axes[0, 0].set_xlabel('Time [s]')
    axes[0, 0].set_ylabel('||e_p|| [mm]')
    axes[0, 0].grid(True, alpha=0.35)
    axes[0, 0].legend()

    axes[0, 1].plot(t, tau, color='#1f77b4', linewidth=1.6)
    axes[0, 1].set_title('Armando Joint Torque Norm ||tau||')
    axes[0, 1].set_xlabel('Time [s]')
    axes[0, 1].set_ylabel('Torque Norm [Nm]')
    axes[0, 1].grid(True, alpha=0.35)

    axes[1, 0].plot(t, dist, color='#2ca02c', linewidth=1.6, label='Beacon Distance [m]')
    axes[1, 0].plot(t, u_norm, color='#ff7f0e', linewidth=1.4, label='Pixel Offset u_norm')
    axes[1, 0].set_title('Fra2mo Vision-Based Navigation (IBVS)')
    axes[1, 0].set_xlabel('Time [s]')
    axes[1, 0].set_ylabel('Distance [m] / u_norm')
    axes[1, 0].grid(True, alpha=0.35)
    axes[1, 0].legend()

    axes[1, 1].plot(t, lidar, color='#9467bd', linewidth=1.6)
    axes[1, 1].axhline(0.15, color='red', linestyle='--', linewidth=1.0, label='Safety Clearance (0.15 m)')
    axes[1, 1].set_title('Fra2mo 2D LiDAR Minimum Obstacle Clearance')
    axes[1, 1].set_xlabel('Time [s]')
    axes[1, 1].set_ylabel('Min Range [m]')
    axes[1, 1].grid(True, alpha=0.35)
    axes[1, 1].legend()

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = os.path.join(args.out_dir, 'lab_mission_kpis.png')
    plt.savefig(out_png, dpi=180)
    print(f'Saved KPI figure to {out_png}')


if __name__ == '__main__':
    main()
