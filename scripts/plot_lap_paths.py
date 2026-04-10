#!/usr/bin/env python3
"""
Plot vehicle XY paths from lap experiment path CSVs.

Usage: python3 plot_lap_paths.py measurements/lap_experiment_TIMESTAMP.csv
"""

import csv
import os
import sys
import glob

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 plot_lap_paths.py <lap_experiment.csv>")
        sys.exit(1)

    experiment_csv = sys.argv[1]
    mdir = os.path.dirname(experiment_csv)

    # Read experiment CSV to get path files and metadata
    runs = []
    with open(experiment_csv) as f:
        reader = csv.DictReader(f)
        for row in reader:
            path_file = os.path.join(mdir, row['path_file'])
            if os.path.exists(path_file):
                runs.append({
                    'samples': int(row['output_samples']),
                    'msg_kb': int(row['msg_size_kb']),
                    'speed': float(row['max_velocity']),
                    'trial': int(row.get('trial', 1)),
                    'lap_completed': row['lap_completed'] == 'True',
                    'lap_time': row['lap_time_s'],
                    'collisions': row['collisions'],
                    'path_file': path_file,
                })

    if not runs:
        print("No path files found")
        sys.exit(1)

    # Determine grid: rows = message sizes, cols = speeds
    # Overlay all trials on the same subplot
    sizes = sorted(set(r['msg_kb'] for r in runs))
    speeds = sorted(set(r['speed'] for r in runs))
    nrows = len(sizes)
    ncols = len(speeds)
    trials = max(r['trial'] for r in runs)
    colors = ['tab:blue', 'tab:orange', 'tab:green', 'tab:red', 'tab:purple']

    fig, axes = plt.subplots(nrows, ncols, figsize=(6 * ncols, 5 * nrows))
    if nrows == 1 and ncols == 1:
        axes = [[axes]]
    elif nrows == 1:
        axes = [axes]
    elif ncols == 1:
        axes = [[ax] for ax in axes]

    fig.suptitle('Vehicle Path: Message Size × Speed', fontsize=16, y=1.02)

    for run in runs:
        row = sizes.index(run['msg_kb'])
        col = speeds.index(run['speed'])
        ax = axes[row][col]

        xs, ys = [], []
        with open(run['path_file']) as f:
            reader = csv.DictReader(f)
            for r in reader:
                xs.append(float(r['x']))
                ys.append(float(r['y']))

        c = colors[(run['trial'] - 1) % len(colors)]
        label = f"t{run['trial']}"
        ax.plot(xs, ys, linewidth=0.5, alpha=0.7, color=c, label=label)
        if xs:
            ax.plot(xs[0], ys[0], 'o', color=c, markersize=5)
            ax.plot(xs[-1], ys[-1], 'x', color=c, markersize=5)

    # Add titles with aggregated stats
    for row_i, kb in enumerate(sizes):
        for col_i, spd in enumerate(speeds):
            ax = axes[row_i][col_i]
            matching = [r for r in runs if r['msg_kb'] == kb and r['speed'] == spd]
            laps = sum(1 for r in matching if r['lap_completed'])
            times = [float(r['lap_time']) for r in matching
                     if r['lap_completed'] and r['lap_time'] != 'None']
            cols = [int(r['collisions']) for r in matching if r['collisions']]
            avg_t = f"{sum(times)/len(times):.1f}s" if times else "—"
            avg_c = f"{sum(cols)/len(cols):.0f}" if cols else "0"

            ax.set_title(f"{kb}KB @ {spd}m/s\n"
                         f"laps={laps}/{len(matching)} | avg={avg_t} | "
                         f"avg collisions={avg_c}",
                         fontsize=10)
            ax.set_xlabel('x (m)')
            ax.set_ylabel('y (m)')
            ax.set_aspect('equal')
            ax.legend(fontsize=7)
            ax.grid(True, alpha=0.3)

    plt.tight_layout()
    out_png = experiment_csv.replace('.csv', '_paths.png')
    plt.savefig(out_png, dpi=150, bbox_inches='tight')
    print(f"Saved: {out_png}")


if __name__ == '__main__':
    main()
