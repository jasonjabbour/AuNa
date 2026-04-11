#!/usr/bin/env python3
"""
Visualize collected LaserScan data for sanity checking.

Generates a 2x2 figure:
  Top-left:     Single scan as XY point cloud (Cartesian view)
  Top-right:    Temporal heatmap (all scans stacked, color = range)
  Bottom-left:  Multiple scans overlaid in XY (reveals track outline)
  Bottom-right: Range value histogram + statistics

Usage:
    python3 scripts/visualize_scans.py measurements/scan_data_20MB_5.0ms_*.npz
    python3 scripts/visualize_scans.py data.npz --save output.png --overlay-count 20
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
import json
import sys
import os


def load_scan_data(path):
    """Load .npz file and return ranges, angles, timestamps, metadata."""
    data = np.load(path, allow_pickle=True)
    ranges = data['ranges']             # (N, M) float32
    angles = data['angles']             # (M,)   float32
    timestamps = data['timestamps']     # (N,)   float64
    metadata = json.loads(str(data['metadata_json']))
    return ranges, angles, timestamps, metadata


def downsample_rays(arr, max_points=5000):
    """Subsample ray indices for plotting when M is very large."""
    M = arr.shape[-1] if arr.ndim > 1 else arr.shape[0]
    if M <= max_points:
        return arr, slice(None)
    step = M // max_points
    idx = slice(None, None, step)
    if arr.ndim == 1:
        return arr[idx], idx
    return arr[:, idx], idx


def plot_single_scan_xy(ax, ranges, angles, scan_idx, metadata):
    """Plot one scan as XY scatter (Cartesian bird's-eye view)."""
    r = ranges[scan_idx]
    a = angles

    # Downsample for plotting
    r_ds, idx = downsample_rays(r)
    a_ds = a[idx]

    # Filter out inf/nan and max-range readings for cleaner plot
    valid = np.isfinite(r_ds) & (r_ds < metadata['range_max'] * 0.99)
    x = r_ds[valid] * np.cos(a_ds[valid])
    y = r_ds[valid] * np.sin(a_ds[valid])

    ax.scatter(x, y, s=0.3, c='steelblue', alpha=0.6)
    ax.plot(0, 0, 'r^', markersize=8, label='sensor')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(f'Single Scan #{scan_idx} (XY)')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)


def plot_temporal_heatmap(ax, ranges, timestamps, metadata):
    """Heatmap: rows = scan index, cols = ray index, color = range."""
    N, M = ranges.shape
    # Downsample columns for rendering
    max_cols = 2000
    step = max(1, M // max_cols)
    r_ds = ranges[:, ::step]

    # Clip to range_max for colormap
    r_clipped = np.clip(r_ds, 0, metadata['range_max'])

    im = ax.imshow(
        r_clipped,
        aspect='auto',
        cmap='viridis',
        interpolation='nearest',
        origin='lower',
        extent=[0, M, 0, N],
    )
    plt.colorbar(im, ax=ax, label='range (m)', fraction=0.046, pad=0.04)
    ax.set_xlabel(f'ray index (of {M:,})')
    ax.set_ylabel('scan index (time)')

    # Add sim-time secondary label
    if len(timestamps) > 1:
        dt = timestamps[-1] - timestamps[0]
        ax.set_title(f'Temporal Heatmap ({dt:.1f}s sim span)')
    else:
        ax.set_title('Temporal Heatmap')


def plot_overlay_xy(ax, ranges, angles, metadata, count=20):
    """Overlay multiple scans in XY to reveal track structure."""
    N = ranges.shape[0]
    indices = np.linspace(0, N - 1, min(count, N), dtype=int)

    cmap = plt.cm.coolwarm
    for i, idx in enumerate(indices):
        r = ranges[idx]
        r_ds, ray_idx = downsample_rays(r)
        a_ds = angles[ray_idx]

        valid = np.isfinite(r_ds) & (r_ds < metadata['range_max'] * 0.99)
        x = r_ds[valid] * np.cos(a_ds[valid])
        y = r_ds[valid] * np.sin(a_ds[valid])

        color = cmap(i / max(len(indices) - 1, 1))
        ax.scatter(x, y, s=0.1, c=[color], alpha=0.4)

    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(f'Overlay of {len(indices)} Scans (XY)')
    ax.grid(True, alpha=0.3)

    # Colorbar for time
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=mcolors.Normalize(0, N - 1))
    sm.set_array([])
    cb = plt.colorbar(sm, ax=ax, fraction=0.046, pad=0.04)
    cb.set_label('scan index')


def plot_histogram(ax, ranges, metadata):
    """Histogram of range values + text statistics."""
    # Flatten a random subset for speed
    N, M = ranges.shape
    if N * M > 5_000_000:
        # Sample ~5M values
        n_scans = max(1, 5_000_000 // M)
        idx = np.random.choice(N, size=min(n_scans, N), replace=False)
        flat = ranges[idx].ravel()
    else:
        flat = ranges.ravel()

    valid = flat[np.isfinite(flat)]

    ax.hist(valid, bins=200, color='steelblue', edgecolor='none', alpha=0.8)
    ax.set_xlabel('range (m)')
    ax.set_ylabel('count')
    ax.set_title('Range Distribution')
    ax.axvline(metadata['range_max'], color='red', ls='--', lw=1, label=f"max_range={metadata['range_max']}")
    ax.legend(fontsize=8)

    # Statistics text box
    stats_text = (
        f"scans: {ranges.shape[0]}\n"
        f"rays/scan: {ranges.shape[1]:,}\n"
        f"msg size: ~{metadata.get('msg_size_bytes', 0) / 1e6:.1f} MB\n"
        f"mean: {np.nanmean(valid):.2f} m\n"
        f"std: {np.nanstd(valid):.2f} m\n"
        f"median: {np.nanmedian(valid):.2f} m\n"
        f"min: {np.nanmin(valid):.2f} m\n"
        f"max: {np.nanmax(valid):.2f} m\n"
        f"% at max_range: {100 * np.sum(valid >= metadata['range_max'] * 0.99) / len(valid):.1f}%"
    )
    ax.text(
        0.98, 0.95, stats_text,
        transform=ax.transAxes, fontsize=7, verticalalignment='top',
        horizontalalignment='right', fontfamily='monospace',
        bbox=dict(boxstyle='round,pad=0.4', facecolor='wheat', alpha=0.8))


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 visualize_scans.py <scan_data.npz> [--save output.png] [--overlay-count 20]")
        sys.exit(1)

    npz_path = sys.argv[1]
    save_path = None
    overlay_count = 20

    for i, arg in enumerate(sys.argv):
        if arg == '--save' and i + 1 < len(sys.argv):
            save_path = sys.argv[i + 1]
        if arg == '--overlay-count' and i + 1 < len(sys.argv):
            overlay_count = int(sys.argv[i + 1])

    print(f"Loading {npz_path} ...")
    ranges, angles, timestamps, metadata = load_scan_data(npz_path)
    print(f"  Shape: {ranges.shape}  ({ranges.nbytes / 1e9:.2f} GB)")
    print(f"  Samples/scan: {metadata['num_samples']:,}")
    print(f"  Angle range: [{metadata['angle_min']:.3f}, {metadata['angle_max']:.3f}] rad")
    print(f"  Range: [{metadata['range_min']:.1f}, {metadata['range_max']:.1f}] m")
    if len(timestamps) > 1:
        dt = np.diff(timestamps)
        print(f"  Scan interval: {np.mean(dt):.3f}s sim (mean), {np.std(dt):.3f}s sim (std)")
        print(f"  Sim-time span: {timestamps[-1] - timestamps[0]:.1f}s")

    # ── Create figure ─────────────────────────────────────────────
    fig, axes = plt.subplots(2, 2, figsize=(16, 14))
    fig.suptitle(
        f"LaserScan Sanity Check: {metadata['num_samples']:,} samples/scan, "
        f"{ranges.shape[0]} scans, ~{metadata.get('msg_size_bytes', 0) / 1e6:.0f} MB/msg",
        fontsize=13, fontweight='bold')

    # Pick a scan in the middle for single-scan view
    mid_idx = ranges.shape[0] // 2

    plot_single_scan_xy(axes[0, 0], ranges, angles, mid_idx, metadata)
    plot_temporal_heatmap(axes[0, 1], ranges, timestamps, metadata)
    plot_overlay_xy(axes[1, 0], ranges, angles, metadata, count=overlay_count)
    plot_histogram(axes[1, 1], ranges, metadata)

    plt.tight_layout(rect=[0, 0, 1, 0.96])

    if save_path is None:
        # Default save path: same directory as input, .png extension
        save_path = os.path.splitext(npz_path)[0] + '_viz.png'

    fig.savefig(save_path, dpi=150, bbox_inches='tight')
    print(f"\nVisualization saved to: {save_path}")

    # Try to show interactively (will fail silently on headless)
    try:
        plt.show()
    except Exception:
        pass


if __name__ == '__main__':
    main()
