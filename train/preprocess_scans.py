#!/usr/bin/env python3
"""
Preprocess raw LaserScan data into individual 2-channel .npy files for training.

Converts separate ranges/intensities .npy files (500 scans × 2,621,434 rays)
into 500 individual .npy files of shape (2, 2048, 1280), where:
  channel 0 = ranges
  channel 1 = intensities

Memory-safe: loads one row at a time, peak RAM ~20 MB.

Usage:
    python3 train/preprocess_scans.py
    python3 train/preprocess_scans.py --input-base ../measurements/scan_data_20MB_2.5ms_20260411_143442
"""

import numpy as np
import os
import sys
import json
import time

# ── Configuration ─────────────────────────────────────────────────
INPUT_BASE = "../measurements/scan_data_20MB_2.5ms_20260411_143442"
OUTPUT_DIR = "../datasets/scan"
TARGET_H, TARGET_W = 2048, 1280  # 2048 * 1280 = 2,621,440
TARGET_SIZE = TARGET_H * TARGET_W

for i, arg in enumerate(sys.argv):
    if arg == "--input-base" and i + 1 < len(sys.argv):
        INPUT_BASE = sys.argv[i + 1]
    if arg == "--output" and i + 1 < len(sys.argv):
        OUTPUT_DIR = sys.argv[i + 1]


def main():
    ranges_path = f"{INPUT_BASE}_ranges.npy"
    intensities_path = f"{INPUT_BASE}_intensities.npy"
    meta_path = f"{INPUT_BASE}_meta.npz"

    assert os.path.isfile(ranges_path), f"Not found: {ranges_path}"
    assert os.path.isfile(intensities_path), f"Not found: {intensities_path}"
    assert os.path.isfile(meta_path), f"Not found: {meta_path}"
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    print(f"Input:  {INPUT_BASE}_*.npy")
    print(f"Output: {OUTPUT_DIR}/")
    print(f"Target shape per scan: (2, {TARGET_H}, {TARGET_W}) = 2 × {TARGET_SIZE:,}")

    # Load metadata
    t0 = time.time()
    meta_data = np.load(meta_path, allow_pickle=True)
    metadata = json.loads(str(meta_data["metadata_json"]))
    num_scans = metadata["num_scans_collected"]
    num_samples = metadata["num_samples"]
    pad_needed = TARGET_SIZE - num_samples

    print(f"Scans: {num_scans}")
    print(f"Samples/scan: {num_samples:,}")
    print(f"Padding: {pad_needed} zeros (to reach {TARGET_SIZE:,})")
    assert pad_needed >= 0, f"Scan has more samples ({num_samples}) than target ({TARGET_SIZE})"

    # Save metadata for training scripts
    metadata["target_h"] = TARGET_H
    metadata["target_w"] = TARGET_W
    metadata["num_channels"] = 2
    metadata["pad_count"] = pad_needed
    metadata["preprocess_timestamp"] = time.strftime("%Y-%m-%d %H:%M:%S")
    with open(os.path.join(OUTPUT_DIR, "metadata.json"), "w") as f:
        json.dump(metadata, f, indent=2)

    # Memory-map the large arrays (never loads full 5 GB each)
    ranges = np.load(ranges_path, mmap_mode='r')
    intensities = np.load(intensities_path, mmap_mode='r')

    print(f"\nExtracting {num_scans} scans (2-channel: ranges + intensities)...")

    for i in range(num_scans):
        r = np.array(ranges[i], dtype=np.float32)
        it = np.array(intensities[i], dtype=np.float32)

        # Pad to target size
        if pad_needed > 0:
            r = np.concatenate([r, np.zeros(pad_needed, dtype=np.float32)])
            it = np.concatenate([it, np.zeros(pad_needed, dtype=np.float32)])

        # Stack as 2 channels and reshape to (2, H, W)
        scan_2ch = np.stack([
            r.reshape(TARGET_H, TARGET_W),
            it.reshape(TARGET_H, TARGET_W),
        ])  # (2, 2048, 1280)

        out_path = os.path.join(OUTPUT_DIR, f"scan_{i:04d}.npy")
        np.save(out_path, scan_2ch)

        if (i + 1) % 50 == 0 or i == 0:
            print(f"  [{i+1:3d}/{num_scans}] saved {out_path} "
                  f"ch0(ranges)=[{scan_2ch[0].min():.3f}, {scan_2ch[0].max():.3f}] "
                  f"ch1(intensities)=[{scan_2ch[1].min():.3f}, {scan_2ch[1].max():.3f}]")

    elapsed = time.time() - t0
    total_bytes = num_scans * 2 * TARGET_SIZE * 4
    print(f"\nDone: {num_scans} files, {total_bytes / 1e9:.2f} GB total, {elapsed:.1f}s wall")
    print(f"Each file: (2, {TARGET_H}, {TARGET_W}) = {2 * TARGET_SIZE * 4 / 1e6:.1f} MB")
    print(f"Output: {OUTPUT_DIR}/scan_0000.npy .. scan_{num_scans-1:04d}.npy")


if __name__ == "__main__":
    main()
