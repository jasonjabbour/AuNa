#!/usr/bin/env python3
"""
Preprocess raw LaserScan ranges into individual .npy files for training.

Converts the ranges .npy file (500 scans × 5,242,880 rays) into 500
individual .npy files of shape (4096, 1280).

Ranges-only: intensities are dropped in the sensor plugin.
5,242,880 = 4096 × 1280 (exact, no padding needed).

Memory-safe: loads one row at a time via mmap.

Usage:
    python3 train/preprocess_scans.py
    python3 train/preprocess_scans.py --input-base ../measurements/scan_data_20MB_2.5ms_TIMESTAMP
"""

import numpy as np
import os
import sys
import json
import time

# ── Configuration ─────────────────────────────────────────────────
INPUT_BASE = "../measurements/scan_data_20MB_2.5ms"  # will be set by --input-base
OUTPUT_DIR = "../datasets/scan"
TARGET_H, TARGET_W = 4096, 1280  # 4096 * 1280 = 5,242,880
TARGET_SIZE = TARGET_H * TARGET_W

for i, arg in enumerate(sys.argv):
    if arg == "--input-base" and i + 1 < len(sys.argv):
        INPUT_BASE = sys.argv[i + 1]
    if arg == "--output" and i + 1 < len(sys.argv):
        OUTPUT_DIR = sys.argv[i + 1]


def main():
    ranges_path = f"{INPUT_BASE}_ranges.npy"
    meta_path = f"{INPUT_BASE}_meta.npz"

    assert os.path.isfile(ranges_path), f"Not found: {ranges_path}"
    assert os.path.isfile(meta_path), f"Not found: {meta_path}"
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    print(f"Input:  {INPUT_BASE}_ranges.npy")
    print(f"Output: {OUTPUT_DIR}/")
    print(f"Target shape per scan: ({TARGET_H}, {TARGET_W}) = {TARGET_SIZE:,}")

    t0 = time.time()
    meta_data = np.load(meta_path, allow_pickle=True)
    metadata = json.loads(str(meta_data["metadata_json"]))
    num_scans = metadata["num_scans_collected"]
    num_samples = metadata["num_samples"]
    pad_needed = TARGET_SIZE - num_samples

    print(f"Scans: {num_scans}")
    print(f"Samples/scan: {num_samples:,}")
    print(f"Padding: {pad_needed} (should be 0 for ranges-only 20MB)")
    assert pad_needed >= 0, f"Scan has more samples ({num_samples}) than target ({TARGET_SIZE})"

    metadata["target_h"] = TARGET_H
    metadata["target_w"] = TARGET_W
    metadata["num_channels"] = 1
    metadata["pad_count"] = pad_needed
    metadata["preprocess_timestamp"] = time.strftime("%Y-%m-%d %H:%M:%S")
    with open(os.path.join(OUTPUT_DIR, "metadata.json"), "w") as f:
        json.dump(metadata, f, indent=2)

    # Memory-map the large array
    ranges = np.load(ranges_path, mmap_mode='r')

    print(f"\nExtracting {num_scans} scans (1-channel: ranges only)...")

    for i in range(num_scans):
        r = np.array(ranges[i], dtype=np.float32)

        if pad_needed > 0:
            r = np.concatenate([r, np.zeros(pad_needed, dtype=np.float32)])

        scan_2d = r.reshape(TARGET_H, TARGET_W)  # (4096, 1280)

        out_path = os.path.join(OUTPUT_DIR, f"scan_{i:04d}.npy")
        np.save(out_path, scan_2d)

        if (i + 1) % 50 == 0 or i == 0:
            print(f"  [{i+1:3d}/{num_scans}] saved {out_path} "
                  f"range=[{scan_2d.min():.3f}, {scan_2d.max():.3f}]")

    elapsed = time.time() - t0
    total_bytes = num_scans * TARGET_SIZE * 4
    print(f"\nDone: {num_scans} files, {total_bytes / 1e9:.2f} GB total, {elapsed:.1f}s wall")
    print(f"Each file: ({TARGET_H}, {TARGET_W}) = {TARGET_SIZE * 4 / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
