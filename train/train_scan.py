#!/usr/bin/env python3
"""
Train a 2D convolutional autoencoder for LaserScan compression.

Input: 2-channel (ranges + intensities) reshaped as (2, 2048, 1280).
Full 20MB LaserScan → latent ~1.25 MB → reconstructed 20MB LaserScan.

Encoder: stride-2 conv layers to downsample spatially.
Decoder (V4): all conv at latent resolution, single bilinear upsample to output.
  This avoids expensive full-resolution convolutions (~1-2 ms decode vs ~13 ms).

Usage:
    cd train && python3 train_scan.py
"""

import os
import glob
import time

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import Dataset, DataLoader, random_split

# ── Configuration ─────────────────────────────────────────────────
DATASET_DIR = "../datasets/scan"
SAVE_DIR = "../models/scan"
MAX_RANGE = 5.0          # FTG's max_range — normalize ranges to [0, 1]
MAX_INTENSITY = 1.0      # intensities are all 0.0 in current data, but keep general
BATCH_SIZE = 4
EPOCHS = 50
LR = 1e-3
IN_CHANNELS = 2          # channel 0: ranges, channel 1: intensities
TARGET_H, TARGET_W = 2048, 1280

DOWNSAMPLE_SWEEP = [4, 8, 16, 32, 64]
LATENT_CHANNEL_SWEEP = [2]   # 2 latent channels to match 2 input channels
MID_CH = 32

assert os.path.isdir(DATASET_DIR), f"Missing: {DATASET_DIR}"
scan_files = sorted(glob.glob(os.path.join(DATASET_DIR, "*.npy")))
print(f"Scan files: {len(scan_files)}")
assert len(scan_files) > 0, "No .npy files found!"


# ── Dataset ───────────────────────────────────────────────────────
class ScanDataset(Dataset):
    """Loads 2-channel .npy scan files (ranges + intensities), normalizes to [0, 1]."""

    def __init__(self, scan_dir, max_range=5.0, max_intensity=1.0):
        self.paths = sorted(glob.glob(os.path.join(scan_dir, "*.npy")))
        self.max_range = float(max_range)
        self.max_intensity = float(max_intensity)

    def __len__(self):
        return len(self.paths)

    def __getitem__(self, idx):
        d = np.load(self.paths[idx]).astype(np.float32)  # (2, 2048, 1280)
        # Normalize each channel to [0, 1]
        d[0] = np.clip(d[0], 0.0, self.max_range) / self.max_range
        d[1] = np.clip(d[1], 0.0, self.max_intensity) / self.max_intensity
        return torch.from_numpy(d)  # (2, 2048, 1280)


# ── Architecture ──────────────────────────────────────────────────
class DepthwiseSeparableConv(nn.Module):
    def __init__(self, in_ch, out_ch, stride=1):
        super().__init__()
        self.depthwise = nn.Conv2d(
            in_ch, in_ch, kernel_size=3, stride=stride,
            padding=1, groups=in_ch, bias=False,
        )
        self.pointwise = nn.Conv2d(in_ch, out_ch, kernel_size=1, bias=True)
        self.act = nn.ReLU(inplace=True)

    def forward(self, x):
        return self.act(self.pointwise(self.depthwise(x)))


class Encoder(nn.Module):
    def __init__(self, in_channels=2, latent_channels=2, downsample_factor=4):
        super().__init__()
        self.downsample_factor = downsample_factor

        self.layers = nn.ModuleList()
        self.layers.append(nn.Sequential(
            nn.Conv2d(in_channels, 16, 3, stride=2, padding=1),
            nn.ReLU(inplace=True),
        ))
        current_ch = 16
        d = downsample_factor // 2

        while d > 1:
            next_ch = min(current_ch * 2, 128)
            self.layers.append(DepthwiseSeparableConv(current_ch, next_ch, stride=2))
            current_ch = next_ch
            d //= 2

        self.to_latent = nn.Conv2d(current_ch, latent_channels, kernel_size=1)

    def forward(self, x):
        h, w = x.shape[-2:]
        D = self.downsample_factor
        pad_h = (D - (h % D)) % D
        pad_w = (D - (w % D)) % D
        if pad_h > 0 or pad_w > 0:
            x = F.pad(x, (0, pad_w, 0, pad_h), mode="reflect")

        for layer in self.layers:
            x = layer(x)
        return self.to_latent(x)


class Decoder(nn.Module):
    """V4: All conv at latent resolution, single bilinear upsample to output.
    Decode latency ~1-2 ms vs ~13 ms for PixelShuffle decoder."""

    def __init__(self, latent_channels=2, out_channels=2, mid_ch=32):
        super().__init__()
        self.process = nn.Sequential(
            nn.Conv2d(latent_channels, mid_ch, 3, padding=1),
            nn.ReLU(inplace=True),
            nn.Conv2d(mid_ch, mid_ch, 3, padding=1),
            nn.ReLU(inplace=True),
            nn.Conv2d(mid_ch, out_channels, 3, padding=1),
            nn.Sigmoid(),
        )

    def forward(self, z, target_h=None, target_w=None):
        x = self.process(z)
        if target_h and target_w:
            x = F.interpolate(x, size=(target_h, target_w),
                              mode='bilinear', align_corners=False)
        return x


# ── Training loop ─────────────────────────────────────────────────
def run_epoch(loader, enc, dec, opt, device, train=True):
    enc.train(train)
    dec.train(train)

    total, count = 0.0, 0
    torch.set_grad_enabled(train)

    for x in loader:
        x = x.to(device, non_blocking=True)
        H, W = x.shape[-2:]

        if train:
            opt.zero_grad(set_to_none=True)
            z = enc(x)
            xhat = dec(z, target_h=H, target_w=W)
            loss = F.mse_loss(xhat, x)
            loss.backward()
            opt.step()
        else:
            with torch.no_grad():
                z = enc(x)
                xhat = dec(z, target_h=H, target_w=W)
                loss = F.mse_loss(xhat, x)

        total += float(loss.item()) * x.size(0)
        count += x.size(0)

    torch.set_grad_enabled(True)
    return total / max(count, 1)


def save_loss_curves(train_losses, val_losses, save_path, title):
    plt.figure()
    plt.plot(train_losses, label="train")
    plt.plot(val_losses, label="val")
    plt.xlabel("epoch")
    plt.ylabel("MSE")
    plt.title(title)
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(save_path, dpi=150)
    plt.close()


def benchmark_latency(enc, dec, device, num_runs=100):
    """Measure encode+decode inference latency."""
    enc.eval()
    dec.eval()
    dummy = torch.randn(1, IN_CHANNELS, TARGET_H, TARGET_W, device=device)

    # Warmup
    with torch.no_grad():
        for _ in range(10):
            z = enc(dummy)
            _ = dec(z, target_h=TARGET_H, target_w=TARGET_W)
    torch.cuda.synchronize()

    # Warmed measurement
    times_warm = []
    with torch.no_grad():
        for _ in range(num_runs):
            torch.cuda.synchronize()
            t0 = time.perf_counter()
            z = enc(dummy)
            xhat = dec(z, target_h=TARGET_H, target_w=TARGET_W)
            torch.cuda.synchronize()
            times_warm.append((time.perf_counter() - t0) * 1000)

    # ROS2 pattern: 1 Hz with GPU idle between calls
    times_ros2 = []
    for _ in range(5):
        time.sleep(1.0)
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        with torch.no_grad():
            z = enc(dummy)
            xhat = dec(z, target_h=TARGET_H, target_w=TARGET_W)
        torch.cuda.synchronize()
        times_ros2.append((time.perf_counter() - t0) * 1000)

    warm = np.array(times_warm)
    ros2 = np.array(times_ros2)
    return {
        "warm_mean_ms": float(np.mean(warm)),
        "warm_p99_ms": float(np.percentile(warm, 99)),
        "ros2_mean_ms": float(np.mean(ros2)),
        "ros2_max_ms": float(np.max(ros2)),
    }


def tensor_mb(num_floats, dtype_bytes=4):
    return (num_floats * dtype_bytes) / (1024.0 ** 2)


# ── Main sweep ────────────────────────────────────────────────────
if __name__ == "__main__":
    device = "cuda" if torch.cuda.is_available() else "cpu"
    print(f"Device: {device}")

    dataset = ScanDataset(DATASET_DIR, max_range=MAX_RANGE, max_intensity=MAX_INTENSITY)
    print(f"Sample shape: {dataset[0].shape}")

    n = len(dataset)
    n_val = max(1, int(0.1 * n))
    n_train = n - n_val
    train_ds, val_ds = random_split(
        dataset, [n_train, n_val],
        generator=torch.Generator().manual_seed(42),
    )

    train_loader = DataLoader(
        train_ds, batch_size=BATCH_SIZE, shuffle=True,
        num_workers=2, pin_memory=True,
    )
    val_loader = DataLoader(
        val_ds, batch_size=BATCH_SIZE, shuffle=False,
        num_workers=2, pin_memory=True,
    )

    os.makedirs(SAVE_DIR, exist_ok=True)
    sweep_results = []

    orig_floats = IN_CHANNELS * TARGET_H * TARGET_W
    orig_mb = tensor_mb(orig_floats)

    for D in DOWNSAMPLE_SWEEP:
        for LATENT_C in LATENT_CHANNEL_SWEEP:
            run_name = f"scan_D{D}_C{LATENT_C}"
            print("\n" + "=" * 80)
            print(f"Starting run: {run_name}")
            print("=" * 80)

            # Latent size
            pad_h = (D - (TARGET_H % D)) % D
            pad_w = (D - (TARGET_W % D)) % D
            padded_H = TARGET_H + pad_h
            padded_W = TARGET_W + pad_w
            h_lat = padded_H // D
            w_lat = padded_W // D

            latent_floats = LATENT_C * h_lat * w_lat
            latent_mb = tensor_mb(latent_floats)
            compression_x = orig_mb / max(latent_mb, 1e-12)

            print(f"  Original:    {orig_mb:.3f} MB ({IN_CHANNELS}, {TARGET_H}, {TARGET_W})")
            print(f"  Latent:      {latent_mb:.4f} MB ({LATENT_C}, {h_lat}, {w_lat})")
            print(f"  Compression: {compression_x:.1f}x")

            enc = Encoder(in_channels=IN_CHANNELS, latent_channels=LATENT_C,
                          downsample_factor=D).to(device)
            dec = Decoder(latent_channels=LATENT_C, out_channels=IN_CHANNELS,
                          mid_ch=MID_CH).to(device)

            n_params = sum(p.numel() for p in enc.parameters()) + \
                       sum(p.numel() for p in dec.parameters())
            print(f"  Parameters:  {n_params:,}")

            opt = torch.optim.Adam(
                list(enc.parameters()) + list(dec.parameters()), lr=LR,
            )
            scheduler = torch.optim.lr_scheduler.ReduceLROnPlateau(
                opt, patience=5, factor=0.5,
            )

            best_val = float("inf")
            best_epoch = -1
            train_losses, val_losses = [], []

            t_start = time.time()
            for ep in range(1, EPOCHS + 1):
                tr = run_epoch(train_loader, enc, dec, opt, device, train=True)
                va = run_epoch(val_loader, enc, dec, opt, device, train=False)
                train_losses.append(tr)
                val_losses.append(va)
                scheduler.step(va)

                print(f"  [{run_name}] Epoch {ep:02d}/{EPOCHS} | "
                      f"train {tr:.6f} | val {va:.6f} | "
                      f"lr {opt.param_groups[0]['lr']:.1e}")

                if va < best_val:
                    best_val = va
                    best_epoch = ep
                    torch.save(enc.state_dict(),
                               os.path.join(SAVE_DIR, f"encoder_best_{run_name}.pth"))
                    torch.save(dec.state_dict(),
                               os.path.join(SAVE_DIR, f"decoder_best_{run_name}.pth"))

            train_time = time.time() - t_start

            save_loss_curves(
                train_losses, val_losses,
                os.path.join(SAVE_DIR, f"loss_{run_name}.png"),
                f"{run_name} — {compression_x:.0f}x compression",
            )

            latency = benchmark_latency(enc, dec, device)
            print(f"  Latency (warm):  {latency['warm_mean_ms']:.2f} ms "
                  f"(p99: {latency['warm_p99_ms']:.2f})")
            print(f"  Latency (ROS2):  {latency['ros2_mean_ms']:.2f} ms "
                  f"(max: {latency['ros2_max_ms']:.2f})")

            sweep_results.append({
                "run_name": run_name,
                "D": D,
                "latent_ch": LATENT_C,
                "latent_shape": f"({LATENT_C},{h_lat},{w_lat})",
                "latent_kb": round(latent_mb * 1024, 1),
                "compression_x": round(compression_x, 1),
                "best_val_mse": best_val,
                "best_epoch": best_epoch,
                "params": n_params,
                "train_time_s": round(train_time, 1),
                **latency,
            })

            del enc, dec, opt, scheduler
            torch.cuda.empty_cache()

    # ── Summary ───────────────────────────────────────────────────
    print("\n" + "=" * 100)
    print("SWEEP RESULTS (2-channel: ranges + intensities, V4 decoder)")
    print("=" * 100)
    print(f"{'Config':<18} {'Comp':<8} {'Latent':<12} {'Val MSE':<12} "
          f"{'Warm (ms)':<12} {'ROS2 (ms)':<12} {'Params':<10}")
    print("-" * 100)
    for r in sweep_results:
        print(f"{r['run_name']:<18} {r['compression_x']:<8.0f}x "
              f"{r['latent_kb']:<12.1f}KB {r['best_val_mse']:<12.6f} "
              f"{r['warm_mean_ms']:<12.2f} {r['ros2_mean_ms']:<12.2f} "
              f"{r['params']:<10,}")

    import json
    with open(os.path.join(SAVE_DIR, "sweep_results.json"), "w") as f:
        json.dump(sweep_results, f, indent=2)
    print(f"\nResults saved to {SAVE_DIR}/sweep_results.json")
