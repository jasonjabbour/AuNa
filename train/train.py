import os, glob, random
import numpy as np
import matplotlib.pyplot as plt

import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import Dataset, DataLoader, random_split

DATASET_DIR = "../datasets/dataset"
DEPTH_DIR = os.path.join(DATASET_DIR, "depth")
MAX_DEPTH_M = 50.0
BATCH_SIZE = 16
EPOCHS = 20
LR = 1e-3
SAVE_DIR = "../models"

# -----------------------------
# Sweep configuration
# -----------------------------
# Now safe to use 32 and 64!
DOWNSAMPLE_SWEEP = [2, 4, 8, 16, 32, 64] 
LATENT_CHANNEL_SWEEP = [1]
MID_CH = 32
TARGET_H, TARGET_W = 720, 1280  # We will use these globals to crop in Decoder

assert os.path.isdir(DEPTH_DIR), f"Missing: {DEPTH_DIR}"
depth_files = sorted(glob.glob(os.path.join(DEPTH_DIR, "*.npy")))
print("Depth files:", len(depth_files))
assert len(depth_files) > 0, "No depth .npy files found!"


def save_loss_curves(train_losses, val_losses, save_path_png, title):
    plt.figure()
    plt.plot(train_losses, label="train")
    plt.plot(val_losses, label="val")
    plt.xlabel("epoch")
    plt.ylabel("mse")
    plt.title(title)
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.savefig(save_path_png, dpi=150)
    plt.close()


class DepthDataset(Dataset):
    def __init__(self, depth_dir, max_depth_m=100.0):
        self.paths = sorted(glob.glob(os.path.join(depth_dir, "*.npy")))
        self.max_depth_m = float(max_depth_m)

    def __len__(self):
        return len(self.paths)

    def __getitem__(self, idx):
        d = np.load(self.paths[idx]).astype(np.float32)
        d = np.nan_to_num(d, nan=self.max_depth_m, posinf=self.max_depth_m, neginf=0.0)
        d = np.clip(d, 0.0, self.max_depth_m)
        d = d / self.max_depth_m 
        x = torch.from_numpy(d).unsqueeze(0)
        return x


class DepthwiseSeparableConv(nn.Module):
    def __init__(self, in_ch, out_ch, stride=1):
        super().__init__()
        self.depthwise = nn.Conv2d(in_ch, in_ch, kernel_size=3, stride=stride, 
                                   padding=1, groups=in_ch, bias=False)
        self.pointwise = nn.Conv2d(in_ch, out_ch, kernel_size=1, bias=True)
        self.act = nn.ReLU(inplace=True)

    def forward(self, x):
        x = self.depthwise(x)
        x = self.pointwise(x)
        x = self.act(x)
        return x


class Encoder(nn.Module):
    def __init__(self, latent_channels=1, downsample_factor=4):
        super().__init__()
        self.downsample_factor = downsample_factor
        
        self.layers = nn.ModuleList()
        current_ch = 1
        
        # Initial standard conv
        self.layers.append(nn.Sequential(
            nn.Conv2d(1, 16, 3, stride=2, padding=1),
            nn.ReLU(inplace=True)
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
        # --- NEW: Dynamic Padding ---
        # Ensures input is perfectly divisible by downsample_factor
        h, w = x.shape[-2:]
        pad_h = (self.downsample_factor - (h % self.downsample_factor)) % self.downsample_factor
        pad_w = (self.downsample_factor - (w % self.downsample_factor)) % self.downsample_factor
        
        if pad_h > 0 or pad_w > 0:
            # Pad (left, right, top, bottom) with reflection (better for depth than zeros)
            x = F.pad(x, (0, pad_w, 0, pad_h), mode='reflect')
        # ----------------------------

        for layer in self.layers:
            x = layer(x)
        return self.to_latent(x)

class Decoder(nn.Module):
    def __init__(self, latent_channels=1, downsample_factor=4, mid_ch=64):
        super().__init__()
        self.downsample_factor = downsample_factor
        
        # 1. Project latent to working channels
        self.from_latent = nn.Sequential(
            nn.Conv2d(latent_channels, mid_ch, 1),
            nn.ReLU(inplace=True)
        )

        self.ups = nn.ModuleList()
        d = downsample_factor
        
        while d > 1:
            self.ups.append(nn.Sequential(
                # --- OPTIMIZATION START ---
                # Was: nn.Conv2d(mid_ch, mid_ch * 4, kernel_size=3, padding=1),
                # Now: Use DepthwiseSeparableConv to expand channels cheaply
                DepthwiseSeparableConv(mid_ch, mid_ch * 4, stride=1),
                # --------------------------
                
                nn.PixelShuffle(2),
                nn.ReLU(inplace=True)
            ))
            d //= 2

        # --- OPTIMIZATION: LIGHTWEIGHT REFINE ---
        # Removed the extra DepthwiseSeparableConv. 
        # Just collapse the 64 channels into 1 immediately.
        self.refine = nn.Sequential(
            nn.Conv2d(mid_ch, 1, kernel_size=3, padding=1),
            nn.Sigmoid() 
        )
        # ----------------------------------------

    def forward(self, z, target_h=None, target_w=None):
        x = self.from_latent(z)
        for layer in self.ups:
            x = layer(x)
        x = self.refine(x)
        
        if target_h is not None and target_w is not None:
            if x.shape[2] != target_h or x.shape[3] != target_w:
                x = x[:, :, :target_h, :target_w]
        return x


def run_epoch(loader, enc, dec, opt, device, train=True):
    enc.train(train)
    dec.train(train)

    total, count = 0.0, 0
    torch.set_grad_enabled(train)

    for x in loader:
        # Move to device and cast to (fp16) for speed
        x = x.to(device, non_blocking=True)
        
        # Capture original size for the decoder to crop later
        H, W = x.shape[-2:]

        if train:
            opt.zero_grad(set_to_none=True)
            
            z = enc(x)
            # Pass target H/W to decoder so it crops correctly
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


def tensor_mb(num_floats, dtype_bytes=4):
    return (num_floats * dtype_bytes) / (1024.0 ** 2)


if __name__ == "__main__":
    device = "cuda" if torch.cuda.is_available() else "cpu"
    print("Device:", device)

    dataset = DepthDataset(DEPTH_DIR, max_depth_m=MAX_DEPTH_M)
    print("Sample:", dataset[0].shape)

    # Split 90/10
    n = len(dataset)
    n_val = max(1, int(0.1 * n))
    n_train = n - n_val
    train_ds, val_ds = random_split(
        dataset,
        [n_train, n_val],
        generator=torch.Generator().manual_seed(42),
    )

    train_loader = DataLoader(train_ds, batch_size=BATCH_SIZE, shuffle=True, num_workers=4, pin_memory=True)
    val_loader = DataLoader(val_ds, batch_size=BATCH_SIZE, shuffle=False, num_workers=4, pin_memory=True)

    os.makedirs(SAVE_DIR, exist_ok=True)
    sweep_results = []
    
    # Calculate original size
    orig_floats = 1 * TARGET_H * TARGET_W
    orig_mb = tensor_mb(orig_floats)

    for D in DOWNSAMPLE_SWEEP:
        for LATENT_C in LATENT_CHANNEL_SWEEP:
            run_name = f"D{D}_C{LATENT_C}_FAST_LARGER_ATTEMPT6"
            print("\n" + "=" * 90)
            print(f"Starting run: {run_name}")
            print("=" * 90)

            # --- Recalculate latent size accounting for Padding ---
            # Even if input is 720, the encoder will pad it to match 'D'.
            # e.g., if D=32, 720 -> 736. Latent H = 736/32 = 23.
            pad_h = (D - (TARGET_H % D)) % D
            pad_w = (D - (TARGET_W % D)) % D
            padded_H = TARGET_H + pad_h
            padded_W = TARGET_W + pad_w
            
            h_lat = padded_H // D
            w_lat = padded_W // D
            
            latent_floats = 1 * LATENT_C * h_lat * w_lat
            latent_mb = tensor_mb(latent_floats)
            compression_x = orig_mb / max(latent_mb, 1e-12)

            print(f"[{run_name}] Original: {orig_mb:.3f} MB (1,{TARGET_H},{TARGET_W})")
            print(f"[{run_name}] Padded:   (1,{padded_H},{padded_W}) to fit D={D}")
            print(f"[{run_name}] Latent:   {latent_mb:.3f} MB (1,{LATENT_C},{h_lat},{w_lat})")
            print(f"[{run_name}] Compression: {compression_x:.2f}x")

            # Initialize models
            enc = Encoder(latent_channels=LATENT_C, downsample_factor=D).to(device)
            dec = Decoder(latent_channels=LATENT_C, downsample_factor=D, mid_ch=MID_CH).to(device)
            
            opt = torch.optim.Adam(list(enc.parameters()) + list(dec.parameters()), lr=LR)

            best_val = float("inf")
            best_epoch = -1
            train_losses, val_losses = [], []

            for ep in range(1, EPOCHS + 1):
                tr = run_epoch(train_loader, enc, dec, opt, device, train=True)
                va = run_epoch(val_loader, enc, dec, opt, device, train=False)
                train_losses.append(tr)
                val_losses.append(va)
                print(f"[{run_name}] Epoch {ep:02d} | train {tr:.6f} | val {va:.6f}")

                if va < best_val:
                    best_val = va
                    best_epoch = ep
                    # Save best model
                    torch.save(enc.state_dict(), os.path.join(SAVE_DIR, f"encoder_best_{run_name}.pth"))
                    torch.save(dec.state_dict(), os.path.join(SAVE_DIR, f"decoder_best_{run_name}.pth"))

            # Clean up
            sweep_results.append((run_name, D, LATENT_C, best_val, best_epoch, latent_mb, compression_x))
            del enc, dec, opt
            torch.cuda.empty_cache()

    # Save summary
    print("\nResults:")
    for row in sweep_results:
        print(row)