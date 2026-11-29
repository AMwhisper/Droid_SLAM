"""Diagnose WHY pixels are dropped when a DROID-SLAM reconstruction is turned into a point cloud.

Uses exactly the same rules as export_pointcloud.py, but instead of only keeping or dropping
each pixel, it records the reason. Every pixel of every keyframe falls into one category:

    no_depth       DROID-SLAM produced no usable inverse depth
    far_relative   farther than --max_depth_factor x the keyframe's median depth
    far_absolute   farther than --max_depth (only if set)
    not_covisible  valid depth, but seen by fewer than --min_consistent neighbor keyframes
    inconsistent   seen by enough neighbors, but their depths disagree by more than --rel_thresh
    kept           passes everything (same set export_pointcloud.py keeps)

Self-check: the overall "kept" percentage must match the exporter (NU mono 56.8 %, NU stereo
63.3 %, EuRoC MH01 mono 65.7 % with default settings).

Outputs in --out_dir:
    per_frame.csv          category fractions, camera position, path length per keyframe
    categories_vs_path.png stacked category fractions along the trajectory
    topdown_kept.png       camera positions colored by kept fraction (where along the loop it fails)
    texture_depth.png      categories binned by image texture (gradient) and by relative depth
    overlays/frame_XXX.png keyframe image next to a color-coded reason map

Run in the `droid` environment from the project root, e.g.
    python scripts/diagnose_depth.py --recon results/nu_c1c3_stereo.pth --scale 3.2838 --out_dir results/diag_nu_stereo
"""
import argparse                                   # Parse command-line options
import csv                                        # Write the per-frame table
from pathlib import Path                          # Handle file paths
import numpy as np                                # Array math
import cv2                                        # Image gradients and color conversion
import matplotlib                                 # Plotting
matplotlib.use("Agg")                             # Render to files without a display
import matplotlib.pyplot as plt                   # Plotting interface
from matplotlib.patches import Patch              # Legend entries for the overlay colors

CATS = ["kept", "no_depth", "far_relative", "far_absolute", "not_covisible", "inconsistent"]    # Category order everywhere
COLORS = {                                        # RGB colors used in plots and overlays
    "kept": (0.55, 0.55, 0.55), "no_depth": (0.0, 0.0, 0.0), "far_relative": (0.16, 0.35, 1.0),
    "far_absolute": (0.0, 0.78, 1.0), "not_covisible": (1.0, 0.82, 0.0), "inconsistent": (1.0, 0.16, 0.16)}
TEX_BINS = [0, 8, 16, 32, 64, 128, np.inf]        # Sobel gradient magnitude bins (0-255 grayscale input)
DEPTH_BINS = [0, 0.5, 1.0, 1.5, 2.0, 3.0, np.inf] # Depth relative to the keyframe's median depth


def quat_to_rot(q):                               # Quaternions (N, 4) in x y z w order -> rotation matrices (N, 3, 3)
    x, y, z, w = q.T                              # Split components
    return np.stack([                             # Standard formula, row by row
        1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w),
        2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w),
        2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)], axis=1).reshape(-1, 3, 3)


def load_reconstruction(path):                    # Read a demo.py-format .pth into numpy arrays
    import torch                                  # Imported here so the analysis functions can be tested without torch
    import torch.nn.functional as F               # Image resizing
    data = torch.load(path, map_location="cpu", weights_only=False)    # Load the file
    disps = data["disps"].numpy().astype(np.float64)    # (N, Hd, Wd) inverse depth
    images = data["images"].float()               # (N, 3, H, W) BGR
    if images.shape[-2:] != disps.shape[-2:]:     # Match image size to the depth maps
        images = F.interpolate(images, size=disps.shape[-2:], mode="area")    # Area averaging
    rgb = images[:, [2, 1, 0]].permute(0, 2, 3, 1).clamp(0, 255).byte().numpy()    # (N, Hd, Wd, 3) RGB uint8
    return (data["tstamps"].numpy(), rgb, disps,  # Keyframe indices, images, depths,
            data["poses"].numpy().astype(np.float64), data["intrinsics"].numpy().astype(np.float64))    # poses, intrinsics


def prepare(disps, poses, intr, scale, poses_c2w=False):    # Same geometry setup as export_pointcloud.py
    N, Hd, Wd = disps.shape                       # Sizes
    ratio = Wd / (2 * np.median(intr[:, 2]))      # cx is about half the width of the intrinsics' resolution
    cands = np.array([1 / 8, 1.0, 8.0])           # DROID-SLAM stores intrinsics at full or 1/8 resolution
    k_int = cands[np.argmin(np.abs(np.log(cands / ratio)))]    # Closest candidate
    intr = intr * k_int                           # Intrinsics at depth-map resolution
    R = quat_to_rot(poses[:, 3:])                 # Rotations
    t = poses[:, :3] * scale                      # Translations in output units
    if poses_c2w:                                 # Convert camera-to-world into world-to-camera if needed
        R, t = R.transpose(0, 2, 1), -np.einsum("nji,nj->ni", R, t)    # Inverse transform
    Z0 = np.where(disps > 1e-6, scale / np.maximum(disps, 1e-6), 0.0)    # Depth before any cap; 0 = no depth
    med = np.array([np.median(z[z > 0]) if (z > 0).any() else np.inf for z in Z0])    # Median depth per keyframe
    centers = -np.einsum("nji,nj->ni", R, t)      # Camera centers: c = -R^T t
    return intr, R, t, Z0, med, centers, k_int    # Everything the classifier needs


def classify(Z0, med, intr, R, t, neighbors=2, min_consistent=2, rel_thresh=0.05,
             max_depth_factor=3.0, max_depth=0.0, neighbor_step=1):     # Label every pixel with the reason it is kept or dropped
    N, Hd, Wd = Z0.shape                          # Sizes
    far_rel = Z0 > max_depth_factor * med[:, None, None]    # Beyond the relative cap (exporter rule 1)
    far_abs = (Z0 > max_depth) & ~far_rel if max_depth > 0 else np.zeros_like(far_rel)    # Beyond the absolute cap (rule 2)
    Z = np.where(far_rel | far_abs, 0.0, Z0)      # Capped depths, exactly what the exporter uses for every frame
    vv, uu = np.meshgrid(np.arange(Hd), np.arange(Wd), indexing="ij")    # Pixel grid
    labels = np.zeros((N, Hd, Wd), dtype=np.uint8)    # Category index per pixel
    for i in range(N):                            # Each keyframe
        fx, fy, cx, cy = intr[i]                  # Intrinsics
        z = Z[i]                                  # Capped depth map
        pc = np.stack([(uu - cx) * z / fx, (vv - cy) * z / fy, z], -1).reshape(-1, 3)    # Camera-frame points
        pw = (pc - t[i]) @ R[i]                   # World points: R^T (p_c - t)
        visible = np.zeros(Hd * Wd, dtype=int)    # Neighbors that see the point with a valid depth there
        consistent = np.zeros(Hd * Wd, dtype=int) # Neighbors whose depth also agrees
        nbrs = [i + neighbor_step * k for k in range(-neighbors, neighbors + 1)
                if k != 0 and 0 <= i + neighbor_step * k < N]    # Neighbor keyframes, every neighbor_step-th one (1 = exporter rule)
        for j in nbrs:                            # Project into each neighbor
            q = pw @ R[j].T + t[j]                # Neighbor camera frame
            ok = q[:, 2] > 1e-6                   # In front of the neighbor camera
            safe_z = np.where(ok, q[:, 2], 1.0)   # Avoid dividing by zero
            uj = np.round(intr[j, 0] * q[:, 0] / safe_z + intr[j, 2]).astype(int)    # Projected column
            vj = np.round(intr[j, 1] * q[:, 1] / safe_z + intr[j, 3]).astype(int)    # Projected row
            ok &= (uj >= 0) & (uj < Wd) & (vj >= 0) & (vj < Hd)    # Inside the neighbor image
            zj = np.zeros(Hd * Wd)                # Neighbor depth at that pixel
            zj[ok] = Z[j, vj[ok], uj[ok]]         # Look it up
            ok &= zj > 0                          # Neighbor has a valid (capped) depth there
            visible += ok                         # Count co-visibility
            consistent += ok & (np.abs(q[:, 2] - zj) < rel_thresh * np.maximum(zj, 1e-6))    # Count agreement
        need = min(min_consistent, len(nbrs))     # End frames have fewer neighbors (same as exporter)
        lab = np.full(Hd * Wd, CATS.index("kept"), dtype=np.uint8)    # Start from kept, then overwrite by priority
        valid = z.reshape(-1) > 0                 # Pixels that reach the consistency check
        lab[valid & (consistent < need)] = CATS.index("inconsistent")    # Seen but disagreeing
        lab[valid & (visible < need)] = CATS.index("not_covisible")      # Not seen by enough neighbors
        lab[far_abs[i].reshape(-1)] = CATS.index("far_absolute")         # Absolute cap
        lab[far_rel[i].reshape(-1)] = CATS.index("far_relative")         # Relative cap
        lab[(Z0[i] == 0).reshape(-1)] = CATS.index("no_depth")           # No depth at all
        labels[i] = lab.reshape(Hd, Wd)           # Store
        print(f"\rclassified keyframe {i + 1}/{N}", end="")    # Progress
    print()                                       # End the progress line
    return labels                                 # (N, Hd, Wd) category indices


def texture_map(rgb):                             # Sobel gradient magnitude of the grayscale image (0-255 input)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)    # Grayscale
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)    # Horizontal gradient
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)    # Vertical gradient
    return np.sqrt(gx ** 2 + gy ** 2)             # Gradient magnitude


def binned_fractions(values, labels, bins, mask=None):    # Category fractions inside each value bin
    idx = np.digitize(values, bins[1:-1])         # Bin index per pixel
    out = np.zeros((len(bins) - 1, len(CATS)))    # Counts per bin and category
    m = np.ones_like(labels, dtype=bool) if mask is None else mask    # Optional pixel subset
    for b in range(len(bins) - 1):                # Each bin
        sel = m & (idx == b)                      # Pixels in this bin
        out[b] = np.bincount(labels[sel], minlength=len(CATS))    # Count categories
    share = out.sum(1) / max(out.sum(), 1)        # Share of all pixels that fall in each bin
    frac = out / np.maximum(out.sum(1, keepdims=True), 1)    # Normalize rows to fractions
    return frac, share                            # (bins, cats), (bins,)


def stacked_bars(ax, frac, share, bin_labels, title, xlabel):    # Draw one stacked bar chart
    bottom = np.zeros(len(frac))                  # Running bar height
    for k, c in enumerate(CATS):                  # One color per category
        ax.bar(range(len(frac)), frac[:, k], bottom=bottom, color=COLORS[c], label=c)    # Stack segment
        bottom += frac[:, k]                      # Move up
    for b, s in enumerate(share):                 # Annotate how many pixels each bin holds
        ax.text(b, 1.01, f"{100 * s:.0f}%", ha="center", fontsize=8)    # Share above each bar
    ax.set_xticks(range(len(frac)), bin_labels, rotation=30, fontsize=8)    # Bin labels
    ax.set_ylim(0, 1.08)                          # Room for annotations
    ax.set_title(title, fontsize=10)              # Title
    ax.set_xlabel(xlabel, fontsize=9)             # Axis label
    ax.set_ylabel("fraction of pixels in bin", fontsize=9)    # Axis label


def bin_names(bins, unit=""):                     # Human-readable bin labels
    return [f"{a:g}-{b:g}{unit}" if np.isfinite(b) else f">{a:g}{unit}" for a, b in zip(bins[:-1], bins[1:])]    # e.g. "8-16"


def save_overlay(path, rgb, lab, title):          # Image next to a color-coded reason map
    over = rgb.astype(np.float32) / 255.0         # Base image in 0-1
    for k, c in enumerate(CATS):                  # Tint every dropped category
        if c == "kept":                           # Kept pixels stay as they are
            continue                              # Skip
        m = lab == k                              # Pixels of this category
        over[m] = 0.35 * over[m] + 0.65 * np.array(COLORS[c])    # Blend the category color
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6))    # Two panels
    axes[0].imshow(rgb)                           # Original keyframe
    axes[0].set_title("keyframe image", fontsize=10)    # Panel title
    axes[1].imshow(over)                          # Reason map
    axes[1].set_title(title, fontsize=10)         # Percentages per category
    for a in axes:                                # Clean axes
        a.axis("off")                             # No ticks
    handles = [Patch(color=COLORS[c], label=c) for c in CATS]    # Legend entries
    fig.legend(handles=handles, loc="lower center", ncol=len(CATS), fontsize=8)    # Shared legend
    fig.savefig(path, dpi=150, bbox_inches="tight")    # Save
    plt.close(fig)                                # Free memory


def main():                                       # Command-line entry point
    p = argparse.ArgumentParser(description="Explain why pixels are dropped in export_pointcloud.py", allow_abbrev=False)    # No silent abbreviations
    p.add_argument("--recon", required=True)      # .pth reconstruction
    p.add_argument("--out_dir", required=True)    # Output folder
    p.add_argument("--scale", type=float, default=1.0)    # Same meaning as in the exporter
    p.add_argument("--neighbors", type=int, default=2)    # Same defaults as the exporter
    p.add_argument("--min_consistent", type=int, default=2)
    p.add_argument("--rel_thresh", type=float, default=0.05)
    p.add_argument("--max_depth_factor", type=float, default=3.0)
    p.add_argument("--max_depth", type=float, default=0.0)
    p.add_argument("--poses_c2w", action="store_true")
    p.add_argument("--neighbor_step", type=int, default=1)    # Compare against keyframes i +- step*k; >1 mimics sparser keyframes (self-check only holds for 1)
    p.add_argument("--frames", type=int, nargs="*", default=None)    # Keyframes to render overlays for (default: 3 worst + 3 best)
    args = p.parse_args()                         # Read the options

    out = Path(args.out_dir)                      # Output folder
    (out / "overlays").mkdir(parents=True, exist_ok=True)    # Create it with an overlays subfolder
    tstamps, rgb, disps, poses, intr = load_reconstruction(args.recon)    # Load the reconstruction
    intr, R, t, Z0, med, centers, k_int = prepare(disps, poses, intr, args.scale, args.poses_c2w)    # Geometry
    N, Hd, Wd = Z0.shape                          # Sizes
    print(f"keyframes: {N}, depth map: {Hd}x{Wd}, intrinsics scaled by {k_int}")    # Same header as the exporter
    labels = classify(Z0, med, intr, R, t, args.neighbors, args.min_consistent,
                      args.rel_thresh, args.max_depth_factor, args.max_depth, args.neighbor_step)    # Per-pixel reasons

    per = np.stack([np.bincount(l.reshape(-1), minlength=len(CATS)) for l in labels]) / (Hd * Wd)    # (N, cats) fractions
    total = per.mean(0)                           # Overall fractions (every keyframe has the same pixel count)
    print("overall:", ", ".join(f"{c} {100 * f:.1f}%" for c, f in zip(CATS, total)))    # Summary line
    if args.neighbor_step == 1:                   # Only then do the rules match the exporter exactly
        print(f"self-check: kept {100 * total[0]:.1f}% should equal the exporter's raw points / (keyframes x H x W)")    # Validation hint
    else:                                         # Wider neighbor spacing is a diagnostic variant
        print(f"note: neighbor_step={args.neighbor_step}, so kept differs from the exporter by design")    # No self-check

    steps = np.r_[0.0, np.linalg.norm(np.diff(centers, axis=0), axis=1)]    # Distance between consecutive keyframes
    path_len = np.cumsum(steps)                   # Distance traveled up to each keyframe
    unit = "m" if args.scale != 1.0 else "units"  # Label for distances
    with open(out / "per_frame.csv", "w", newline="") as f:    # Per-keyframe table
        w = csv.writer(f)                         # CSV writer
        w.writerow(["keyframe", "tstamp", f"path_{unit}", "cx", "cy", "cz", "median_depth"] + CATS)    # Header
        for i in range(N):                        # One row per keyframe
            w.writerow([i, float(tstamps[i]), f"{path_len[i]:.3f}", *[f"{v:.3f}" for v in centers[i]],
                        f"{med[i]:.3f}", *[f"{v:.4f}" for v in per[i]]])    # Values

    fig, ax = plt.subplots(figsize=(11, 4))       # Categories along the trajectory
    ax.stackplot(path_len, per.T, colors=[COLORS[c] for c in CATS], labels=CATS)    # Stacked fractions
    ax.set_xlabel(f"distance along trajectory [{unit}]")    # Axis label
    ax.set_ylabel("fraction of keyframe pixels")  # Axis label
    ax.set_ylim(0, 1)                             # Fractions
    ax.legend(loc="upper left", bbox_to_anchor=(1.0, 1.0), fontsize=8)    # Legend outside
    fig.savefig(out / "categories_vs_path.png", dpi=200, bbox_inches="tight")    # Save
    plt.close(fig)                                # Free memory

    fig, ax = plt.subplots(figsize=(7, 7))        # Where along the loop pixels are lost
    sc = ax.scatter(centers[:, 0], centers[:, 2], c=per[:, 0], cmap="viridis", vmin=0, vmax=1, s=25)    # Top-down, colored by kept fraction
    ax.plot(centers[0, 0], centers[0, 2], "r^", ms=10, label="start")    # Start marker
    for i in range(0, N, max(1, N // 15)):        # Label some keyframes so overlays can be matched to places
        ax.annotate(str(i), (centers[i, 0], centers[i, 2]), fontsize=7)    # Keyframe index
    ax.axis("equal")                              # Undistorted shape
    ax.set_xlabel(f"x [{unit}]")                  # Axis label
    ax.set_ylabel(f"z [{unit}]")                  # Axis label
    ax.legend()                                   # Legend
    fig.colorbar(sc, label="kept fraction")       # Color scale
    fig.savefig(out / "topdown_kept.png", dpi=200, bbox_inches="tight")    # Save
    plt.close(fig)                                # Free memory

    tex = np.stack([texture_map(im) for im in rgb])    # Texture strength per pixel
    rel = np.where(Z0 > 0, Z0 / med[:, None, None], 0.0)    # Depth relative to the keyframe median
    tex_frac, tex_share = binned_fractions(tex, labels, TEX_BINS)    # Categories vs texture
    dep_frac, dep_share = binned_fractions(rel, labels, DEPTH_BINS, mask=Z0 > 0)    # Categories vs depth (pixels with depth)
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.5))    # Two charts
    stacked_bars(axes[0], tex_frac, tex_share, bin_names(TEX_BINS), "by image texture (Sobel gradient)", "gradient magnitude")    # Texture chart
    stacked_bars(axes[1], dep_frac, dep_share, bin_names(DEPTH_BINS, "x"), "by depth / keyframe median (pixels with depth)", "relative depth")    # Depth chart
    axes[1].legend(loc="upper left", bbox_to_anchor=(1.0, 1.0), fontsize=8)    # One legend
    fig.savefig(out / "texture_depth.png", dpi=200, bbox_inches="tight")    # Save
    plt.close(fig)                                # Free memory
    print("kept fraction by texture bin:", ", ".join(f"{n}: {100 * f:.0f}%" for n, f in zip(bin_names(TEX_BINS), tex_frac[:, 0])))    # Quick read
    print("kept fraction by depth bin:  ", ", ".join(f"{n}: {100 * f:.0f}%" for n, f in zip(bin_names(DEPTH_BINS, "x"), dep_frac[:, 0])))    # Quick read

    frames = args.frames                          # Requested overlay frames
    if not frames:                                # Default: the three worst and three best keyframes
        order = np.argsort(per[:, 0])             # Sort by kept fraction
        frames = sorted(set(order[:3].tolist() + order[-3:].tolist()))    # Unique indices
    for i in frames:                              # Render each overlay
        title = " | ".join(f"{c} {100 * per[i, k]:.0f}%" for k, c in enumerate(CATS) if per[i, k] >= 0.005)    # Nonzero categories
        save_overlay(out / "overlays" / f"frame_{i:03d}.png", rgb[i], labels[i], f"keyframe {i}: {title}")    # Save
    print(f"saved: {out}/per_frame.csv, categories_vs_path.png, topdown_kept.png, texture_depth.png, overlays/ ({len(frames)} frames)")    # Report


if __name__ == "__main__":                        # Run only when executed as a script
    main()                                        # Entry point