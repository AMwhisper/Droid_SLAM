"""Top-down plot, loop drift, and TUM export from the keyframes of a DROID-SLAM .pth (demo.py format).

Run in the `droid` environment from the project root (needs torch to read the .pth).
Only keyframes are used, so the last keyframe can be a few seconds before the end of the sequence;
for drift from every frame, use loop_drift.py on a TUM trajectory from droid.terminate().

Example (monocular cam2 run of demo.py, stride 3):
    python scripts/plot_trajectory.py --recon results/isec_4th_floor_cam2.pth \
        --timestamps data/isec_4th_floor_cam2/timestamps.txt --stride 3 --out_prefix results/isec_4th_floor_cam2
"""
import argparse                                   # Parse command-line options
import numpy as np                                # Numerical array operations
import torch                                      # Load the DROID-SLAM reconstruction file
import matplotlib                                 # Plotting library
matplotlib.use("Agg")                             # Render to files without needing a display window
import matplotlib.pyplot as plt                   # Plotting interface

parser = argparse.ArgumentParser(description="Plot a DROID-SLAM trajectory and compute loop drift",
                                 allow_abbrev=False)    # Create the argument parser; no prefix matching of option names
parser.add_argument("--recon", required=True)     # Path to the .pth reconstruction saved by demo.py
parser.add_argument("--timestamps", required=True)    # Path to timestamps.txt written by extract_frames.py
parser.add_argument("--stride", type=int, default=3)  # Frame stride used when running demo.py (default 3)
parser.add_argument("--true_length", type=float, default=66.0)    # Approximate real path length in meters, from the dataset page
parser.add_argument("--out_prefix", required=True)    # Output path prefix for the plot and trajectory files
parser.add_argument("--title", default="ISEC 4th floor, cam2")    # Sequence name shown in the plot title
args = parser.parse_args()                        # Read the options

def quat_to_rot(qx, qy, qz, qw):                  # Convert a unit quaternion (x, y, z, w) into a 3x3 rotation matrix
    return np.array([                             # Standard quaternion-to-rotation formula
        [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],      # First row
        [2*(qx*qy + qz*qw),     1 - 2*(qx**2 + qz**2), 2*(qy*qz - qx*qw)],      # Second row
        [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx**2 + qy**2)],  # Third row
    ])

data = torch.load(args.recon, map_location="cpu", weights_only=False)    # Load the reconstruction onto the CPU
poses = data["poses"].numpy().astype(np.float64)  # World-to-camera poses, shape (N, 7): tx ty tz qx qy qz qw
kf_idx = data["tstamps"].numpy().astype(int)      # Keyframe indices in the strided image sequence

all_ts = np.loadtxt(args.timestamps, dtype=np.int64)    # Original frame timestamps in nanoseconds
kf_ns = all_ts[kf_idx * args.stride]             # Map strided indices back to original frames (nanoseconds)
last_kf_frame = int(kf_idx[-1] * args.stride)    # Original index of the last keyframe

centers = []                                      # Camera centers in the world frame
quats_wc = []                                     # Camera-to-world orientations as quaternions
for tx, ty, tz, qx, qy, qz, qw in poses:          # Loop over every keyframe pose
    R_cw = quat_to_rot(qx, qy, qz, qw)            # Rotation from world to camera
    t_cw = np.array([tx, ty, tz])                 # Translation from world to camera
    centers.append(-R_cw.T @ t_cw)                # Camera center: c_w = -R_cw^T t_cw
    quats_wc.append([-qx, -qy, -qz, qw])          # Inverse rotation = conjugate quaternion (negate the vector part)
centers = np.array(centers)                       # Shape (N, 3)
quats_wc = np.array(quats_wc)                     # Shape (N, 4)

steps = np.linalg.norm(np.diff(centers, axis=0), axis=1)    # Distance between consecutive keyframes
L = steps.sum()                                   # Estimated trajectory length (arbitrary monocular scale)
d = np.linalg.norm(centers[-1] - centers[0])      # Distance between the first and last camera centers
s = args.true_length / L                          # Scale factor that maps estimated units to meters
print(f"keyframes: {len(centers)}, last keyframe = frame {last_kf_frame} of {len(all_ts)} "
      f"({(all_ts[-1] - all_ts[last_kf_frame]) / 1e9:.2f} s before the end)")    # Drift is measured at the last keyframe, not the last frame
print(f"estimated length L: {L:.3f} (arbitrary units)")    # Raw trajectory length
print(f"loop closure error d: {d:.3f} (arbitrary units)")  # Raw start-to-end distance
print(f"drift ratio d/L: {100 * d / L:.2f} %")    # Scale-free drift as a percentage of path length
print(f"scale-corrected drift: {s * d:.2f} m (assuming {args.true_length} m path)")    # Approximate drift in meters
print(f"height range (y): {s * np.ptp(centers[:, 1]):.2f} m")    # Vertical spread; should be near zero for a ground robot

with open(f"{args.out_prefix}_traj_tum.txt", "w") as f:    # TUM format: timestamp tx ty tz qx qy qz qw (camera-to-world)
    for ns, c, q in zip(kf_ns, centers, quats_wc):    # One line per keyframe
        stamp = f"{ns // 10**9}.{ns % 10**9:09d}"    # Exact seconds from integer nanoseconds (float64 would round the last digits)
        f.write(stamp + " " + " ".join(f"{v:.9f}" for v in (*c, *q)) + "\n")    # Write the pose

fig, ax = plt.subplots(figsize=(7, 7))            # Create a square figure
ax.plot(centers[:, 0] * s, centers[:, 2] * s, "-o", ms=2, lw=1, label="DROID-SLAM keyframes")    # Top-down view: x (right) vs z (forward), in meters
ax.plot(centers[0, 0] * s, centers[0, 2] * s, "g^", ms=10, label="start")    # Mark the start position
ax.plot(centers[-1, 0] * s, centers[-1, 2] * s, "rs", ms=10, label="end")    # Mark the end position
ax.set_xlabel("x [m] (scale-corrected)")          # Label the horizontal axis
ax.set_ylabel("z [m] (scale-corrected)")          # Label the vertical axis
ax.set_title(f"{args.title} — loop drift {s * d:.2f} m ({100 * d / L:.1f}%)")    # Title with the main result
ax.axis("equal")                                  # Equal axis scaling so shapes are not distorted
ax.grid(True, alpha=0.3)                          # Light grid for readability
ax.legend()                                       # Show the legend
fig.savefig(f"{args.out_prefix}_topdown.png", dpi=200, bbox_inches="tight")    # Save the figure at slide quality
print(f"saved: {args.out_prefix}_topdown.png, {args.out_prefix}_traj_tum.txt")    # Report the output files