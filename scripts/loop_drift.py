"""Compare closed-loop drift of several TUM-format trajectories (e.g. mono vs stereo).

Usage example:
    python scripts/loop_drift.py --traj results/nu_mono.txt results/nu_stereo.txt \
        --labels mono stereo --metric no yes --out results/nu_mono_vs_stereo.png

Trajectories must be camera-to-world with the first frame as the world origin
(true for DROID-SLAM). Camera axes: x right, y down, z forward, so the top-down view is x vs z.
"""
import argparse                                   # Parse command-line options
import numpy as np                                # Array math
import matplotlib                                 # Plotting library
matplotlib.use("Agg")                             # Render to a file, no window needed
import matplotlib.pyplot as plt                   # Plotting interface

parser = argparse.ArgumentParser(description="Loop drift metrics and top-down comparison")    # Create the argument parser
parser.add_argument("--traj", nargs="+", required=True)     # One or more TUM trajectory files
parser.add_argument("--labels", nargs="+", required=True)   # A label per trajectory
parser.add_argument("--metric", nargs="+", required=True, choices=["yes", "no"])    # Whether each trajectory is already in meters
parser.add_argument("--true_length", type=float, default=66.0)    # Approximate real path length in meters (dataset page)
parser.add_argument("--out", required=True)       # Output figure path
args = parser.parse_args()                        # Read the options
assert len(args.traj) == len(args.labels) == len(args.metric), "give one label and one metric flag per trajectory"    # Inputs must line up

fig, ax = plt.subplots(figsize=(7, 7))            # Square figure for the top-down view
print(f"{'label':<10}{'L_est':>10}{'d_est':>10}{'d/L %':>8}{'scale':>8}{'L [m]':>8}{'d [m]':>8}{'height [m]':>12}")    # Table header
for path, label, metric in zip(args.traj, args.labels, args.metric):    # Process each trajectory
    xyz = np.loadtxt(path)[:, 1:4]                # Positions tx ty tz (columns 1-3)
    L = np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()    # Path length: sum of distances between consecutive poses
    d = np.linalg.norm(xyz[-1] - xyz[0])          # Loop closure error: distance between first and last positions
    s = 1.0 if metric == "yes" else args.true_length / L    # Metric trajectories keep their scale; mono ones are scaled to the true length
    height = s * np.ptp(xyz[:, 1])                # Vertical spread (y is down); a ground robot should stay near zero
    print(f"{label:<10}{L:>10.3f}{d:>10.3f}{100 * d / L:>8.2f}{s:>8.3f}{s * L:>8.2f}{s * d:>8.2f}{height:>12.2f}")    # One table row
    ax.plot(s * xyz[:, 0], s * xyz[:, 2], lw=1.2, label=f"{label}: drift {s * d:.2f} m ({100 * d / L:.1f}%)")    # Top-down trajectory
    ax.plot(s * xyz[0, 0], s * xyz[0, 2], "g^", ms=9)    # Start marker
    ax.plot(s * xyz[-1, 0], s * xyz[-1, 2], "rs", ms=7)  # End marker

ax.set_xlabel("x [m]")                            # Horizontal axis label
ax.set_ylabel("z [m]")                            # Vertical axis label
ax.set_title("Top-down trajectories (green: start, red: end)")    # Figure title
ax.axis("equal")                                  # Same scale on both axes
ax.grid(True, alpha=0.3)                          # Light grid
ax.legend()                                       # Legend with drift numbers
fig.savefig(args.out, dpi=200, bbox_inches="tight")    # Save at slide quality
print(f"saved: {args.out}")                       # Report the output file
print("note: for metric (stereo) runs, compare L [m] with the true ~66 m path as a sanity check of the scale")    # Interpretation hint