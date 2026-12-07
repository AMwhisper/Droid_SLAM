"""Run DROID-SLAM in stereo (or monocular) mode on a rectified pair produced by extract_stereo.py.

Run in the `droid` environment from the project root. Modeled on DROID-SLAM's
evaluation_scripts/test_euroc.py. DROID-SLAM's stereo mode assumes a fixed internal
baseline (0.1 in the reference code; verify with --droid_baseline), so the stereo
trajectory is rescaled by true_baseline / droid_baseline to get meters.

Output: a TUM trajectory (timestamp tx ty tz qx qy qz qw, camera-to-world, every frame), plus
<out without extension>.args.json recording every parameter, the command line, the keyframe count,
and the git commit, so each result can be traced back to its exact settings.
"""
import sys                                        # Extend the import path to reach DROID-SLAM
import json                                       # Read the baseline written by extract_stereo.py; write the run record
import subprocess                                 # Ask git for the current commit
from datetime import datetime                     # Time stamp of the run record
import argparse                                   # Parse command-line options
from pathlib import Path                          # Handle file paths
import numpy as np                                # Array math and saving the trajectory
import torch                                      # Tensors on the GPU
import torch.nn.functional as F                   # Image resizing
import cv2                                        # Image loading
from tqdm import tqdm                             # Progress bar

parser = argparse.ArgumentParser(description="DROID-SLAM stereo/mono runner for NU data", allow_abbrev=False)    # Create the argument parser; no prefix matching
parser.add_argument("--data_dir", required=True)  # Output folder of extract_stereo.py
parser.add_argument("--out", required=True)       # Path of the TUM trajectory file to write
parser.add_argument("--droid_dir", default="DROID-SLAM")    # Path to the cloned DROID-SLAM repo
parser.add_argument("--weights", default="DROID-SLAM/droid.pth")    # Pretrained weights
parser.add_argument("--mono", action="store_true")    # Use only the left camera (monocular baseline on the same images)
parser.add_argument("--stride", type=int, default=2)  # Frame stride for tracking (20 Hz -> 10 Hz, as in the EuRoC script)
parser.add_argument("--image_size", type=int, nargs=2, default=[384, 512])    # Network input size (H W); 540x720 is 4:3, so 384x512 keeps the aspect ratio
parser.add_argument("--droid_baseline", type=float, default=0.1)    # Baseline DROID-SLAM assumes internally for stereo
parser.add_argument("--reconstruction_path", default=None)  # Optional .pth with keyframe images, depths, poses (DROID-SLAM units, not rescaled)
parser.add_argument("--disable_vis", action="store_true")    # Run without the visualizer window
parser.add_argument("--show_images", action="store_true")    # Also show the input frames (left | right) in an OpenCV window while tracking
parser.add_argument("--buffer", type=int, default=512)       # Max number of keyframes kept on the GPU
parser.add_argument("--beta", type=float, default=0.3)       # Weight of translation vs rotation in frame distance
parser.add_argument("--filter_thresh", type=float, default=2.4)    # Motion threshold to accept a new frame
parser.add_argument("--warmup", type=int, default=15)        # Frames collected before initialization
parser.add_argument("--keyframe_thresh", type=float, default=3.5)  # Flow threshold for keeping a keyframe
parser.add_argument("--frontend_thresh", type=float, default=17.5) # Max flow for adding frontend edges
parser.add_argument("--frontend_window", type=int, default=20)     # Frontend sliding window size
parser.add_argument("--frontend_radius", type=int, default=2)      # Temporal neighbors always connected in the frontend
parser.add_argument("--frontend_nms", type=int, default=1)         # Edge suppression radius in the frontend
parser.add_argument("--backend_thresh", type=float, default=24.0)  # Max flow for adding backend (global BA) edges
parser.add_argument("--backend_radius", type=int, default=2)       # Temporal neighbors always connected in the backend
parser.add_argument("--backend_nms", type=int, default=2)          # Edge suppression radius in the backend
parser.add_argument("--motion_damping", type=float, default=0.5)   # Damping of the constant-velocity motion model
parser.add_argument("--upsample", action="store_true")             # Upsample depth to full resolution
parser.add_argument("--asynchronous", action="store_true")         # Run frontend and backend in parallel (non-deterministic)
parser.add_argument("--frontend_device", default="cuda")           # GPU for tracking
parser.add_argument("--backend_device", default="cuda")            # GPU for global BA
args = parser.parse_args()                        # Read the options
args.stereo = not args.mono                       # DROID-SLAM reads this flag to enable cross-camera edges
if args.reconstruction_path:                      # Full-resolution depth (disps_up) is only computed when upsampling is on
    args.upsample = True                          # Without this, the saved depth maps are all zeros

sys.path.insert(0, str(Path(args.droid_dir) / "droid_slam"))    # Make DROID-SLAM's modules importable
from droid import Droid                           # DROID-SLAM system (imported after the path is set)

data = Path(args.data_dir)                        # Rectified dataset folder
fx, fy, cx, cy = np.loadtxt(data / "calib.txt")   # Rectified intrinsics shared by both cameras
info = json.loads((data / "stereo.json").read_text())    # Metadata from the extraction step
w0, h0 = info["image_size_wh"]                    # Original rectified image size
left_files = sorted((data / "left").glob("*.png"))    # All left images; names are nanosecond timestamps
H, W = args.image_size                            # Network input height and width
assert H % 8 == 0 and W % 8 == 0, "image size must be divisible by 8"    # Feature maps are at 1/8 resolution


def image_stream(stereo, stride, show=False):     # Yield (index, images, intrinsics) the way DROID-SLAM expects
    for t, lp in enumerate(left_files[::stride]): # Walk through the (strided) left images
        imgs = [cv2.imread(str(lp))]              # Left image (BGR)
        if stereo:                                # In stereo mode, add the matching right image
            imgs.append(cv2.imread(str(data / "right" / lp.name)))    # Same file name as the left image
        if show:                                  # Display the frames being fed to DROID-SLAM
            view = np.hstack(imgs)                # Left and right side by side (just left in mono mode)
            if view.shape[1] > 1440:              # Keep the window a reasonable size
                k = 1440 / view.shape[1]          # Shrink factor
                view = cv2.resize(view, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)    # Downscale for display only
            cv2.imshow("input frames (left | right)", view)    # Same idea as demo.py's image window
            cv2.waitKey(1)                        # Let OpenCV draw the window
        images = torch.from_numpy(np.stack(imgs, 0))    # Shape (num_cams, H0, W0, 3)
        images = images.permute(0, 3, 1, 2).to("cuda:0", dtype=torch.float32)    # Shape (num_cams, 3, H0, W0) on the GPU
        images = F.interpolate(images, (H, W), mode="bilinear", align_corners=False)    # Resize to the network size
        intr = torch.tensor([fx * W / w0, fy * H / h0, cx * W / w0, cy * H / h0], device="cuda")    # Scale intrinsics to the new size
        yield stride * t, images, intr            # Index in original frame units, as in test_euroc.py


def save_reconstruction(droid, save_path):        # Same format as DROID-SLAM's demo.py, so the same tools can read it
    video = droid.video2 if hasattr(droid, "video2") else droid.video    # Asynchronous mode keeps the backend copy in video2
    n = video.counter.value                       # Number of keyframes actually used
    torch.save({                                  # Keyframe data; in stereo mode images and depths are the LEFT camera only
        "tstamps": video.tstamp[:n].cpu(),        # Keyframe indices in ORIGINAL frame units (image_stream yields stride * t)
        "images": video.images[:n].cpu(),         # (n, 3, H, W) uint8 BGR, left camera
        "disps": video.disps_up[:n].cpu(),        # (n, H, W) full-resolution inverse depth, internal units
        "poses": video.poses[:n].cpu(),           # (n, 7) world-to-camera, internal units
        "intrinsics": video.intrinsics[:n].cpu(), # (n, 4) intrinsics at 1/8 resolution
    }, save_path)                                 # Write the file
    print(f"saved reconstruction: {save_path} ({n} keyframes)")    # Report it


if __name__ == "__main__":                        # Required because DROID-SLAM spawns processes
    torch.multiprocessing.set_start_method("spawn")    # Same start method as the official scripts
    args.image_size = [H, W]                      # DROID-SLAM reads the input size from args
    print(f"mode: {'stereo' if args.stereo else 'mono'}, frames: {len(left_files)}, stride: {args.stride}")    # Report the run setup
    droid = Droid(args)                           # Build the SLAM system and load weights

    for t, images, intr in tqdm(image_stream(args.stereo, args.stride, show=args.show_images)):    # Track the strided stream
        droid.track(t, images, intrinsics=intr)   # Frontend tracking + local BA

    if args.show_images:                          # Tracking is done; close the image window
        cv2.destroyAllWindows()                   # Free the OpenCV window
    traj = droid.terminate(image_stream(stereo=False, stride=1))    # Global BA, then poses for every frame (left camera)
    traj = np.asarray(traj, dtype=np.float64)     # Shape (N, 7): tx ty tz qx qy qz qw, camera-to-world
    if args.reconstruction_path:                  # Save keyframes after global BA for point cloud / mesh export
        Path(args.reconstruction_path).parent.mkdir(parents=True, exist_ok=True)    # Make sure the folder exists
        save_reconstruction(droid, args.reconstruction_path)    # Pass --scale (baseline / droid_baseline) to the exporter for meters

    if args.stereo:                               # Convert DROID-SLAM's internal stereo scale to meters
        scale = info["baseline_m"] / args.droid_baseline    # s = b_true / b_droid
        traj[:, :3] *= scale                      # Rotations are scale-free; only translations change
        print(f"applied metric scale {scale:.4f} (baseline {info['baseline_m']:.4f} m / {args.droid_baseline})")    # Report the factor

    ts = np.array([int(p.stem) for p in left_files], dtype=np.float64) / 1e9    # Timestamps in seconds
    assert len(ts) == len(traj), f"{len(ts)} timestamps vs {len(traj)} poses"    # One pose per left image
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)    # Make sure the output folder exists
    np.savetxt(args.out, np.column_stack([ts, traj]), fmt="%.9f")    # TUM format, camera-to-world
    print(f"saved: {args.out}")                   # Report the output file

    def git(*cmd):                                # Run a git command; None if git is unavailable
        try:                                      # The run record must never crash a finished run
            return subprocess.run(["git", *cmd], capture_output=True, text=True, check=True).stdout.strip()    # Command output
        except Exception:                         # Not a repo, or git missing
            return None                           # Record it as unknown
    video = droid.video2 if hasattr(droid, "video2") else droid.video    # Same video buffer save_reconstruction uses
    record = {                                    # Everything needed to reproduce or cite this run
        "args": {k: v for k, v in vars(args).items()},    # All parameters after defaults and automatic changes (upsample, stereo)
        "argv": sys.argv,                         # Exact command line
        "keyframes": int(video.counter.value),    # Number of keyframes after global BA
        "frames": len(left_files),                # Number of input frames
        "metric_scale": float(info["baseline_m"] / args.droid_baseline) if args.stereo else None,    # Factor applied to the trajectory
        "git_commit": git("rev-parse", "HEAD"),   # Code version
        "git_dirty": bool(git("status", "--porcelain", "--", "scripts")),    # True if scripts/ had uncommitted changes
        "finished": datetime.now().isoformat(timespec="seconds"),    # When the run ended
    }
    record_path = Path(args.out).with_suffix(".args.json")    # e.g. results/nu_c1c3_stereo.args.json
    record_path.write_text(json.dumps(record, indent=2))    # Human-readable JSON
    print(f"saved: {record_path}")                # Report the run record
