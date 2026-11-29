"""Extract a rectified stereo pair from NUFR-M3F bags for DROID-SLAM's stereo mode.

Run in the `nufr` environment from the project root. Output layout:
    <out_dir>/left/<ns>.png, <out_dir>/right/<ns>.png   rectified pairs, named by the left timestamp
    <out_dir>/calib.txt                                  rectified intrinsics: fx fy cx cy (no distortion)
    <out_dir>/timestamps.txt                             left timestamps in nanoseconds, one per pair
    <out_dir>/stereo.json                                baseline, rectification matrices, pairing stats
    <out_dir>/stereo_check.png                           first pair side by side with horizontal guide lines
"""
import argparse                                   # Parse command-line options
import json                                       # Save rectification parameters and stats
from pathlib import Path                          # Handle file paths
import numpy as np                                # Matrix math and image buffers
import cv2                                        # Stereo rectification, remapping, image I/O
import yaml                                       # Read the Kalibr calibration file
from tqdm import tqdm                             # Progress bar
from rosbags.highlevel import AnyReader           # Read ROS1 bags without installing ROS


def chain_transform(calib, src, dst):             # Build the 4x4 transform mapping points from camera src to camera dst (src < dst)
    T = np.eye(4)                                 # Start from identity
    for n in range(src + 1, dst + 1):             # Walk through each neighboring pair src->src+1->...->dst
        T_n = np.array(calib[f"cam{n}"]["T_cn_cnm1"], dtype=np.float64)    # Kalibr: maps points from cam(n-1) to cam(n)
        T = T_n @ T                               # Compose: T_dst<-src = T_n<-n-1 @ ... @ T_src+1<-src
    return T                                      # 4x4 homogeneous transform


def decode_bgr8(msg):                             # Convert a sensor_msgs/Image with bgr8 encoding into an OpenCV array
    assert msg.encoding == "bgr8", msg.encoding   # The ISEC camera array publishes bgr8; stop loudly otherwise
    img = np.frombuffer(msg.data, dtype=np.uint8) # View the raw byte buffer
    return img.reshape(msg.height, msg.width, 3)  # Shape (H, W, 3); step equals width * 3 for these cameras


def stamp_ns(msg, bag_t_ns):                      # Get the sensor timestamp in nanoseconds
    t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec    # Header stamp
    return t if t != 0 else bag_t_ns              # Fall back to the recording time if the header is empty


parser = argparse.ArgumentParser(description="Extract and rectify a stereo pair for DROID-SLAM")    # Create the argument parser
parser.add_argument("--bag_dir", required=True)   # Folder with all bags of one floor
parser.add_argument("--calib", required=True)     # Path to cams_calib.yaml
parser.add_argument("--left", type=int, default=1)     # Left camera index (must be physically on the left)
parser.add_argument("--right", type=int, default=3)    # Right camera index (must be physically on the right)
parser.add_argument("--out_dir", required=True)   # Output folder
parser.add_argument("--max_dt_ms", type=float, default=5.0)    # Max timestamp difference to accept a left/right pair
args = parser.parse_args()                        # Read the options
assert args.left < args.right, "left index must be smaller: camera indices increase from left to right"    # Kalibr chain direction and physical layout

with open(args.calib) as f:                       # Open the calibration file
    calib = yaml.safe_load(f)                     # Load all camera blocks
cl, cr = calib[f"cam{args.left}"], calib[f"cam{args.right}"]    # Calibration blocks of the two cameras
for c in (cl, cr):                                # Sanity-check both cameras
    assert c["distortion_model"] == "radtan" and c["camera_model"] == "pinhole"    # OpenCV's standard model

def K_of(c):                                      # Build the 3x3 intrinsic matrix from [fx, fy, cx, cy]
    fx, fy, cx, cy = c["intrinsics"]              # Unpack intrinsics
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)    # Pinhole intrinsic matrix

K_l, K_r = K_of(cl), K_of(cr)                     # Intrinsic matrices
d_l = np.array(cl["distortion_coeffs"], dtype=np.float64)    # Left distortion [k1, k2, p1, p2]
d_r = np.array(cr["distortion_coeffs"], dtype=np.float64)    # Right distortion [k1, k2, p1, p2]
w, h = cl["resolution"]                           # Image size; Kalibr stores [width, height]
size = (w, h)                                     # OpenCV expects (width, height)

T_rl = chain_transform(calib, args.left, args.right)    # Maps points from the left camera frame to the right camera frame
R, t = T_rl[:3, :3].copy(), T_rl[:3, 3].reshape(3, 1).copy()    # OpenCV convention: p_right = R p_left + t (t as a 3x1 column)
print(f"raw left->right translation [m]: {t.ravel()}")    # Expect roughly [-0.33, 0, 0] for cam1 -> cam3

R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(    # Compute rectifying rotations and new projection matrices
    K_l, d_l, K_r, d_r, size, R, t,
    flags=cv2.CALIB_ZERO_DISPARITY,               # Same principal point in both rectified images
    alpha=0)                                      # Crop to valid pixels only, so no black borders enter the network
baseline = -P2[0, 3] / P2[0, 0]                   # Rectified baseline in meters; P2[0,3] = -fx * baseline
assert baseline > 0, "baseline is negative: the 'left' camera is not on the left"    # DROID-SLAM assumes the right camera is to the right
assert np.allclose(P1[:3, :3], P2[:3, :3]), "rectified intrinsics differ between cameras"    # DROID-SLAM uses one intrinsics vector for both
fx, fy, cx, cy = P1[0, 0], P1[1, 1], P1[0, 2], P1[1, 2]    # Shared rectified intrinsics
print(f"rectified intrinsics: fx={fx:.2f} fy={fy:.2f} cx={cx:.2f} cy={cy:.2f}")    # Report them
print(f"baseline: {baseline:.4f} m")              # Expect about 0.33 m for cam1 + cam3

map_l = cv2.initUndistortRectifyMap(K_l, d_l, R1, P1[:3, :3], size, cv2.CV_32FC1)    # Pixel lookup maps for the left camera
map_r = cv2.initUndistortRectifyMap(K_r, d_r, R2, P2[:3, :3], size, cv2.CV_32FC1)    # Pixel lookup maps for the right camera

out = Path(args.out_dir)                          # Output folder
(out / "left").mkdir(parents=True, exist_ok=True) # Folder for rectified left images
(out / "right").mkdir(parents=True, exist_ok=True)    # Folder for rectified right images
with open(out / "calib.txt", "w") as f:           # DROID-SLAM calibration file for rectified images
    f.write(f"{fx} {fy} {cx} {cy}\n")             # No distortion terms: images are already undistorted

topic_l, topic_r = cl["rostopic"], cr["rostopic"] # Image topics of the two cameras
tol = int(args.max_dt_ms * 1e6)                   # Pairing tolerance in nanoseconds
pending = {topic_l: {}, topic_r: {}}              # Unmatched images per topic, keyed by timestamp
pairs, dts, dropped = [], [], {topic_l: 0, topic_r: 0}    # Matched left timestamps, time offsets, unmatched counts
bag_paths = sorted(Path(args.bag_dir).glob("*.bag"))    # All bags, in time order thanks to timestamped names

with AnyReader(bag_paths) as reader:              # Open all bags as one stream
    conns = [c for c in reader.connections if c.topic in (topic_l, topic_r)]    # Only the two camera topics
    total = sum(c.msgcount for c in conns)        # Total messages for the progress bar
    for conn, bag_t, raw in tqdm(reader.messages(connections=conns), total=total):    # Messages arrive in recording-time order
        msg = reader.deserialize(raw, conn.msgtype)    # Decode the Image message
        t = stamp_ns(msg, bag_t)                  # Sensor timestamp
        me = conn.topic                           # This message's topic
        other = topic_r if me == topic_l else topic_l    # The other camera's topic
        match = min(pending[other], key=lambda k: abs(k - t), default=None)    # Closest waiting image from the other camera
        if match is not None and abs(match - t) <= tol:    # Close enough to form a pair
            img_o = pending[other].pop(match)     # Take the matched image out of the buffer
            img_me = decode_bgr8(msg)             # Decode this image
            t_l, img_l = (t, img_me) if me == topic_l else (match, img_o)    # Identify the left image and its timestamp
            img_r = img_o if me == topic_l else img_me    # Identify the right image
            rect_l = cv2.remap(img_l, map_l[0], map_l[1], cv2.INTER_LINEAR)    # Undistort and rectify left
            rect_r = cv2.remap(img_r, map_r[0], map_r[1], cv2.INTER_LINEAR)    # Undistort and rectify right
            name = f"{t_l:019d}.png"              # Both files share the left timestamp as their name
            cv2.imwrite(str(out / "left" / name), rect_l)     # Save left
            cv2.imwrite(str(out / "right" / name), rect_r)    # Save right
            if not pairs:                         # For the very first pair, save a visual rectification check
                check = np.hstack([rect_l, rect_r])    # Put the pair side by side
                for y in range(0, h, 40):         # Draw horizontal guide lines every 40 px
                    cv2.line(check, (0, y), (2 * w - 1, y), (0, 255, 0), 1)    # Matching features should lie on the same line
                cv2.imwrite(str(out / "stereo_check.png"), check)    # Save the check image
            pairs.append(t_l)                     # Record the pair
            dts.append(abs(match - t) / 1e6)      # Record the time offset in milliseconds
        else:                                     # No partner yet
            pending[me][t] = decode_bgr8(msg)     # Wait for the other camera's image
        for topic in pending:                     # Drop images that are too old to ever be matched (keeps memory small)
            stale = [k for k in pending[topic] if k < t - 10**9]    # Older than 1 s
            for k in stale:                       # Remove each stale image
                del pending[topic][k]             # Free memory
                dropped[topic] += 1               # Count it as unmatched

np.savetxt(out / "timestamps.txt", np.array(pairs, dtype=np.int64), fmt="%d")    # Left timestamps of all pairs
info = {                                          # Everything needed to reproduce or interpret the run
    "left_cam": args.left, "right_cam": args.right,
    "baseline_m": float(baseline),
    "rectified_intrinsics": [float(fx), float(fy), float(cx), float(cy)],
    "image_size_wh": [int(w), int(h)],
    "T_right_left": T_rl.tolist(), "R1": R1.tolist(), "R2": R2.tolist(), "P1": P1.tolist(), "P2": P2.tolist(),
    "pairs": len(pairs), "max_dt_ms": float(max(dts)) if dts else None,
    "unmatched": {k: v + len(pending[k]) for k, v in dropped.items()},
}
with open(out / "stereo.json", "w") as f:         # Save the metadata
    json.dump(info, f, indent=2)                  # Human-readable JSON
print(f"pairs: {len(pairs)}, max |dt|: {info['max_dt_ms']} ms, unmatched: {info['unmatched']}")    # Final summary