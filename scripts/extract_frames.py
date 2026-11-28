import argparse                                   # Parse command-line options
from pathlib import Path                          # Handle file paths
import numpy as np                                # Convert raw bytes into image arrays
import cv2                                        # Write images to disk
import yaml                                       # Read the Kalibr calibration file
from tqdm import tqdm                             # Show a progress bar
from rosbags.highlevel import AnyReader           # Read ROS1 bags without installing ROS

parser = argparse.ArgumentParser(description="Extract one camera's frames for DROID-SLAM")  # Create the argument parser
parser.add_argument("--bag_dir", required=True)   # Folder containing all .bag files of one floor
parser.add_argument("--calib", required=True)     # Path to cams_calib.yaml
parser.add_argument("--cam", default="cam2")      # Camera to extract; cam2 is the center of the array
parser.add_argument("--out_dir", required=True)   # Output folder for images, timestamps, and calib file
args = parser.parse_args()                        # Read the options from the command line

with open(args.calib) as f:                       # Open the calibration file
    calib = yaml.safe_load(f)[args.cam]           # Load only the block for the chosen camera
topic = calib["rostopic"]                         # Image topic of the chosen camera, read from the calibration
fx, fy, cx, cy = calib["intrinsics"]              # Focal lengths and principal point in pixels
k1, k2, p1, p2 = calib["distortion_coeffs"]       # Radial-tangential distortion coefficients
assert calib["distortion_model"] == "radtan"      # DROID-SLAM's demo undistorts with OpenCV radtan, so the model must match

out_dir = Path(args.out_dir)                      # Convert the output path to a Path object
img_dir = out_dir / "images"                      # Images go into a subfolder
img_dir.mkdir(parents=True, exist_ok=True)        # Create the folders if they do not exist yet

with open(out_dir / "calib.txt", "w") as f:       # Write the calibration in DROID-SLAM's one-line format
    f.write(f"{fx} {fy} {cx} {cy} {k1} {k2} {p1} {p2}\n")  # Order: fx fy cx cy k1 k2 p1 p2

bag_paths = sorted(Path(args.bag_dir).glob("*.bag"))   # Collect all bags; names start with a timestamp, so sorting gives time order
print(f"Found {len(bag_paths)} bags, topic: {topic}")  # Report what will be processed

count = 0                                                                              # Number of frames written
with AnyReader(bag_paths) as reader, open(out_dir / "timestamps.txt", "w") as ts_file:  # Open all bags as one stream plus a timestamp log
    conns = [c for c in reader.connections if c.topic == topic]                        # Keep only the chosen camera's topic
    total = sum(c.msgcount for c in conns)                                             # Total frames across all bags, for the progress bar
    for conn, bag_t_ns, rawdata in tqdm(reader.messages(connections=conns), total=total):  # Iterate over every image message in time order
        msg = reader.deserialize(rawdata, conn.msgtype)                                # Decode the raw bytes into an Image message
        assert msg.encoding == "bgr8"                                                  # We verified bgr8 earlier; stop loudly if anything differs
        img = np.frombuffer(msg.data, dtype=np.uint8)                                  # View the pixel buffer as 8-bit values
        img = img.reshape(msg.height, msg.width, 3)                                    # Reshape into height x width x 3 channels (BGR)
        t_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec                 # Sensor timestamp from the message header, in nanoseconds
        if t_ns == 0:                                                                  # Some drivers leave the header stamp empty
            t_ns = bag_t_ns                                                            # Fall back to the time the message was recorded
        cv2.imwrite(str(img_dir / f"{t_ns:019d}.png"), img)                            # Zero-padded name so alphabetical order equals time order
        ts_file.write(f"{t_ns}\n")                                                     # Log the timestamp for later trajectory evaluation
        count += 1                                                                     # Count written frames

print(f"Wrote {count} frames to {img_dir}")                                           # Final summary