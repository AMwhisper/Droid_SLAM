import sys                                   # Read command-line arguments
from pathlib import Path                     # Handle file paths
import numpy as np                           # Convert raw image bytes into arrays
import cv2                                   # Save images to disk
from rosbags.highlevel import AnyReader      # Read ROS bags without ROS

bag_path = Path(sys.argv[1])                 # First argument: path to the bag file
topic = sys.argv[2]                          # Second argument: image topic to inspect

with AnyReader([bag_path]) as reader:                                         # Open the bag
    conns = [c for c in reader.connections if c.topic == topic]               # Keep only the requested image topic
    for conn, timestamp, rawdata in reader.messages(connections=conns):       # Iterate over messages on that topic
        msg = reader.deserialize(rawdata, conn.msgtype)                       # Decode the raw bytes into an Image message
        print(f"encoding: {msg.encoding}")                                    # Print the pixel encoding (e.g. mono8, rgb8, bayer_rggb8)
        print(f"size: {msg.width} x {msg.height}, step: {msg.step}")          # Print image width, height, and bytes per row
        img = np.frombuffer(msg.data, dtype=np.uint8)                         # Interpret the raw buffer as 8-bit values
        img = img.reshape(msg.height, msg.step)                               # Reshape into rows using the row stride
        out_name = topic.strip("/").replace("/", "_") + ".png"                # Build an output file name from the topic name
        cv2.imwrite(out_name, img)                                            # Save the raw view so we can look at it
        print(f"saved: {out_name}")                                           # Tell the user where the sample image went
        break                                                                 # Only inspect the first message