import sys                                   # Read the bag path from the command line
from pathlib import Path                     # Handle file paths in a portable way
from rosbags.highlevel import AnyReader      # Read ROS1/ROS2 bags without installing ROS

bag_path = Path(sys.argv[1])                 # First command-line argument is the bag file path

with AnyReader([bag_path]) as reader:                         # Open the bag (rosbags handles ROS1 .bag format)
    duration_s = reader.duration / 1e9                        # Bag duration is stored in nanoseconds; convert to seconds
    print(f"Duration: {duration_s:.2f} s")                    # Print how many seconds of data this bag covers
    print(f"{'Topic':<45}{'Type':<40}{'Count':>8}{'Hz':>8}")  # Print a header row for the topic table
    for conn in reader.connections:                           # Loop over every topic stored in the bag
        hz = conn.msgcount / duration_s if duration_s > 0 else 0          # Estimate the average message rate
        print(f"{conn.topic:<45}{conn.msgtype:<40}{conn.msgcount:>8}{hz:>8.1f}")  # Print topic name, type, count, and rate