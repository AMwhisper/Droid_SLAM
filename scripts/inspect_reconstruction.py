import sys                                         # Read the file path from the command line
import torch                                       # Load the .pth file saved by DROID-SLAM

data = torch.load(sys.argv[1], map_location="cpu", weights_only=False)    # Load the reconstruction onto the CPU; it may contain non-tensor objects
print(f"type: {type(data)}")                       # Show whether it is a dict, a tuple, or something else

if isinstance(data, dict):                         # Most likely case: a dictionary of named arrays
    for key, value in data.items():                # Walk through every entry
        if hasattr(value, "shape"):                # Tensors and arrays have a shape
            print(f"{key:<15} shape={tuple(value.shape)}  dtype={value.dtype}")    # Print name, shape, and data type
        else:                                      # Anything without a shape (numbers, lists, strings)
            print(f"{key:<15} {type(value)}")      # Print name and Python type
    if "poses" in data:                            # If camera poses are stored, peek at the first few rows
        print("first poses:\n", data["poses"][:3])    # Show the first three poses to identify the storage format
    if "tstamps" in data:                          # If timestamps are stored, peek at them too
        print("first tstamps:", data["tstamps"][:10])    # Show the first ten keyframe indices or timestamps