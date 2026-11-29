"""Sanity check of Open3D TSDF fusion on a synthetic slanted plane (README pitfalls 25-26).

Run in the `droid` environment from the project root:
    python scripts/debug/tsdf_sanity.py
With Open3D 0.20 the legacy ScalableTSDFVolume returns 0 points for voxels <= ~0.05,
while the tensor VoxelBlockGrid works at every voxel size.
"""
import argparse                                   # Parse command-line options
import numpy as np                                # Array math
import open3d as o3d                              # TSDF volumes
import open3d.core as o3c                         # Tensor API

parser = argparse.ArgumentParser(description="Compare legacy and tensor TSDF fusion on a synthetic plane")    # Create the parser
parser.add_argument("--voxels", type=float, nargs="+", default=[0.005, 0.02, 0.05, 0.07, 0.1])    # Voxel sizes to test
args = parser.parse_args()                        # Read the options

H, W = 384, 512                                   # Image size used by our DROID-SLAM runs
fx = fy = 400.0                                   # Synthetic focal length
cx, cy = W / 2, H / 2                             # Principal point at the image center
_, xx = np.mgrid[0:H, 0:W]                        # Column index of every pixel
depth = (1.0 + 0.002 * xx).astype(np.float32)     # Slanted plane, depth 1.0 to ~2.0 scene units
rgb = np.full((H, W, 3), 100, np.uint8)           # Uniform gray color

rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(    # Legacy RGB-D image, depth already in scene units
    o3d.geometry.Image(rgb), o3d.geometry.Image(depth), depth_scale=1.0, depth_trunc=10.0, convert_rgb_to_intensity=False)
K_legacy = o3d.camera.PinholeCameraIntrinsic(W, H, fx, fy, cx, cy)    # Legacy intrinsics
dev = o3c.Device("CUDA:0" if o3c.cuda.is_available() else "CPU:0")    # Device for the tensor API
K = o3c.Tensor(K_legacy.intrinsic_matrix, o3c.float64)    # 3x3 intrinsics tensor
T = o3c.Tensor(np.eye(4), o3c.float64)            # Camera at the world origin
dimg = o3d.t.geometry.Image(o3c.Tensor(depth)).to(dev)    # Float depth image
cimg = o3d.t.geometry.Image(o3c.Tensor(rgb.astype(np.float32) / 255.0)).to(dev)    # Float color image

print(f"{'voxel':>7} {'legacy points':>14} {'tensor points':>14}")    # Table header
for v in args.voxels:                             # Test each voxel size
    vol = o3d.pipelines.integration.ScalableTSDFVolume(    # Legacy sparse TSDF
        voxel_length=v, sdf_trunc=4 * v, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
    vol.integrate(rgbd, K_legacy, np.eye(4))      # Fuse the single frame
    n_legacy = len(vol.extract_point_cloud().points)    # Surface points from the legacy volume
    vbg = o3d.t.geometry.VoxelBlockGrid(("tsdf", "weight", "color"), (o3c.float32, o3c.float32, o3c.float32),
                                        ((1), (1), (3)), v, 8, 100000, dev)    # Tensor voxel-block grid
    blocks = vbg.compute_unique_block_coordinates(dimg, K, T, 1.0, 10.0, 4.0)    # Blocks touched by the plane
    vbg.integrate(blocks, dimg, cimg, K, T, 1.0, 10.0, 4.0)    # Fuse the single frame
    n_tensor = vbg.extract_point_cloud(weight_threshold=0.5).point.positions.shape[0]    # Surface points (weight 1 after one frame)
    print(f"{v:>7.3f} {n_legacy:>14d} {n_tensor:>14d}")    # One row per voxel size
