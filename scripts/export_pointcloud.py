"""Turn a DROID-SLAM reconstruction (.pth) into a clean colored point cloud and an optional Poisson mesh.

Run in the `droid` environment from the project root (needs torch to read the .pth, plus open3d).
Saved poses are world-to-camera [tx ty tz qx qy qz qw]; saved disps are inverse depths.

Example (monocular reconstruction from demo.py):
    python scripts/export_pointcloud.py --recon results/isec_4th_floor_cam2.pth \
        --out_prefix results/isec_4th_floor_cam2 --mesh --view
For a stereo reconstruction, pass --scale <baseline / 0.1> to get meters.
"""
import argparse                                   # Parse command-line options
import numpy as np                                # Array math
import torch                                      # Load the .pth file and resize images
import torch.nn.functional as F                   # Image resizing
import open3d as o3d                              # Point clouds, meshing, and viewing

parser = argparse.ArgumentParser(description="Export a filtered point cloud / Poisson mesh from a DROID-SLAM reconstruction",
                                 allow_abbrev=False)    # No prefix matching: "--max_depth" must not silently mean "--max_depth_factor"
parser.add_argument("--recon", required=True)     # Path to the .pth reconstruction
parser.add_argument("--out_prefix", required=True)    # Prefix for output .ply files
parser.add_argument("--scale", type=float, default=1.0)    # Multiply depths and translations (1 for mono, b/0.1 for stereo)
parser.add_argument("--neighbors", type=int, default=2)    # Check consistency against keyframes i-k..i+k
parser.add_argument("--min_consistent", type=int, default=2)    # Minimum number of consistent neighbors to keep a point
parser.add_argument("--rel_thresh", type=float, default=0.05)   # Relative depth tolerance tau for consistency
parser.add_argument("--max_depth_factor", type=float, default=3.0)    # Drop points farther than this times the frame's median depth
parser.add_argument("--max_depth", type=float, default=0.0)    # Also drop points farther than this absolute depth, in output units (meters after --scale); 0 = off
parser.add_argument("--voxel", type=float, default=0.0)    # Voxel size for downsampling (0 = automatic)
parser.add_argument("--poses_c2w", action="store_true")    # Set if the saved poses are camera-to-world instead of world-to-camera
parser.add_argument("--mesh", action="store_true")         # Also build a Poisson surface mesh
parser.add_argument("--tsdf", action="store_true")         # Also fuse a TSDF mesh from the depth maps
parser.add_argument("--tsdf_max_depth", type=float, default=0.0)    # Ignore depths beyond this in TSDF fusion (0 = 3x the typical depth)
parser.add_argument("--tsdf_voxel", type=float, default=0.0)        # TSDF voxel size in scene units (0 = 1.5x the point-cloud voxel)
parser.add_argument("--tsdf_trunc", type=float, default=4.0)        # TSDF truncation distance, in voxels
parser.add_argument("--tsdf_min_weight", type=float, default=2.0)   # Keep surfaces seen by at least this many keyframes
parser.add_argument("--tsdf_blocks", type=int, default=100000)      # Initial number of voxel blocks to allocate
parser.add_argument("--poisson_depth", type=int, default=10)    # Octree depth for Poisson (higher = more detail, more memory)
parser.add_argument("--density_quantile", type=float, default=0.05)    # Remove mesh vertices with the lowest point support
parser.add_argument("--view", action="store_true")         # Open an Open3D viewer with a dark background
args = parser.parse_args()                        # Read the options


def quat_to_rot(q):                               # Convert quaternions (N, 4) in x y z w order into rotation matrices (N, 3, 3)
    x, y, z, w = q.T                              # Split components
    return np.stack([                             # Standard quaternion-to-rotation formula, row by row
        1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w),
        2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w),
        2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)], axis=1).reshape(-1, 3, 3)


data = torch.load(args.recon, map_location="cpu", weights_only=False)    # Load the reconstruction
images = data["images"].float()                   # (N, 3, H, W) keyframe images, BGR, 0-255
disps = data["disps"].numpy().astype(np.float64)  # (N, Hd, Wd) inverse depths
poses = data["poses"].numpy().astype(np.float64)  # (N, 7) poses
intr = data["intrinsics"].numpy().astype(np.float64)    # (N, 4) fx fy cx cy at some resolution
N, Hd, Wd = disps.shape                           # Number of keyframes and depth-map size
n_valid = int((disps > 1e-6).sum())               # Pixels with a usable inverse depth
if n_valid == 0:                                  # Typical cause: the run did not compute full-resolution depth
    raise SystemExit("all depth maps are zero: re-run DROID-SLAM with --upsample (or --reconstruction_path in run_droid_stereo.py)")    # Clear message instead of NaNs
if images.shape[-2:] != (Hd, Wd):                 # Make images match the depth-map size
    images = F.interpolate(images, size=(Hd, Wd), mode="area")    # Area averaging for downscaling
rgb = images[:, [2, 1, 0]].permute(0, 2, 3, 1).clamp(0, 255).byte().numpy()    # (N, Hd, Wd, 3) RGB uint8

ratio = Wd / (2 * np.median(intr[:, 2]))          # cx is about half the width of the resolution the intrinsics belong to
cands = np.array([1 / 8, 1.0, 8.0])               # DROID-SLAM stores intrinsics at full or 1/8 resolution
k_int = cands[np.argmin(np.abs(np.log(cands / ratio)))]    # Pick the closest candidate factor
intr = intr * k_int                               # Intrinsics now match the depth-map resolution
print(f"keyframes: {N}, depth map: {Hd}x{Wd}, intrinsics scaled by {k_int}")    # Report the setup

R = quat_to_rot(poses[:, 3:])                     # Rotations of the saved poses
t = poses[:, :3] * args.scale                     # Translations, converted to the requested scale
if args.poses_c2w:                                # Convert camera-to-world into world-to-camera if needed
    R, t = R.transpose(0, 2, 1), -np.einsum("nji,nj->ni", R, t)    # R_cw = R_wc^T, t_cw = -R_wc^T t_wc
centers = -np.einsum("nji,nj->ni", R, t)          # Camera centers in the world: c = -R_cw^T t_cw
Z = np.where(disps > 1e-6, args.scale / np.maximum(disps, 1e-6), 0.0)    # Depth = scale / inverse depth; 0 marks invalid
med = np.array([np.median(z[z > 0]) if (z > 0).any() else np.inf for z in Z])    # Median valid depth per keyframe (inf if a frame has none)
Z[Z > args.max_depth_factor * med[:, None, None]] = 0.0    # Drop far points with unreliable depth
if args.max_depth > 0:                            # Absolute cap, e.g. 8 m for stereo where depth error grows as Z^2
    Z[Z > args.max_depth] = 0.0                   # Applies to the point cloud and to TSDF fusion
voxel = args.voxel if args.voxel > 0 else float(np.median(med[np.isfinite(med)])) / 150    # Automatic voxel size relative to typical depth

vv, uu = np.meshgrid(np.arange(Hd), np.arange(Wd), indexing="ij")    # Pixel grid
pcd = o3d.geometry.PointCloud()                   # Merged point cloud
masks = []                                        # Per-keyframe keep masks, reused by TSDF fusion
n_raw = 0                                         # Count of points before downsampling
for i in range(N):                                # Process each keyframe
    fx, fy, cx, cy = intr[i]                      # Intrinsics of keyframe i
    z = Z[i]                                      # Depth map of keyframe i
    pc = np.stack([(uu - cx) * z / fx, (vv - cy) * z / fy, z], -1).reshape(-1, 3)    # Back-projected camera-frame points
    pw = (pc - t[i]) @ R[i]                       # World points: R^T (p_c - t), written as row vectors
    count = np.zeros(Hd * Wd, dtype=int)          # Number of consistent neighbors per pixel
    nbrs = [j for j in range(i - args.neighbors, i + args.neighbors + 1) if j != i and 0 <= j < N]    # Neighbor keyframes
    for j in nbrs:                                # Check consistency against each neighbor
        q = pw @ R[j].T + t[j]                    # Points in neighbor j's camera frame
        ok = q[:, 2] > 1e-6                       # Only points in front of the camera
        uj = np.round(intr[j, 0] * q[:, 0] / np.where(ok, q[:, 2], 1) + intr[j, 2]).astype(int)    # Projected column
        vj = np.round(intr[j, 1] * q[:, 1] / np.where(ok, q[:, 2], 1) + intr[j, 3]).astype(int)    # Projected row
        ok &= (uj >= 0) & (uj < Wd) & (vj >= 0) & (vj < Hd)    # Must land inside the image
        zj = np.zeros(Hd * Wd)                    # Neighbor's own depth at the projected pixel
        zj[ok] = Z[j, vj[ok], uj[ok]]             # Look it up
        ok &= zj > 0                              # Neighbor must have a valid depth there
        count += ok & (np.abs(q[:, 2] - zj) < args.rel_thresh * np.maximum(zj, 1e-6))    # Consistent within tolerance tau
    need = min(args.min_consistent, len(nbrs))    # Frames at the ends have fewer neighbors
    keep = (z.reshape(-1) > 0) & (count >= need)  # Valid depth and enough consistent neighbors
    n_raw += int(keep.sum())                      # Track the raw point count
    masks.append(keep.reshape(Hd, Wd))            # Remember which pixels passed, for TSDF fusion
    fp = o3d.geometry.PointCloud()                # Point cloud of this keyframe only
    fp.points = o3d.utility.Vector3dVector(pw[keep])    # Kept points
    fp.colors = o3d.utility.Vector3dVector(rgb[i].reshape(-1, 3)[keep] / 255.0)    # Their colors
    fp = fp.voxel_down_sample(voxel)              # Thin out this frame first to save memory and time
    if args.mesh and len(fp.points) > 30:         # Normals are only needed for meshing
        fp.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 5, max_nn=30))    # Local plane fit
        fp.orient_normals_towards_camera_location(centers[i])    # Flip normals to face the camera that saw the points
    pcd += fp                                     # Merge into the global cloud
    print(f"\rframe {i + 1}/{N}: kept {keep.mean() * 100:.1f}% of pixels", end="")    # Progress
print()                                           # End the progress line

pcd = pcd.voxel_down_sample(voxel)                # Merge overlaps between frames (normals and colors are averaged)
pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)    # Remove isolated noise
print(f"points: {n_raw} -> {len(pcd.points)} (voxel {voxel:.4f})")    # Report the cleanup
o3d.io.write_point_cloud(f"{args.out_prefix}_cloud.ply", pcd)     # Save the point cloud
print(f"saved: {args.out_prefix}_cloud.ply")      # Report the file
geoms = [pcd]                                     # Things to show in the viewer

if args.mesh:                                     # Poisson surface reconstruction
    pcd.normalize_normals()                       # Averaging during downsampling changes normal lengths
    mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=args.poisson_depth)    # Fit a watertight implicit surface
    dens = np.asarray(dens)                       # Point support of each mesh vertex
    mesh.remove_vertices_by_mask(dens < np.quantile(dens, args.density_quantile))    # Cut away surfaces Poisson invented where there is no data
    mesh = mesh.crop(pcd.get_axis_aligned_bounding_box())    # Drop anything outside the observed region
    mesh.compute_vertex_normals()                 # Normals for shading
    o3d.io.write_triangle_mesh(f"{args.out_prefix}_mesh.ply", mesh)    # Save the mesh
    print(f"saved: {args.out_prefix}_mesh.ply ({len(mesh.triangles)} triangles)")    # Report the file
    geoms = [mesh]                                # Show the mesh instead of the points

if args.tsdf:                                     # Fuse depth maps into a surface mesh (needs no normals)
    # The legacy o3d.pipelines.integration.ScalableTSDFVolume in Open3D 0.20 returns an empty surface when the
    # voxel is small (< ~0.07 scene units; ours is ~0.014 in monocular units), so use the tensor VoxelBlockGrid.
    import open3d.core as o3c                     # Tensor API of Open3D
    dev = o3c.Device("CUDA:0" if o3c.cuda.is_available() else "CPU:0")    # Fuse on the GPU when possible
    tsdf_voxel = args.tsdf_voxel if args.tsdf_voxel > 0 else voxel * 1.5  # TSDF voxel size in scene units
    if args.tsdf_trunc <= 0:                      # A zero or negative band would touch no voxels
        raise SystemExit("--tsdf_trunc must be positive")    # Clear message instead of an Open3D error
    # compute_unique_block_coordinates(pcd) reserves only 8 blocks per point (2 per axis). The band around a point is
    # 2 * tsdf_trunc voxels wide, so it spans 3 blocks per axis once that exceeds the block size, overflowing the
    # buffer (wrong blocks on CPU/GPU, "illegal memory access" on real data). Pick a block at least that wide.
    block_res = 8                                 # Default block of 8^3 voxels
    while block_res < 2 * args.tsdf_trunc:        # Grow until the band fits in 2 blocks per axis
        block_res *= 2                            # Powers of two: 8, 16, 32, ...
    n_blocks = max(1000, int(args.tsdf_blocks * (8 / block_res) ** 3))    # Larger blocks: allocate fewer, same memory
    vbg = o3d.t.geometry.VoxelBlockGrid(          # Sparse voxel-block hash grid storing TSDF, weight, color
        attr_names=("tsdf", "weight", "color"), attr_dtypes=(o3c.float32, o3c.float32, o3c.float32),
        attr_channels=((1), (1), (3)), voxel_size=tsdf_voxel, block_resolution=block_res,    # block_res^3 voxels per block
        block_count=n_blocks, device=dev)         # Initial hash-map capacity (grows if needed)
    typical = float(np.median(med[np.isfinite(med)]))    # Typical scene depth across keyframes
    z_max = args.tsdf_max_depth if args.tsdf_max_depth > 0 else 3.0 * typical    # Far depths are noisy and blow up TSDF memory
    skipped = []                                  # Keyframes with no usable depth
    for i in range(N):                            # Integrate each keyframe
        depth = np.where(masks[i] & (Z[i] <= z_max), Z[i], 0.0).astype(np.float32)    # Consistent depths in scene units (0 = skip)
        if not depth.any():                       # Open3D aborts on a depth map that touches no voxel block
            skipped.append(i)                     # Remember it for the report
            continue                              # Nothing to fuse from this frame
        dimg = o3d.t.geometry.Image(o3c.Tensor(np.ascontiguousarray(depth))).to(dev)  # Float depth image (depth_scale = 1)
        cimg = o3d.t.geometry.Image(o3c.Tensor(np.ascontiguousarray(rgb[i].astype(np.float32) / 255.0))).to(dev)    # Float RGB in [0, 1]
        K = o3c.Tensor(np.array([[intr[i, 0], 0, intr[i, 2]], [0, intr[i, 1], intr[i, 3]], [0, 0, 1]]), o3c.float64)    # 3x3 intrinsics
        T = np.eye(4)                             # World-to-camera extrinsic, as Open3D expects
        T[:3, :3], T[:3, 3] = R[i], t[i]          # Fill rotation and translation
        T = o3c.Tensor(T, o3c.float64)            # As a tensor
        # The depth-image overload only samples every few pixels and aborts on sparse (filtered) depth maps,
        # so allocate blocks from the exact world points of all valid pixels instead.
        v_ok, u_ok = np.nonzero(depth)            # Pixels with fused depth
        z_ok = depth[v_ok, u_ok].astype(np.float64)    # Their depths
        pc = np.stack([(u_ok - intr[i, 2]) * z_ok / intr[i, 0], (v_ok - intr[i, 3]) * z_ok / intr[i, 1], z_ok], -1)    # Camera-frame points
        pw = (pc - t[i]) @ R[i]                   # World points: R^T (p_c - t)
        tpcd = o3d.t.geometry.PointCloud(o3c.Tensor(pw.astype(np.float32)).to(dev))    # As a tensor point cloud
        blocks = vbg.compute_unique_block_coordinates(tpcd, args.tsdf_trunc)    # Blocks within the truncation band of these points
        vbg.integrate(blocks, dimg, cimg, K, T, 1.0, z_max, args.tsdf_trunc)    # Fuse (truncation = tsdf_trunc voxels)
        print(f"\rtsdf frame {i + 1}/{N}: {vbg.hashmap().size()} blocks", end="")    # Progress
    print()                                       # End the progress line
    if skipped:                                   # Tell the user which frames contributed nothing
        print(f"tsdf: skipped {len(skipped)} keyframes with no valid depth: {skipped}")    # Indices into the keyframe list
    tmesh = vbg.extract_triangle_mesh(weight_threshold=args.tsdf_min_weight).to_legacy()    # Marching cubes on well-observed voxels
    print(f"tsdf: voxel {tsdf_voxel:.4f}, block {block_res}^3, trunc {args.tsdf_trunc} voxels, z_max {z_max:.3f}, min weight {args.tsdf_min_weight}")    # Report the settings
    if len(tmesh.triangles) == 0:                 # Fusion produced nothing
        print("warning: TSDF mesh is empty")      # Keep whatever is already in geoms
    else:                                         # Fusion succeeded
        tmesh.compute_vertex_normals()            # Normals for shading
        o3d.io.write_triangle_mesh(f"{args.out_prefix}_tsdf.ply", tmesh)    # Save the TSDF mesh
        print(f"saved: {args.out_prefix}_tsdf.ply ({len(tmesh.triangles)} triangles)")    # Report the file
        geoms = [tmesh]                           # Show the TSDF mesh

if args.view:                                     # Interactive viewer
    vis = o3d.visualization.Visualizer()          # Basic Open3D viewer
    vis.create_window("DROID-SLAM export", width=1600, height=900)    # Large window for recording
    for g in geoms:                               # Add geometry
        vis.add_geometry(g)                       # Show it
    opt = vis.get_render_option()                 # Rendering settings
    opt.background_color = np.array([0.05, 0.05, 0.08])    # Dark background so white walls stay visible
    opt.point_size = 2.0                          # Slightly larger points
    opt.mesh_show_back_face = True                # Show both sides of the surface
    vis.run()                                     # Rotate with the mouse; press Q to quit
    vis.destroy_window()                          # Clean up