"""Show which parts of a mesh are backed by real points and which were invented (e.g. by Poisson hole filling).

Each mesh vertex is colored by its distance to the nearest point of the cloud the mesh was built from:
    green  = within --near (supported by data)
    yellow = between --near and --far
    red    = farther than --far (no data nearby: likely invented)

Run in the `droid` environment from the project root, e.g.
    python scripts/mesh_support.py --mesh results/nu_c1c3_stereo_dense_poisson_mesh.ply \
        --cloud results/nu_c1c3_stereo_dense_poisson_cloud.ply --near 0.05 --far 0.15 --view
"""
import argparse                                   # Parse command-line options
import numpy as np                                # Array math
import open3d as o3d                              # Mesh and point cloud I/O, distances, viewer

p = argparse.ArgumentParser(description="Color a mesh by its distance to the source point cloud", allow_abbrev=False)    # No silent abbreviations
p.add_argument("--mesh", required=True)           # Mesh to check (.ply)
p.add_argument("--cloud", required=True)          # Point cloud the mesh was built from (.ply)
p.add_argument("--near", type=float, default=0.05)    # Distance treated as supported (scene units; meters for stereo)
p.add_argument("--far", type=float, default=0.15)     # Distance treated as unsupported
p.add_argument("--out", default=None)             # Optional path to save the colored mesh
p.add_argument("--view", action="store_true")     # Open a viewer
args = p.parse_args()                             # Read the options

mesh = o3d.io.read_triangle_mesh(args.mesh)       # Load the mesh
cloud = o3d.io.read_point_cloud(args.cloud)       # Load the point cloud
verts = o3d.geometry.PointCloud(mesh.vertices)    # Treat mesh vertices as a point set
dist = np.asarray(verts.compute_point_cloud_distance(cloud))    # Nearest-cloud-point distance per vertex

tri = np.asarray(mesh.triangles)                  # Triangle vertex indices
v = np.asarray(mesh.vertices)                     # Vertex positions
area = 0.5 * np.linalg.norm(np.cross(v[tri[:, 1]] - v[tri[:, 0]], v[tri[:, 2]] - v[tri[:, 0]]), axis=1)    # Area of each triangle
tri_dist = dist[tri].max(axis=1)                  # A triangle is only as supported as its worst vertex
for name, m in [("supported", tri_dist <= args.near),
                ("uncertain", (tri_dist > args.near) & (tri_dist <= args.far)),
                ("unsupported", tri_dist > args.far)]:    # Three support classes
    print(f"{name:<12} {100 * area[m].sum() / area.sum():5.1f}% of mesh area")    # Area share of each class

colors = np.zeros((len(dist), 3))                 # One RGB color per vertex
colors[dist <= args.near] = [0.1, 0.8, 0.2]       # Green: backed by data
colors[(dist > args.near) & (dist <= args.far)] = [1.0, 0.8, 0.0]    # Yellow: borderline
colors[dist > args.far] = [1.0, 0.15, 0.15]       # Red: no data nearby
mesh.vertex_colors = o3d.utility.Vector3dVector(colors)    # Replace the image colors with support colors
mesh.compute_vertex_normals()                     # Shading
if args.out:                                      # Save if requested
    o3d.io.write_triangle_mesh(args.out, mesh)    # Colored mesh
    print(f"saved: {args.out}")                   # Report
if args.view:                                     # Interactive viewer with a dark background
    vis = o3d.visualization.Visualizer()          # Basic viewer
    vis.create_window("mesh support", width=1600, height=900)    # Window
    vis.add_geometry(mesh)                        # Show the mesh
    opt = vis.get_render_option()                 # Render settings
    opt.background_color = np.array([0.05, 0.05, 0.08])    # Dark background
    opt.mesh_show_back_face = True                # Show both sides
    vis.run()                                     # Interact; press Q to quit
    vis.destroy_window()                          # Clean up