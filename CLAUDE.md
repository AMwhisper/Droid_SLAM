# CLAUDE.md

Guidance for Claude Code in this repository. README.md has the full background, results, and pitfall list; read it when a task touches anything below.

## Project context

- EECE 5554 final project (Northeastern), team of 4, equal speaking time. Presentation Dec 2; final slides + all code + optional 2–3 page report due on Canvas Dec 12, 10 PM.
- Goal: analyze DROID-SLAM, run it on the developer's data, run it on NU data (NUFR-M3F, ISEC 4th floor), compare with the developers' claims.
- Done: TUM-RGBD reproduction (avg ATE 0.029 m vs. 0.038 m in the paper); mono and stereo NU runs; stereo loop drift 0.08 m (0.12 %) vs. mono 2.73 m (4.14 %); stereo-measured path 65.80 m vs. ~66 m stated by the dataset; consistency-filtered point clouds; TSDF meshes (mono 268,274 triangles; stereo 348,791 triangles in meters, 180,700 with `--max_depth 8`).
- Open: lidar-map comparison, dataset-paper benchmark comparison, repeated TUM runs, camera-tilt check, stretch goals.

## Repository layout

- `scripts/` — our code. New analysis code goes here; throwaway tests go in `scripts/debug/`.
- `nufr_m3f/` — raw bags (~43 GB, untracked) and `cams_calib.yaml` (tracked).
- `data/isec_4th_floor_cam2/` — mono frames, `calib.txt`, `timestamps.txt`. Untracked.
- `data/isec_4th_floor_stereo_c1c3/` — rectified `left/`, `right/`, `calib.txt` (rectified, no distortion), `timestamps.txt`, `stereo.json` (baseline, rectification matrices), `stereo_check.png`. Untracked.
- `DROID-SLAM/` — official repo, cloned separately, untracked. Third-party code.
- `results/` — trajectories, `.pth` reconstructions, `.ply` clouds and meshes, plots, logs, videos. Untracked.

## Environments

- `nufr`: data processing (rosbags, OpenCV, numpy, pyyaml). No GPU. Used by `inspect_bag.py`, `check_image.py`, `extract_frames.py`, `extract_stereo.py`.
- `droid`: DROID-SLAM (PyTorch 2.7.1 + cu128, CUDA 12.8 via conda activation hooks) plus open3d. Used by `DROID-SLAM/*.py`, `run_droid_stereo.py`, `inspect_reconstruction.py`, `plot_trajectory.py`, `export_pointcloud.py`, `scripts/debug/tsdf_sanity.py`. `loop_drift.py` only needs numpy and matplotlib.
- Never install anything that changes torch or CUDA in `droid`. After installing a package there, check `python -c "import torch; print(torch.__version__)"` still prints `2.7.1+cu128`.
- DROID-SLAM only runs on the RTX 4090 machine. Elsewhere, work from existing files in `results/`.

## Common commands (from the project root)

```bash
# Mono frames (nufr)
python scripts/extract_frames.py --bag_dir nufr_m3f/isec_4th_floor --calib nufr_m3f/cams_calib.yaml --cam cam2 --out_dir data/isec_4th_floor_cam2

# Rectified stereo pair (nufr)
python scripts/extract_stereo.py --bag_dir nufr_m3f/isec_4th_floor --calib nufr_m3f/cams_calib.yaml --left 1 --right 3 --out_dir data/isec_4th_floor_stereo_c1c3

# Stereo / mono runs on the rectified pair (droid)
python scripts/run_droid_stereo.py --data_dir data/isec_4th_floor_stereo_c1c3 --out results/nu_c1c3_stereo.txt --reconstruction_path results/nu_c1c3_stereo.pth --disable_vis
python scripts/run_droid_stereo.py --data_dir data/isec_4th_floor_stereo_c1c3 --out results/nu_c1c3_mono.txt --mono --disable_vis

# Drift comparison
python scripts/loop_drift.py --traj results/nu_c1c3_mono.txt results/nu_c1c3_stereo.txt --labels mono stereo --metric no yes --out results/nu_c1c3_mono_vs_stereo.png

# Point cloud + TSDF mesh (droid); stereo needs --scale baseline/0.1
python scripts/export_pointcloud.py --recon results/nu_c1c3_stereo.pth --scale 3.2838 --max_depth 8 --out_prefix results/nu_c1c3_stereo_tsdf_cap8m --tsdf --view

# TUM reproduction (droid, inside DROID-SLAM/)
./tools/evaluate_tum.sh 2>&1 | tee ../results/tum_eval.txt
```

## Verified facts and conventions

- NU images: `/camera_array/cam0..cam6/image_raw`, `bgr8`, 720×540, 20 Hz. Reshape `(height, width, 3)`.
- ISEC 4th floor: bags `31b, 32, 33, 34, 35a`; 2620 frames per camera; ~131 s; ~66 m closed loop; robot returns to the starting sign (not the exact same spot).
- Front cameras `cam0`–`cam4`: horizontal line, ~16.4 cm apart, indices increase left to right; `cam2` is the center. ZED has no ISEC calibration; don't use it.
- Kalibr `T_cn_cnm1` maps points from camera n−1 to camera n. Chain them for non-adjacent pairs: `T_3←1 = T_3←2 · T_2←1`.
- cam1 and cam3 are hardware-synchronized (0 ms offset). Still pair by timestamp, never by index.
- Rectified cam1 + cam3: fx = fy = 896.64, cx = 374.70, cy = 274.34, baseline 0.3284 m (read it from `stereo.json`, don't hard-code).
- DROID-SLAM stereo: the BA kernel hard-codes the right camera at x = +0.1 (`src/droid_kernels.cu`, `tij[0] = -0.1`). Inputs must be rectified with shared intrinsics, left camera on the left. Metric scale = `baseline / 0.1`. `run_droid_stereo.py` rescales its TUM trajectory automatically; `.pth` files stay in internal units.
- `.pth` reconstructions (demo.py format): `tstamps`, `images` (BGR, left camera only in stereo), `disps` (full-res inverse depth, only non-zero if upsampling was on), `poses` (world-to-camera, `[tx ty tz qx qy qz qw]`), `intrinsics` (at 1/8 resolution).
- `droid.terminate()` returns camera-to-world poses for every frame of the stream passed to it. TUM files we write are camera-to-world, seconds, `timestamp tx ty tz qx qy qz qw`.
- `demo.py` default stride is 3; `run_droid_stereo.py` default stride is 2. `tstamps` index the strided sequence.
- Camera axes x right, y down, z forward; top-down plots use x vs. z. World frame = first keyframe.
- Monocular scale is arbitrary: use Sim(3) alignment or scale-free metrics.
- Open3D 0.20: the legacy `ScalableTSDFVolume` returns empty results for voxel ≤ ~0.05 (reproduce with `scripts/debug/tsdf_sanity.py`). Use `o3d.t.geometry.VoxelBlockGrid`, and allocate blocks from back-projected valid points (filtered depth maps are sparse).
- `export_pointcloud.py`: `--max_depth` is an absolute cap in output units (meters after `--scale`); `--max_depth_factor` is relative to each keyframe's median depth. The parser uses `allow_abbrev=False`; keep it that way in all scripts, because a prefix like `--max_depth` once silently meant `--max_depth_factor`. Old `results/nu_c1c3_stereo_tsdf_8m_*` files were made under that bug (not capped at 8 m); the corrected outputs use the prefix `nu_c1c3_stereo_tsdf_cap8m`.
- The exporter's per-frame `kept X %` progress line is one keyframe only; overall consistency = raw points in the `points:` line / (keyframes × H × W). Default settings: mono 56.8 %, stereo 63.3 %.
- Stereo depth error grows as Z²/(f·b); use `--max_depth 8` for clean meshes (stereo: 348,791 → 180,700 triangles). White walls stay empty because they are textureless; this is expected.

## Rules

- Never commit bags, frames, `.pth`, `.ply`, videos, or other large files. Check `git status` before committing. `.gitignore` excludes `*.bag`, `data/`, `results/`, `DROID-SLAM/`, `*.png`.
- Commit (or ask the user to commit) before larger changes, so they can roll back with `git checkout`.
- Do not modify `DROID-SLAM/` unless necessary, and record every change in README.md's pitfalls. Current patch: remove `est_name='traj', ` from `evaluation_scripts/test_*.py`.
- Do not delete, move, or overwrite anything in `nufr_m3f/`, `data/`, or `results/` without asking. Re-downloading the bags takes hours. When regenerating outputs, prefer a new `--out_prefix` over overwriting.
- Scratchpad outputs under `/tmp` are temporary; tell the user how to regenerate final versions into `results/`.
- Never print or log credentials (`rclone config show` contains OAuth tokens).
- Find the root cause before changing code. Check installed versions and actual APIs (`inspect.signature`, `--help`) instead of guessing; isolate library behavior with a small synthetic test when results are empty or surprising.
- Never report numbers that were not computed. For slides, compute from files in `results/` and name the source file.

## Code style

- Python 3.10, runnable from the project root, `argparse` for all paths and parameters, no absolute paths.
- English comment on every non-trivial line, matching existing scripts.
- Figures at `dpi=200` in `results/`, named `<sequence>_<camera>_<what>.png`.
- Trajectories in TUM format (camera-to-world, seconds).

## Open tasks

1. Compare the stereo TSDF mesh / trajectory with the dataset's lidar map (shape of the curved corridor, white-wall coverage).
2. Compare our NU results with the DROID-SLAM benchmark in the NUFR-M3F paper.
3. Repeat the TUM evaluation 2–3 times; report mean ± std.
4. Check the ~0.2 m vertical spread: fit a plane to the stereo trajectory and measure its tilt relative to the camera y-axis.
5. Stereo keyframe 0 keeps 0.0 % of pixels after consistency filtering (mono keyframe 0: 27.7 %). Find out whether its raw depth is bad (initialization) or the filter rejects it (only forward neighbors exist). `export_pointcloud.py` prints frames skipped in TSDF fusion.
6. Stretch: cam2 + cam3 (16.4 cm) vs. cam1 + cam3 (32.8 cm); `--stride 1`; ISEC 1st floor (~43 GB).