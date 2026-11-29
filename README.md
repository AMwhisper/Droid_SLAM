# DROID-SLAM on the NUFR-M3F Indoor Dataset

**EECE 5554 Robotics Sensing and Navigation — Final Project (Northeastern University, Fall 2026)**

Team: _Member A_ · _Member B_ · _Member C_ · _Member D_

We study [DROID-SLAM](https://github.com/princeton-vl/DROID-SLAM) (Teed & Deng, NeurIPS 2021), reproduce its published results on a public benchmark, and run it on Northeastern's multi-floor indoor dataset [NUFR-M3F](https://github.com/neufieldrobotics/NUFR-M3F) (Kaveti et al., IEEE CASE 2023) in both **monocular** and **stereo** mode, then compare against the developers' claims.

---

## Project status

| Task | Status |
|---|---|
| Environment setup (CUDA 12.8 + PyTorch 2.7.1, all CUDA extensions compiled) | ✅ Done |
| Reproduction on TUM-RGBD (9 monocular sequences) | ✅ Done |
| NU data pipeline (download, bag inspection, frame extraction, calibration) | ✅ Done |
| Monocular run on NU data (ISEC 4th floor, cam2) | ✅ Done |
| **Stereo run on NU data (cam1 + cam3, paper Sec. 3.4)** | ✅ Done |
| Loop-closure drift: mono vs. stereo on identical images | ✅ Done |
| Dense point clouds and TSDF meshes (mono and stereo) | ✅ Done |
| Visualization recordings (TUM cabinet, NU mono, NU TSDF mesh) | ✅ Done |
| Comparison with the dataset's lidar map and the dataset paper's benchmark | 🔧 In progress |
| Repeated TUM runs (mean ± std) | ⏳ Planned |
| Stretch: cam2 + cam3 (16.4 cm baseline), `--stride 1`, a second floor | ⏳ Planned |

**Deadlines:** presentation on Dec 2 · final slides, code, and optional report on Canvas by Dec 12, 10 PM.

---

## Results

### 1. Reproduction on TUM-RGBD (monocular, ATE RMSE in meters)

| Sequence | Paper | Ours | Difference |
|---|---|---|---|
| fr1/360 | 0.111 | 0.070 | −0.041 |
| fr1/desk | 0.018 | 0.016 | −0.002 |
| fr1/desk2 | 0.042 | 0.026 | −0.016 |
| fr1/floor | 0.021 | 0.021 | +0.000 |
| fr1/plant | 0.016 | 0.014 | −0.002 |
| fr1/room | 0.049 | 0.050 | +0.001 |
| fr1/rpy | 0.026 | 0.023 | −0.003 |
| fr1/teddy | 0.048 | 0.034 | −0.014 |
| fr1/xyz | 0.012 | 0.010 | −0.002 |
| **Average** | **0.038** | **0.029** | **−0.009** |

Paper numbers are from Table 4 of the DROID-SLAM paper. Our results match the paper on every sequence (equal or slightly better), with the same evaluation settings (240×320 input, Sim(3) alignment). Likely reasons for the small differences: updated official code, much newer PyTorch/CUDA, and GPU run-to-run variation. Single run in the default deterministic (synchronous) mode.

### 2. NU data, ISEC 4th floor: monocular vs. stereo

Same sequence, same network weights, same rectified images; only the input mode differs (`run_droid_stereo.py`, stride 2).

| Mode | Path length | Loop-closure error | Error / path length |
|---|---|---|---|
| Monocular (rectified cam1) | 66.00 m *(assumed; scale is unobservable)* | 2.73 m | 4.14 % |
| **Stereo (cam1 + cam3)** | **65.80 m** *(measured)* | **0.08 m** | **0.12 %** |

- **Stereo recovers metric scale.** The measured path length (65.80 m) agrees with the dataset's stated ~66 m, which validates the whole chain: Kalibr calibration → rectification → 0.3284 m baseline → rescaling from DROID-SLAM's internal baseline.
- **Drift drops about 34×.** The error ratio d/L is scale-free, so this comparison does not depend on the assumed 66 m. Monocular drift is dominated by scale drift over the 66 m loop; the fixed stereo baseline constrains scale in every frame.
- The robot ends in front of the same sign it started at, but not at exactly the same spot, so 0.08 m is an upper bound on stereo drift.
- Both runs show ~0.2 m of vertical spread. Since two independent depth sources agree, this is more likely a small camera tilt (~0.6° over ~20 m) than drift. Not yet verified (see open tasks).
- Mono and stereo reconstruct the same curved corridor, which supports that the corridor is genuinely curved rather than bent by yaw drift.

### 3. Dense reconstruction

| | Monocular (cam2, `demo.py`) | Stereo (cam1 + cam3) |
|---|---|---|
| Keyframes | 73 | 92 |
| Pixels passing multi-view consistency (all keyframes) | 56.8 % | 63.3 % |
| Points after cleanup | 1.21 M | 1.76 M |
| TSDF voxel | 0.0142 (arbitrary units) | 4.7 cm (metric) |
| TSDF mesh | 268,274 triangles | 348,791 triangles |

Default exporter settings, no `--max_depth`; consistency = kept pixels / (keyframes × 384 × 512), from the exporter's `points:` line (raw counts 8,150,828 and 11,454,684). The two columns differ in camera and stride, so this is indicative rather than a controlled comparison. Stereo keeps somewhat more pixels, in the direction our analysis predicts: with forward motion, parallax is Δx ≈ x·t/Z, so points near the image center and far away get almost no monocular parallax, while stereo disparity d = f·b/Z does not depend on motion.

**Limitation: white walls disappear.** On textureless walls the correlation volume has no clear peak, the network assigns low confidence, and the depth is unreliable, so our consistency filter and the TSDF weight threshold remove it. Stereo does not help here: it fixes a geometry problem (parallax), not an appearance problem (no texture). Colorful paneled walls are reconstructed almost completely. A lidar does not depend on texture, which is the motivation for comparing against the dataset's lidar map.

**Far-range streaks.** Stereo depth error grows with the square of depth, σ_Z ≈ Z²/(f·b)·σ_d. At the network resolution f·b ≈ 209 px·m, so one pixel of disparity error is ~4 cm at 3 m but ~0.9 m at 14 m. Points seen across the atrium smear along viewing rays; `--max_depth 8` (absolute cap in meters) removes them: raw points 11.45 M → 8.57 M, TSDF mesh 348,791 → 180,700 triangles.

---

## Repository structure

```
final_project/
├── scripts/                       # Our own code
│   ├── inspect_bag.py             # Topics, types, counts, and rates in a ROS bag
│   ├── check_image.py             # Encoding of one image topic + a sample frame
│   ├── extract_frames.py          # One camera's frames + DROID-SLAM calib.txt
│   ├── extract_stereo.py          # Timestamp-paired, rectified stereo pair + baseline (stereo.json)
│   ├── run_droid_stereo.py        # DROID-SLAM stereo/mono runner; metric rescaling; optional .pth
│   ├── inspect_reconstruction.py  # Contents of a DROID-SLAM .pth reconstruction
│   ├── plot_trajectory.py         # Top-down plot + loop drift from a .pth (keyframes only)
│   ├── loop_drift.py              # Loop drift table + overlaid top-down plot from TUM trajectories
│   ├── export_pointcloud.py       # Consistency-filtered point cloud, Poisson mesh, TSDF mesh
│   └── debug/
│       └── tsdf_sanity.py         # Legacy vs. tensor Open3D TSDF on a synthetic plane (pitfall 25)
├── nufr_m3f/                      # Raw NU data (bags NOT tracked)
│   ├── isec_4th_floor/            # 5 bag files, ~43 GB
│   └── cams_calib.yaml            # Kalibr calibration of the 5 front cameras
├── data/                          # Processed data (NOT tracked)
│   ├── isec_4th_floor_cam2/       # images/, calib.txt, timestamps.txt
│   └── isec_4th_floor_stereo_c1c3/    # left/, right/, calib.txt, timestamps.txt, stereo.json, stereo_check.png
├── DROID-SLAM/                    # Official repo, cloned separately (NOT tracked)
├── results/                       # Trajectories, reconstructions, meshes, plots, videos (NOT tracked)
├── .gitignore
├── README.md
└── CLAUDE.md                      # Guide for Claude Code users on the team
```

---

## How to run

Tested on Ubuntu 22.04, RTX 4090 (24 GB), NVIDIA driver 580. Two conda environments: `nufr` (data processing, no GPU) and `droid` (DROID-SLAM). They only exchange files through `data/` and `results/`. Run all scripts from the project root.

### 1. Environments and DROID-SLAM

```bash
conda create -n nufr python=3.10 -y && conda activate nufr          # Data-processing env
pip install -U gdown rosbags opencv-python numpy pyyaml tqdm         # Bag reader (no ROS needed), image and YAML tools
```

Install the CUDA 12.8 toolkit (toolkit only, never the `cuda` meta-package, which replaces the driver):

```bash
wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb
sudo dpkg -i cuda-keyring_1.1-1_all.deb && sudo apt update
sudo apt install -y cuda-toolkit-12-8
```

Create `droid` and make CUDA 12.8 visible only inside it:

```bash
conda create -n droid python=3.10 -y && conda activate droid
mkdir -p $CONDA_PREFIX/etc/conda/activate.d $CONDA_PREFIX/etc/conda/deactivate.d
cat > $CONDA_PREFIX/etc/conda/activate.d/cuda.sh << 'HOOK'
export CUDA_HOME=/usr/local/cuda-12.8
export PATH=/usr/local/cuda-12.8/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda-12.8/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
HOOK
cat > $CONDA_PREFIX/etc/conda/deactivate.d/cuda.sh << 'HOOK'
export PATH="${PATH//\/usr\/local\/cuda-12.8\/bin:/}"
LD_LIBRARY_PATH="${LD_LIBRARY_PATH//\/usr\/local\/cuda-12.8\/lib64:/}"
LD_LIBRARY_PATH="${LD_LIBRARY_PATH//\/usr\/local\/cuda-12.8\/lib64/}"
export LD_LIBRARY_PATH
unset CUDA_HOME
HOOK
conda deactivate && conda activate droid && nvcc --version           # Must report release 12.8
```

Build DROID-SLAM:

```bash
git clone --recursive https://github.com/princeton-vl/DROID-SLAM.git && cd DROID-SLAM
pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu128
pip install -r requirements.txt
pip install -U setuptools wheel ninja
export TORCH_CUDA_ARCH_LIST="8.9" MAX_JOBS=8                         # sm_89 = RTX 4090; change for other GPUs
pip install --no-build-isolation thirdparty/lietorch
pip install --no-build-isolation thirdparty/pytorch_scatter
pip install --no-build-isolation -e .
pip install moderngl moderngl-window open3d                          # Visualizer + point cloud / mesh export
./tools/download_model.sh                                            # droid.pth
sed -i "s/est_name='traj', *//" evaluation_scripts/test_*.py         # evo >= 1.38 compatibility (pitfall #13)
cd ..
```

### 2. Download NU data

```bash
sudo -v && curl https://rclone.org/install.sh | sudo bash            # Latest rclone (apt version is too old)
rclone config                                                        # Remote "gdrive", type drive, your own Google account
rclone copy gdrive: nufr_m3f/isec_4th_floor \
       --drive-root-folder-id 1boNtQkpxRmYPAkKPyBxn6hZDB18TUkAy --progress    # ISEC 4th floor, 5 bags, ~43 GB
```

Put `cams_calib.yaml` from the [dataset page](https://neufieldrobotics.github.io/NUFR-M3F/) into `nufr_m3f/`.

### 3. Reproduce TUM-RGBD (env: `droid`)

```bash
cd DROID-SLAM && ./tools/download_tum.sh
./tools/evaluate_tum.sh 2>&1 | tee ../results/tum_eval.txt
grep -E "Running evaluation|rmse" ../results/tum_eval.txt && cd ..
```

### 4. Monocular NU run (cam2)

```bash
conda activate nufr
python scripts/extract_frames.py --bag_dir nufr_m3f/isec_4th_floor --calib nufr_m3f/cams_calib.yaml \
       --cam cam2 --out_dir data/isec_4th_floor_cam2                 # 2620 frames + calib.txt + timestamps.txt
conda activate droid && cd DROID-SLAM
python demo.py --imagedir=../data/isec_4th_floor_cam2/images --calib=../data/isec_4th_floor_cam2/calib.txt \
       --reconstruction_path=../results/isec_4th_floor_cam2.pth && cd ..
```

### 5. Stereo NU run (cam1 + cam3)

```bash
conda activate nufr
python scripts/extract_stereo.py --bag_dir nufr_m3f/isec_4th_floor --calib nufr_m3f/cams_calib.yaml \
       --left 1 --right 3 --out_dir data/isec_4th_floor_stereo_c1c3  # Expect: baseline 0.3284 m, 2620 pairs, 0 ms offset
```

Open `data/isec_4th_floor_stereo_c1c3/stereo_check.png`: matching features must lie on the same green horizontal line.

```bash
conda activate droid
python scripts/run_droid_stereo.py --data_dir data/isec_4th_floor_stereo_c1c3 \
       --out results/nu_c1c3_stereo.txt --reconstruction_path results/nu_c1c3_stereo.pth --disable_vis    # Stereo, metric trajectory
python scripts/run_droid_stereo.py --data_dir data/isec_4th_floor_stereo_c1c3 \
       --out results/nu_c1c3_mono.txt --mono --disable_vis           # Mono on the same rectified left images
python scripts/loop_drift.py --traj results/nu_c1c3_mono.txt results/nu_c1c3_stereo.txt \
       --labels mono stereo --metric no yes --out results/nu_c1c3_mono_vs_stereo.png
```

### 6. Point clouds and meshes (env: `droid`)

```bash
python scripts/export_pointcloud.py --recon results/nu_c1c3_stereo.pth --scale 3.2838 --max_depth 8 \
       --out_prefix results/nu_c1c3_stereo_tsdf_cap8m --tsdf --view  # Stereo TSDF mesh in meters, depth capped at 8 m
python scripts/export_pointcloud.py --recon results/isec_4th_floor_cam2.pth \
       --out_prefix results/isec_4th_floor_cam2 --tsdf --view        # Mono TSDF mesh (arbitrary scale)
```

`--scale` must be `baseline / 0.1` for stereo reconstructions (3.2838 here, from `stereo.json`), because `.pth` files are saved in DROID-SLAM's internal units. Use `--mesh` for a Poisson mesh instead of TSDF. `--max_depth` is an absolute cap in output units (meters after `--scale`); `--max_depth_factor` (default 3) is relative to each keyframe's median depth. Run `python scripts/export_pointcloud.py --help` for filtering and TSDF parameters. Existing files with the same `--out_prefix` are overwritten.

---

## Pitfalls we ran into (and how we fixed them)

### Data

1. **gdown fails on the NU dataset** (Google Drive download quota; every group downloads the same files). Use rclone with your own Google account.
2. **apt's rclone (1.53) is too old** and silently transferred 0 bytes. Install the latest from rclone.org.
3. **Never share `rclone config show` output.** It contains an OAuth refresh token with full Drive access. If leaked, revoke rclone in your Google account and run `rclone config reconnect gdrive:`.
4. **The 4th floor spans 5 bags** (`31b, 32, 33, 34, 35a`); `a`/`b` mean the floor boundary falls inside that bag.
5. **ZED topics exist in ISEC bags, but ZED calibration is only provided for Snell.** Use the front array (`cam0`–`cam4`).
6. **Images are raw `bgr8`, 720×540.** Reshape as `(height, width, 3)`, not `(height, step)`.
7. **Run scripts from the project root,** or relative outputs land in unexpected folders.

### Environment

8. **CUDA mismatch.** Ubuntu's `nvidia-cuda-toolkit` is CUDA 11.5 (cannot compile for sm_89); CUDA 13 has no matching PyTorch. Use CUDA 12.8 + PyTorch 2.7.1 (cu128).
9. **Keep CUDA paths out of `~/.bashrc`;** use conda hooks. Our first hooks saved/restored the whole `PATH` and wiped it (even `git` vanished) when deactivating before the hook had run. The final hooks only remove the CUDA entry.
10. **`No module named 'torch'` when building extensions:** use `pip install --no-build-isolation` and install `setuptools wheel ninja` yourself.
11. **`ModuleNotFoundError: moderngl`:** install it or run with `--disable_vis`.
12. **Sample data / EuRoC downloads fail.** The EuRoC script points to a dead server; EuRoC is now on the ETH Research Collection (DOI 10.3929/ethz-b-000690084). We used TUM-RGBD instead.
13. **`ape() got an unexpected keyword argument 'est_name'`** with evo 1.38. Remove the argument from `evaluation_scripts/test_*.py` (only a label; ATE unaffected).

### Interpreting results

14. **`demo.py` uses `stride=3` by default;** reconstruction `tstamps` index the strided sequence.
15. **Saved poses are world-to-camera** `[tx, ty, tz, qx, qy, qz, qw]`; camera center is `c = −Rᵀt`. `droid.terminate()` returns camera-to-world poses for every frame instead.
16. **Monocular SLAM has no metric scale.** Use Sim(3) alignment or scale-free metrics (drift / path length).
17. **Don't judge drift from shape alone.** The ISEC 4th-floor corridor is genuinely curved; mono and stereo agree on it.
18. **The live visualizer is misleading about density:** white background, 1/8-resolution depth, and confidence filtering. Export full-resolution depth instead (section 6).

### Stereo

19. **DROID-SLAM's stereo baseline is hard-coded to 0.1** (`src/droid_kernels.cu`, `tij[0] = -0.1`; the EuRoC script multiplies trajectories by 1.10 = 0.110 m / 0.1). Rectify first, then rescale the trajectory by `baseline / 0.1`.
20. **The left camera must be physically on the left.** Camera indices increase from left to right, so use `--left 1 --right 3`. `extract_stereo.py` asserts a positive baseline.
21. **Pair stereo frames by timestamp, not index.** Per-bag message counts differ by one. cam1 and cam3 turned out to be hardware-synchronized (0 ms offset across all 2620 pairs).
22. **Pass the translation to `cv2.stereoRectify` as a 3×1 column.** Some OpenCV versions (e.g. 5.0) reject a 1-D array; `extract_stereo.py` reshapes it to be safe.
23. **Saved depth is all zeros unless upsampling is on.** `disps_up` is only filled with `--upsample`; `run_droid_stereo.py` enables it automatically when `--reconstruction_path` is given.
24. **`.pth` files are in DROID-SLAM's internal units** and store intrinsics at 1/8 resolution. Pass `--scale` to the exporter for meters; it detects the intrinsics scale automatically.

### Meshing

25. **Open3D 0.20's legacy `ScalableTSDFVolume` returns nothing for small voxels.** A synthetic slanted plane gave 0 points at voxel ≤ 0.05 and ~160 points at 0.1. Monocular DROID-SLAM's tiny scale (typical depth ~1.4) gives an automatic voxel of 0.014, so fusion was always empty, and stereo's 0.047 m was just below the threshold too. Fixed by switching to the tensor API `o3d.t.geometry.VoxelBlockGrid` (GPU if available). Reproduce with `python scripts/debug/tsdf_sanity.py`.
26. **`VoxelBlockGrid` allocates blocks from a subsampled depth image.** After consistency filtering the depth is sparse, the samples can all hit zeros ("No block is touched"), and blocks get under-allocated (mono: 9,016 → 20,742 blocks after the fix). Allocate blocks from back-projected valid points instead.
27. **Far-range streaks:** stereo depth error grows as Z². Cap depth with `--max_depth` (meters).
28. **argparse prefix matching silently changed a parameter.** Before `--max_depth` existed, `--max_depth 8` was accepted as an abbreviation of `--max_depth_factor 8` (8× median depth, looser than the default 3×), so the old `results/nu_c1c3_stereo_tsdf_8m_*` files were not depth-capped at 8 m. The exporter now sets `allow_abbrev=False`; regenerate them with the section 6 command, which writes to the new prefix `results/nu_c1c3_stereo_tsdf_cap8m` and leaves the old files untouched.
29. **White walls stay empty.** Textureless surfaces give unreliable depth that is filtered out; stereo does not fix it. Expected behavior, not a bug.

### Workflow

30. **GNOME screencast stops after 30 s.** Use OBS (one scene, two window captures, `mkv` remuxed to `mp4`, desktop audio muted, cursor capture off).
31. **After downloading an updated script, confirm it replaced the old one** (`grep` for a new keyword). We lost time three times running an old version.
32. **Claude Code's scratchpad lives under `/tmp`** and may be cleared on reboot. Regenerate final outputs into `results/` under new names.

---

## Dataset notes (NUFR-M3F, ISEC)

- 7 global-shutter cameras at 20 Hz (`/camera_array/cam0..cam6/image_raw`), IMUs, 128-channel Ouster lidar, ZED2i.
- Front array `cam0`–`cam4`: one horizontal line, all facing forward, ~16.4 cm apart, left to right. `cam2` is the center camera; `cam5`/`cam6` face sideways.
- `cam2`: fx ≈ 890.7, fy ≈ 891.0, cx ≈ 365.5, cy ≈ 279.2, radtan k1 ≈ −0.21; ~44° × 34° field of view.
- Rectified cam1 + cam3: fx = fy = 896.64, cx = 374.70, cy = 274.34, baseline 0.3284 m.

---

## References

- Z. Teed and J. Deng, "DROID-SLAM: Deep Visual SLAM for Monocular, Stereo, and RGB-D Cameras," *NeurIPS*, 2021. [Code](https://github.com/princeton-vl/DROID-SLAM)
- P. Kaveti et al., "Challenges of Indoor SLAM: A Multi-Modal Multi-Floor Dataset for SLAM Evaluation," *IEEE CASE*, 2023. [Dataset](https://github.com/neufieldrobotics/NUFR-M3F)
- J. Sturm et al., "A Benchmark for the Evaluation of RGB-D SLAM Systems," *IROS*, 2012.
- M. Grupp, "evo: Python package for the evaluation of odometry and SLAM." [Code](https://github.com/MichaelGrupp/evo)
- Q.-Y. Zhou, J. Park, V. Koltun, "Open3D: A Modern Library for 3D Data Processing," 2018. [Code](https://github.com/isl-org/Open3D)