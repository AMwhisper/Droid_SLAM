# DROID-SLAM on the NUFR-M3F Indoor Dataset

**EECE 5554 Robotics Sensing and Navigation — Final Project (Northeastern University, Fall 2026)**

Team: _Member A_ · _Member B_ · _Member C_ · _Member D_

We study [DROID-SLAM](https://github.com/princeton-vl/DROID-SLAM) (Teed & Deng, NeurIPS 2021), reproduce its published results on two public benchmarks (TUM-RGBD and EuRoC), and run it on Northeastern's multi-floor indoor dataset [NUFR-M3F](https://github.com/neufieldrobotics/NUFR-M3F) (Kaveti et al., IEEE CASE 2023) in both **monocular** and **stereo** mode, then compare against the developers' claims.

---

## Project status

| Task | Status |
|---|---|
| Environment setup (CUDA 12.8 + PyTorch 2.7.1, all CUDA extensions compiled) | ✅ Done |
| Reproduction on TUM-RGBD (9 monocular sequences) | ✅ Done |
| **Reproduction on EuRoC Machine Hall (5 sequences, monocular + stereo)** | ✅ Done |
| Run-to-run repeatability check (EuRoC MH04 stereo × 3) | ✅ Done |
| NU data pipeline (download, bag inspection, frame extraction, calibration) | ✅ Done |
| Monocular run on NU data (ISEC 4th floor, cam2) | ✅ Done |
| **Stereo run on NU data (cam1 + cam3, paper Sec. 3.4)** | ✅ Done |
| Loop-closure drift: mono vs. stereo on identical images | ✅ Done |
| Dense point clouds and TSDF meshes (NU mono, NU stereo, EuRoC MH01 mono) | ✅ Done |
| Visualization recordings (TUM cabinet, NU mono, NU TSDF mesh, EuRoC MH01 mono) | ✅ Done |
| Per-pixel diagnosis of why NU depth is dropped (`diagnose_depth.py`) | 🔧 Run on NU and EuRoC (`results/diag_*`); findings not yet written up |
| Comparison with the dataset's lidar map and the dataset paper's benchmark | 🔧 In progress |
| Why EuRoC MH04 stereo is ~2× worse than the paper | 🔧 Open |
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

Paper numbers are from Table 4 of the DROID-SLAM paper. Our results match the paper on every sequence (equal or slightly better), with the same evaluation settings (240×320 input, Sim(3) alignment). Runs in the default synchronous mode are reproducible (three EuRoC MH04 stereo runs agreed within 0.04 mm, see below), so the differences from the paper most likely come from the updated official code and much newer PyTorch/CUDA, not from randomness.

### 2. Reproduction on EuRoC Machine Hall (ATE RMSE in meters)

| Sequence | Paper mono (Table 3) | Ours mono | Paper stereo (Table 5) | Ours stereo |
|---|---|---|---|---|
| MH01 easy | 0.013 | 0.012 | 0.015 | 0.012 |
| MH02 easy | 0.014 | 0.012 | 0.013 | 0.012 |
| MH03 medium | 0.022 | 0.022 | 0.035 | 0.022 |
| MH04 difficult | 0.043 | 0.047 | 0.048 | **0.093** |
| MH05 difficult | 0.043 | 0.043 | 0.040 | 0.041 |
| **Average** | **0.027** | **0.027** | **0.030** | **0.036** |

Official `evaluation_scripts/test_euroc.py` (320×512 input, every 2nd frame tracked, Sim(3) alignment; stereo trajectories rescaled by 1.10). Logs in `results/euroc/`.

- **Monocular reproduces the paper almost exactly:** average 0.0270 m vs. 0.027 m, every sequence within a few millimeters.
- **Stereo matches on 4 of 5 sequences.** MH04 is the exception: 0.093 m vs. 0.048 m in the paper, and worse than our own monocular run (0.047 m).
- **The MH04 result is systematic, not noise.** Three runs gave 0.092650, 0.092668, and 0.092628 m. Possible causes, both unverified: (1) EuRoC's two cameras use independent automatic exposure, so stereo pairs can differ in brightness (a known issue listed on the dataset page), and MH04 has dark segments; (2) changes in the code or default parameters since the paper.
- **Why stereo is not better than mono on EuRoC (in the paper too):** the evaluation uses Sim(3) alignment for both modes, which removes stereo's main advantage, metric scale. EuRoC sequences are also short and keep revisiting the same hall, so monocular scale drift has little room to accumulate. On NU's 66 m loop (next section) the picture is very different.

### 3. NU data, ISEC 4th floor: monocular vs. stereo

Same sequence, same network weights, same rectified images; only the input mode differs (`run_droid_stereo.py`, stride 2).

| Mode | Path length | Loop-closure error | Error / path length |
|---|---|---|---|
| Monocular (rectified cam1) | 66.00 m *(assumed; scale is unobservable)* | 2.73 m | 4.14 % |
| **Stereo (cam1 + cam3)** | **65.80 m** *(measured)* | **0.08 m** | **0.12 %** |

- **Stereo recovers metric scale.** The measured path length (65.80 m) agrees with the dataset's stated ~66 m, which validates the whole chain: Kalibr calibration → rectification → 0.3284 m baseline → rescaling from DROID-SLAM's internal baseline.
- **Drift drops about 34×.** The error ratio d/L is scale-free, so this comparison does not depend on the assumed 66 m. Monocular drift is dominated by scale drift over the 66 m loop; the fixed stereo baseline constrains scale in every frame.
- The robot ends in front of the same sign it started at, but not at exactly the same spot, so 0.08 m is an upper bound on stereo drift.
- Both runs show ~0.2 m of vertical spread. Since two independent depth sources agree, this is more likely a small camera tilt (well under 1°) than drift. Not yet verified (see open tasks).
- Mono and stereo reconstruct the same curved corridor, which supports that the corridor is genuinely curved rather than bent by yaw drift.
- Together with EuRoC: **stereo matters on long trajectories and when metric scale is evaluated**, not on short, revisiting sequences scored after Sim(3) alignment.

### 4. Dense reconstruction

| | NU mono (cam2, `demo.py`) | NU stereo (cam1 + cam3) | EuRoC MH01 mono (`demo.py`) |
|---|---|---|---|
| Keyframes | 73 | 92 | 131 |
| Depth map | 384×512 | 384×512 | 352×552 |
| Pixels passing multi-view consistency (all keyframes) | 56.8 % | 63.3 % | 65.7 % |
| Points after cleanup | 1.21 M | 1.76 M | 2.74 M |
| TSDF voxel | 0.0142 (arbitrary units) | 4.7 cm (metric) | 0.0333 (arbitrary units) |
| TSDF mesh | 268,274 triangles | 348,791 triangles | 685,135 triangles |

Default exporter settings, no `--max_depth`; consistency = kept pixels / (keyframes × H × W), from the exporter's `points:` line (raw counts 8,150,828, 11,454,684, and 16,731,914). Columns differ in camera, stride, and scene size, so these numbers are indicative, and triangle counts are not comparable across columns. Stereo keeps somewhat more pixels than mono on NU, in the direction our analysis predicts: with forward motion, parallax is Δx ≈ x·t/Z, so points near the image center and far away get almost no monocular parallax, while stereo disparity d = f·b/Z does not depend on motion.

**EuRoC vs. NU.** With the same algorithm, filters, and exporter, the EuRoC machine hall gives an almost complete mesh (pipes, machines, railings), while the NU corridor has large holes. Yet the overall kept fraction is only ~9 points higher on EuRoC (65.7 % vs. 56.8 %). So *how many* pixels survive does not explain the difference; *where* they are does. EuRoC's camera keeps revisiting nearby, cluttered structure from many angles with a wide field of view (~79° vs. ~44° for NU cam2), while NU's robot drives forward through each place once.

**Why NU has holes (open question, hypotheses under test).**
1. *Textureless walls:* on plain white surfaces the correlation volume has no clear peak, confidence is low, and depth is unreliable. However, ISEC's walls are regularly broken up by doors and nameplates that can anchor the estimate, so this alone may not explain the holes.
2. *No nearby surfaces:* along the straightaway beside the central atrium, one side of the corridor is open space and glass railing; the only surfaces in view are tens of meters away. Our own filters (`--max_depth_factor`, `--max_depth`) remove such far points by design, and stereo depth error grows as Z², so far points also tend to fail the consistency check.

`scripts/diagnose_depth.py` labels every dropped pixel with its reason (no depth, beyond the relative or absolute depth cap, not seen by enough neighbors, inconsistent depth), bins the results by image texture and by relative depth, and maps them along the trajectory, which separates these hypotheses.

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
│   ├── run_droid_stereo.py        # DROID-SLAM stereo/mono runner; metric rescaling; optional .pth; <out>.args.json run record
│   ├── inspect_reconstruction.py  # Contents of a DROID-SLAM .pth reconstruction
│   ├── plot_trajectory.py         # Top-down plot + loop drift from a .pth (keyframes only)
│   ├── loop_drift.py              # Loop drift table + overlaid top-down plot from TUM trajectories
│   ├── export_pointcloud.py       # Consistency-filtered point cloud, Poisson mesh, TSDF mesh
│   ├── diagnose_depth.py          # Why pixels are dropped: per-pixel reasons, texture/depth bins, overlays
│   ├── mesh_support.py            # Color a mesh by distance to its source cloud (finds invented Poisson surfaces)
│   └── debug/
│       └── tsdf_sanity.py         # Legacy vs. tensor Open3D TSDF on a synthetic plane (pitfall 25)
├── nufr_m3f/                      # Raw NU data (bags NOT tracked)
│   ├── isec_4th_floor/            # 5 bag files, ~43 GB
│   └── cams_calib.yaml            # Kalibr calibration of the 5 front cameras
├── data/                          # Processed data (NOT tracked)
│   ├── isec_4th_floor_cam2/       # images/, calib.txt, timestamps.txt
│   └── isec_4th_floor_stereo_c1c3/    # left/, right/, calib.txt, timestamps.txt, stereo.json, stereo_check.png
├── DROID-SLAM/                    # Official repo, cloned separately (NOT tracked)
│   └── datasets/EuRoC/            # MH_01_easy ... MH_05_difficult (ASL format), downloaded separately
├── results/                       # Trajectories, reconstructions, meshes, plots, logs, videos (NOT tracked)
├── .gitignore
├── README.md
└── CLAUDE.md                      # Local guide for Claude Code (NOT tracked; each user keeps their own)
```

---

## How to run

Tested on Ubuntu 22.04, RTX 4090 (24 GB), NVIDIA driver 580. Two conda environments: `nufr` (data processing, no GPU) and `droid` (DROID-SLAM). They only exchange files through `data/` and `results/`. Run all scripts from the project root unless noted.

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

### 4. Reproduce EuRoC Machine Hall (env: `droid`)

Download the Machine Hall archive (~12 GB) from the [ETH Research Collection](https://www.research-collection.ethz.ch/entities/researchdata/bcaf173e-5dac-484b-bc37-faf97a594f1f). The page's download button is a front-end route that `wget` cannot use (HTTP 500); the REST endpoint below serves the same file.

```bash
cd DROID-SLAM && mkdir -p datasets/EuRoC && cd datasets/EuRoC
wget -c -O machine_hall.zip \
     "https://www.research-collection.ethz.ch/server/api/core/bitstreams/7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/content"
unzip machine_hall.zip "machine_hall/*/*.zip" -d .                   # Only the ASL-format zips (~5.5 GB), skip the .bag files
for seq in MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult; do
  unzip -q machine_hall/$seq/$seq.zip -d $seq                        # -> datasets/EuRoC/<seq>/mav0/...
done
cd ../..                                                             # Back to DROID-SLAM/
```

Ground truth is in `DROID-SLAM/data/euroc_groundtruth/` (from the sample-data download). Evaluate mono and stereo:

```bash
mkdir -p ../results/euroc
for seq in MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult; do
  for mode in mono stereo; do
    flag=$([ "$mode" = stereo ] && echo "--stereo")
    python evaluation_scripts/test_euroc.py --datapath=datasets/EuRoC/$seq \
           --gt=data/euroc_groundtruth/$seq.txt --weights=droid.pth \
           --disable_vis $flag 2>&1 | tee ../results/euroc/${seq}_${mode}.txt
  done
done
grep -H "rmse" ../results/euroc/*.txt
```

Visualization and a reconstruction for meshing (monocular; `--t0=150` skips the drone sitting on the ground):

```bash
python demo.py --imagedir=datasets/EuRoC/MH_01_easy/mav0/cam0/data --calib=calib/euroc.txt \
       --t0=150 --reconstruction_path=../results/euroc_mh01_mono.pth && cd ..
python scripts/export_pointcloud.py --recon results/euroc_mh01_mono.pth --out_prefix results/euroc_mh01_mono --tsdf --view
```

### 5. Monocular NU run (cam2)

```bash
conda activate nufr
python scripts/extract_frames.py --bag_dir nufr_m3f/isec_4th_floor --calib nufr_m3f/cams_calib.yaml \
       --cam cam2 --out_dir data/isec_4th_floor_cam2                 # 2620 frames + calib.txt + timestamps.txt
conda activate droid && cd DROID-SLAM
python demo.py --imagedir=../data/isec_4th_floor_cam2/images --calib=../data/isec_4th_floor_cam2/calib.txt \
       --reconstruction_path=../results/isec_4th_floor_cam2.pth && cd ..
```

### 6. Stereo NU run (cam1 + cam3)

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

Keyframe-density variants used for the hole analysis (same rectified data; only the listed options differ from the defaults stride 2, `--filter_thresh 2.4`, `--keyframe_thresh 3.5`, `--buffer 512`):

```bash
python scripts/run_droid_stereo.py --data_dir data/isec_4th_floor_stereo_c1c3 \
       --out results/nu_c1c3_stereo_kf2.txt --reconstruction_path results/nu_c1c3_stereo_kf2.pth \
       --keyframe_thresh 2.0 --disable_vis                  # 161 keyframes (default run: 92)
python scripts/run_droid_stereo.py --data_dir data/isec_4th_floor_stereo_c1c3 \
       --out results/nu_c1c3_stereo_dense.txt --reconstruction_path results/nu_c1c3_stereo_dense.pth \
       --stride 1 --filter_thresh 1.0 --keyframe_thresh 1.0 --buffer 1024 --disable_vis    # 289 keyframes
```

These three runs predate automatic run records, so their parameters were reconstructed and checked against the files: the script was last changed before all three runs (defaults unchanged); the keyframe counts are 92 / 161 / 289; and the stride is visible in the saved `tstamps` (dense has odd frame indices and a minimum gap of 1, the other two only even indices). `--keyframe_thresh`, `--filter_thresh`, and `--buffer` cannot be checked from the files (only `--buffer` ≥ 289 is certain).

Every run now writes `<out>.args.json` next to the trajectory (e.g. `results/nu_c1c3_stereo_dense.args.json`) with all parameters, the command line, the keyframe count, the metric scale, and the git commit. Cite these files rather than shell history. Add `--show_images` to watch the input frames (left | right) in an OpenCV window while tracking.

### 7. Point clouds and meshes (env: `droid`)

```bash
python scripts/export_pointcloud.py --recon results/nu_c1c3_stereo.pth --scale 3.2838 --max_depth 8 \
       --out_prefix results/nu_c1c3_stereo_tsdf_cap8m --tsdf --view  # Stereo TSDF mesh in meters, depth capped at 8 m
python scripts/export_pointcloud.py --recon results/isec_4th_floor_cam2.pth \
       --out_prefix results/isec_4th_floor_cam2 --tsdf --view        # Mono TSDF mesh (arbitrary scale)
```

`--scale` must be `baseline / 0.1` for stereo reconstructions (3.2838 here, from `stereo.json`), because `.pth` files are saved in DROID-SLAM's internal units. Use `--mesh` for a Poisson mesh instead of TSDF. `--max_depth` is an absolute cap in output units (meters after `--scale`); `--max_depth_factor` (default 3) is relative to each keyframe's median depth. Run `python scripts/export_pointcloud.py --help` for filtering and TSDF parameters. Existing files with the same `--out_prefix` are overwritten.

TSDF options: `--tsdf_voxel` (default 1.5× the point-cloud voxel), `--tsdf_trunc` (truncation band in voxels, default 4), `--tsdf_min_weight` (minimum number of keyframes that observed a surface, default 2). The voxel-block size is chosen automatically from `--tsdf_trunc` (8³ up to trunc 4, 16³ up to 8, ...) and printed in the `tsdf:` line; see pitfall 26.

To check which parts of a Poisson mesh are backed by data and which were invented by hole filling:

```bash
python scripts/mesh_support.py --mesh results/nu_c1c3_stereo_dense_poisson_mesh.ply \
       --cloud results/nu_c1c3_stereo_dense_poisson_cloud.ply --near 0.05 --far 0.15 --view    # Green = supported, red = invented
```

### 8. Diagnose dropped depth (env: `droid`)

```bash
python scripts/diagnose_depth.py --recon results/nu_c1c3_stereo.pth --scale 3.2838 --out_dir results/diag_nu_stereo
python scripts/diagnose_depth.py --recon results/isec_4th_floor_cam2.pth --out_dir results/diag_nu_mono
python scripts/diagnose_depth.py --recon results/euroc_mh01_mono.pth --out_dir results/diag_euroc_mh01
```

It uses the exporter's exact rules and defaults; the printed "kept" percentage must match the exporter (56.8 %, 63.3 %, 65.7 %). Outputs: `per_frame.csv`, `categories_vs_path.png`, `topdown_kept.png`, `texture_depth.png`, and color-coded `overlays/` for the 3 worst and 3 best keyframes (or `--frames i j k`).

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
12. **The EuRoC download script points to a dead server.** EuRoC is now on the ETH Research Collection (DOI 10.3929/ethz-b-000690084). Its download button is a front-end route that returns HTTP 500 to `wget`; use the DSpace REST endpoint `/server/api/core/bitstreams/<id>/content` instead (section 4). The Machine Hall archive contains both a `.bag` and an ASL `.zip` per sequence; extract only the zips.
13. **`ape() got an unexpected keyword argument 'est_name'`** with evo 1.38. Remove the argument from `evaluation_scripts/test_*.py` (only a label; ATE unaffected).

### Interpreting results

14. **`tstamps` mean different things per runner.** `demo.py` (default `stride=3`) stores indices into the strided sequence (original frame = `tstamp × stride`); `run_droid_stereo.py` yields `stride × t`, so its `tstamps` are already original frame indices (use `plot_trajectory.py --stride 1` on its `.pth` files).
15. **Saved poses are world-to-camera** `[tx, ty, tz, qx, qy, qz, qw]`; camera center is `c = −Rᵀt`. `droid.terminate()` returns camera-to-world poses for every frame instead.
16. **Monocular SLAM has no metric scale.** Use Sim(3) alignment or scale-free metrics (drift / path length).
17. **Don't judge drift from shape alone.** The ISEC 4th-floor corridor is genuinely curved; mono and stereo agree on it.
18. **The live visualizer is misleading about density:** white background, 1/8-resolution depth, and confidence filtering. Export full-resolution depth instead (section 7).

### Stereo

19. **DROID-SLAM's stereo baseline is hard-coded to 0.1** (`src/droid_kernels.cu`, `tij[0] = -0.1`; the EuRoC script multiplies trajectories by 1.10 = 0.110 m / 0.1). Rectify first, then rescale the trajectory by `baseline / 0.1`.
20. **The left camera must be physically on the left.** Camera indices increase from left to right, so use `--left 1 --right 3`. `extract_stereo.py` asserts a positive baseline.
21. **Pair stereo frames by timestamp, not index.** Per-bag message counts differ by one. cam1 and cam3 turned out to be hardware-synchronized (0 ms offset across all 2620 pairs).
22. **Pass the translation to `cv2.stereoRectify` as a 3×1 column.** Some OpenCV versions (e.g. 5.0) reject a 1-D array; `extract_stereo.py` reshapes it to be safe.
23. **Saved depth is all zeros unless upsampling is on.** `disps_up` is only filled with `--upsample`; `run_droid_stereo.py` enables it automatically when `--reconstruction_path` is given.
24. **`.pth` files are in DROID-SLAM's internal units** and store intrinsics at 1/8 resolution. Pass `--scale` to the exporter for meters; it detects the intrinsics scale automatically.

### Meshing

25. **Open3D 0.20's legacy `ScalableTSDFVolume` returns nothing for small voxels.** A synthetic slanted plane gave 0 points at voxel ≤ 0.05 and ~160 points at 0.1. Monocular DROID-SLAM's tiny scale (typical depth ~1.4) gives an automatic voxel of 0.014, so fusion was always empty, and stereo's 0.047 m was just below the threshold too. Fixed by switching to the tensor API `o3d.t.geometry.VoxelBlockGrid` (GPU if available). Reproduce with `python scripts/debug/tsdf_sanity.py`.
26. **`VoxelBlockGrid` allocates blocks from a subsampled depth image.** After consistency filtering the depth is sparse, the samples can all hit zeros ("No block is touched"), and blocks get under-allocated (mono: 9,016 → 20,742 blocks after the fix). Allocate blocks from back-projected valid points instead. That point-cloud overload reserves only 8 blocks per point (2 per axis), so a truncation band wider than a block (`--tsdf_trunc 8` with 8³ blocks) overflows it and crashes with "CUDA illegal memory access"; the exporter now picks the block size automatically (16³ for `--tsdf_trunc 8`).
27. **Far-range streaks:** stereo depth error grows as Z². Cap depth with `--max_depth` (meters).
28. **argparse prefix matching silently changed a parameter.** Before `--max_depth` existed, `--max_depth 8` was accepted as an abbreviation of `--max_depth_factor 8` (8× median depth, looser than the default 3×), so the old `results/nu_c1c3_stereo_tsdf_8m_*` files were not depth-capped at 8 m. The exporter now sets `allow_abbrev=False`; regenerate them with the section 7 command, which writes to the new prefix `results/nu_c1c3_stereo_tsdf_cap8m` and leaves the old files untouched.
29. **Holes in the NU mesh are not explained yet.** Textureless walls and the lack of nearby surfaces beside the atrium (plus our own depth caps) are both candidates; see Results §4 and `diagnose_depth.py`. Don't present either as the cause until the diagnosis results in `results/diag_*` are analyzed and written up.

### Workflow

30. **GNOME screencast stops after 30 s.** Use OBS (one scene, two window captures, `mkv` remuxed to `mp4`, desktop audio muted, cursor capture off).
31. **After downloading an updated script, confirm it replaced the old one** (`grep` for a new keyword). We lost time three times running an old version.
32. **Claude Code's scratchpad lives under `/tmp`** and may be cleared on reboot. Regenerate final outputs into `results/` under new names.

### Evaluation

33. **The exporter's progress line `kept X%` is the last keyframe only.** Overall kept fraction = raw points from the `points:` line / (keyframes × H × W). Using the last-frame value once made stereo look like 81 % instead of 63 %.
34. **Synchronous runs are reproducible.** Three EuRoC MH04 stereo runs differed by less than 0.1 mm, so repeating runs to get a standard deviation is not informative; differences from the paper point to code and library versions instead.
35. **`test_euroc.py` scores stereo with Sim(3) alignment too** (`correct_scale=True`), which hides stereo's metric-scale advantage. Use an SE(3) alignment (`correct_scale=False`) to evaluate stereo's metric accuracy.

---

## Dataset notes

**NUFR-M3F (ISEC)**
- 7 global-shutter cameras at 20 Hz (`/camera_array/cam0..cam6/image_raw`), IMUs, 128-channel Ouster lidar, ZED2i.
- Front array `cam0`–`cam4`: one horizontal line, all facing forward, ~16.4 cm apart, left to right. `cam2` is the center camera; `cam5`/`cam6` face sideways.
- `cam2`: fx ≈ 890.7, fy ≈ 891.0, cx ≈ 365.5, cy ≈ 279.2, radtan k1 ≈ −0.21; ~44° × 34° field of view.
- Rectified cam1 + cam3: fx = fy = 896.64, cx = 374.70, cy = 274.34, baseline 0.3284 m.

**EuRoC (Machine Hall)**
- Global-shutter monochrome stereo at 20 Hz, 752×480, baseline ~0.110 m; left camera fx ≈ 458.7, giving ~79° horizontal field of view.
- Cameras use independent automatic exposure, so stereo pairs can differ in brightness (known issue listed on the dataset page).

---

## References

- Z. Teed and J. Deng, "DROID-SLAM: Deep Visual SLAM for Monocular, Stereo, and RGB-D Cameras," *NeurIPS*, 2021. [Code](https://github.com/princeton-vl/DROID-SLAM)
- P. Kaveti et al., "Challenges of Indoor SLAM: A Multi-Modal Multi-Floor Dataset for SLAM Evaluation," *IEEE CASE*, 2023. [Dataset](https://github.com/neufieldrobotics/NUFR-M3F)
- M. Burri et al., "The EuRoC micro aerial vehicle datasets," *International Journal of Robotics Research*, 35(10), 2016. [Dataset](https://projects.asl.ethz.ch/datasets/euroc-mav/)
- J. Sturm et al., "A Benchmark for the Evaluation of RGB-D SLAM Systems," *IROS*, 2012.
- M. Grupp, "evo: Python package for the evaluation of odometry and SLAM." [Code](https://github.com/MichaelGrupp/evo)
- Q.-Y. Zhou, J. Park, V. Koltun, "Open3D: A Modern Library for 3D Data Processing," 2018. [Code](https://github.com/isl-org/Open3D)
