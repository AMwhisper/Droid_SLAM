# DROID-SLAM on the NUFR-M3F Indoor Dataset

**EECE 5554 Robotics Sensing and Navigation — Final Project (Northeastern University, Fall 2026)**

Team: _Member A_ · _Member B_ · _Member C_ · _Member D_

We study [DROID-SLAM](https://github.com/princeton-vl/DROID-SLAM) (Teed & Deng, NeurIPS 2021), reproduce its published results on a public benchmark, and then run it on Northeastern's own multi-floor indoor dataset, [NUFR-M3F](https://github.com/neufieldrobotics/NUFR-M3F) (Kaveti et al., IEEE CASE 2023), to see how well it holds up compared to the developers' claims.

---

## Project status

| Task | Status |
|---|---|
| Environment setup (CUDA 12.8 + PyTorch 2.7.1, all CUDA extensions compiled) | ✅ Done |
| Reproduction on TUM-RGBD (9 monocular sequences) | ✅ Done |
| NU data pipeline (download, bag inspection, frame extraction, calibration) | ✅ Done |
| First DROID-SLAM run on NU data (ISEC 4th floor, cam2) | ✅ Done |
| Visualization recordings (TUM cabinet, NU 4th floor) | ✅ Done |
| Quantitative evaluation on NU data (loop-closure drift) | 🔧 In progress |
| Comparison with the developers' claims and the dataset paper's benchmark | 🔧 In progress |
| Stretch goals: full frame rate (`--stride 1`), stereo with cam1 + cam3, a second floor | ⏳ Planned |

**Deadlines:** presentation on Dec 2 · final slides, code, and optional report on Canvas by Dec 12, 10 PM.

---

## Results so far

### Reproduction on TUM-RGBD (monocular, ATE RMSE in meters)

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

Paper numbers are from Table 4 of the DROID-SLAM paper. Our results match the paper on every sequence (equal or slightly better). Likely reasons for the small differences: the official code has been updated since publication, we use much newer PyTorch/CUDA versions, and GPU computation introduces small run-to-run variation. These numbers come from a single run in the default (deterministic) synchronous mode; repeated runs are planned to report mean ± std.

The evaluation uses the same settings as the paper: images resized to 240×320, Sim(3) alignment (rotation, translation, and scale) before computing ATE, since monocular SLAM cannot recover metric scale.

### NU data (ISEC 4th floor, camera cam2)

- 2620 frames at 20 Hz (131 s, ~66 m closed loop). The demo uses `stride=3` by default, so 874 frames were processed and DROID-SLAM kept 73 keyframes.
- Tracking was stable for the whole run, and the trajectory forms a closed loop.
- The first and last frames show the same sign on the wall, confirming that the robot returns to its starting point, so start-to-end distance is a valid drift metric.
- Interesting segments for failure analysis: a long curved corridor, a view across the open atrium with large glass facades (reflective surfaces, very distant depth), and pedestrians walking through the frame (dynamic objects).

---

## Repository structure

```
final_project/
├── scripts/                      # Our own code
│   ├── inspect_bag.py            # List topics, message types, counts, and rates in a ROS bag
│   ├── check_image.py            # Print the encoding of one image topic and save a sample frame
│   ├── extract_frames.py         # Extract one camera's frames from all bags + write DROID-SLAM calib.txt
│   ├── inspect_reconstruction.py # Print the contents of a DROID-SLAM .pth reconstruction
│   └── plot_trajectory.py        # Top-down trajectory plot, loop drift metrics, TUM-format export
├── nufr_m3f/                     # Raw NU data (bags are NOT tracked by Git)
│   ├── isec_4th_floor/           # 5 bag files, ~43 GB total
│   └── cams_calib.yaml           # Kalibr calibration of the 5 front cameras
├── data/                         # Processed data (NOT tracked)
│   └── isec_4th_floor_cam2/
│       ├── images/               # 2620 PNG frames, named by 19-digit nanosecond timestamps
│       ├── calib.txt             # fx fy cx cy k1 k2 p1 p2
│       └── timestamps.txt        # One nanosecond timestamp per frame
├── DROID-SLAM/                   # Official repo, cloned separately (NOT tracked; see setup)
├── results/                      # Reconstructions, trajectories, plots, videos (NOT tracked)
├── .gitignore
├── README.md
└── CLAUDE.md                     # Guide for Claude Code users on the team
```

Large files (bags, extracted frames, reconstructions, videos) are excluded by `.gitignore`. Share them through a drive folder instead of Git.

---

## How to run

Tested on Ubuntu 22.04, RTX 4090 (24 GB), NVIDIA driver 580. DROID-SLAM inference needs a GPU with at least 11 GB of memory.

We use **two separate conda environments**: `nufr` for data processing (no GPU needed) and `droid` for DROID-SLAM. They never import each other; they only exchange files through `data/` and `results/`.

### 1. Data-processing environment (`nufr`)

```bash
conda create -n nufr python=3.10 -y                                  # Lightweight env for data tools
conda activate nufr                                                  # Activate it
pip install -U gdown rosbags opencv-python numpy pyyaml tqdm         # Downloader, ROS bag reader (no ROS needed), image and YAML tools
```

### 2. Download the NU data

The dataset is hosted on Google Drive. Anonymous downloads (gdown) often fail because of the download quota, so we use **rclone with a personal Google account**.

```bash
sudo -v && curl https://rclone.org/install.sh | sudo bash            # Install the latest rclone (the apt version is too old)
rclone config                                                        # Create a remote named "gdrive" (type: drive, scope: drive or drive.readonly)
rclone copy gdrive: nufr_m3f/isec_4th_floor \
       --drive-root-folder-id 1boNtQkpxRmYPAkKPyBxn6hZDB18TUkAy \
       --progress                                                    # Download the ISEC 4th_floor folder (5 bags, ~43 GB)
```

Download `cams_calib.yaml` (ISEC front-camera calibration) from the [dataset page](https://neufieldrobotics.github.io/NUFR-M3F/) into `nufr_m3f/`.

### 3. Extract frames

```bash
python scripts/inspect_bag.py nufr_m3f/isec_4th_floor/2023-03-14-12-12-59_31b.bag    # Optional: inspect topics in one bag
python scripts/extract_frames.py \
       --bag_dir nufr_m3f/isec_4th_floor \
       --calib nufr_m3f/cams_calib.yaml \
       --cam cam2 \
       --out_dir data/isec_4th_floor_cam2                            # Extract all cam2 frames and write calib.txt + timestamps.txt
```

Expected output: 2620 frames. Run all scripts from the project root.

### 4. CUDA toolkit

The CUDA **major** version of the system toolkit (nvcc) must match the one PyTorch was built with. We use CUDA 12.8 + PyTorch 2.7.1 (cu128).

```bash
wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb    # NVIDIA apt repository key
sudo dpkg -i cuda-keyring_1.1-1_all.deb                              # Register the repository
sudo apt update                                                      # Refresh package lists
sudo apt install -y cuda-toolkit-12-8                                # Toolkit only; do NOT install the "cuda" package (it replaces the driver)
```

### 5. DROID-SLAM environment (`droid`)

```bash
conda create -n droid python=3.10 -y                                 # Dedicated env for DROID-SLAM
conda activate droid                                                 # Activate it
```

Make CUDA 12.8 visible **only inside this environment** with conda activation hooks:

```bash
mkdir -p $CONDA_PREFIX/etc/conda/activate.d $CONDA_PREFIX/etc/conda/deactivate.d

cat > $CONDA_PREFIX/etc/conda/activate.d/cuda.sh << 'EOF'
export CUDA_HOME=/usr/local/cuda-12.8
export PATH=/usr/local/cuda-12.8/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda-12.8/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
EOF

cat > $CONDA_PREFIX/etc/conda/deactivate.d/cuda.sh << 'EOF'
export PATH="${PATH//\/usr\/local\/cuda-12.8\/bin:/}"
LD_LIBRARY_PATH="${LD_LIBRARY_PATH//\/usr\/local\/cuda-12.8\/lib64:/}"
LD_LIBRARY_PATH="${LD_LIBRARY_PATH//\/usr\/local\/cuda-12.8\/lib64/}"
export LD_LIBRARY_PATH
unset CUDA_HOME
EOF

conda deactivate && conda activate droid                             # Re-enter so the hook runs
nvcc --version                                                       # Must report release 12.8
```

Clone and build:

```bash
git clone --recursive https://github.com/princeton-vl/DROID-SLAM.git    # Clone with submodules (lietorch, eigen, ...)
cd DROID-SLAM
pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu128    # PyTorch built with CUDA 12.8
python -c "import torch; print(torch.__version__, torch.version.cuda, torch.cuda.is_available())"  # Expect: 2.7.1+cu128 12.8 True
pip install -r requirements.txt                                      # Remaining dependencies
pip install -U setuptools wheel ninja                                # Build tools (ninja makes compiling much faster)
export TORCH_CUDA_ARCH_LIST="8.9"                                    # Only compile for the RTX 4090 (sm_89); change for other GPUs
export MAX_JOBS=8                                                    # Limit parallel jobs to avoid running out of RAM
pip install --no-build-isolation thirdparty/lietorch                 # Lie group library
pip install --no-build-isolation thirdparty/pytorch_scatter          # Scatter operations
pip install --no-build-isolation -e .                                # droid_backends (CUDA bundle adjustment)
pip install moderngl moderngl-window                                 # Visualizer
./tools/download_model.sh                                            # Pretrained weights droid.pth
```

Patch the evaluation scripts for the current `evo` version (see pitfall #10):

```bash
sed -i "s/est_name='traj', *//" evaluation_scripts/test_*.py         # Remove an argument that evo >= 1.38 no longer accepts
```

### 6. Reproduce TUM-RGBD

```bash
cd DROID-SLAM
./tools/download_tum.sh                                              # Downloads into datasets/TUM-RGBD/
./tools/evaluate_tum.sh 2>&1 | tee ../results/tum_eval.txt           # Run all 9 sequences and save the log
grep -E "Running evaluation|rmse" ../results/tum_eval.txt            # Show the ATE (RMSE) per sequence
```

### 7. Run on NU data

```bash
cd DROID-SLAM
python demo.py \
       --imagedir=../data/isec_4th_floor_cam2/images \
       --calib=../data/isec_4th_floor_cam2/calib.txt \
       --reconstruction_path=../results/isec_4th_floor_cam2.pth      # Run with visualization and save the reconstruction
```

Add `--disable_vis` to run without a window, or `--stride=1` to use every frame (the default is every 3rd frame).

### 8. Analyze the trajectory

```bash
cd ..                                                                # Back to the project root
python scripts/inspect_reconstruction.py results/isec_4th_floor_cam2.pth    # Show what the .pth file contains
python scripts/plot_trajectory.py \
       --recon results/isec_4th_floor_cam2.pth \
       --timestamps data/isec_4th_floor_cam2/timestamps.txt \
       --stride 3 \
       --out_prefix results/isec_4th_floor_cam2                     # Top-down plot, loop drift, and a TUM-format trajectory
```

---

## Pitfalls we ran into (and how we fixed them)

### Data

1. **gdown fails on the NU dataset.** Google Drive limits anonymous downloads of large, popular files ("Too many users have viewed or downloaded this file recently"). Every group in the class downloads the same dataset, so the quota is exhausted quickly. Fix: rclone with your own Google account.
2. **The apt version of rclone (1.53) is too old** and showed 0 transferred bytes without a clear error. Fix: install the latest version from rclone.org.
3. **Never share the output of `rclone config show`.** It contains your OAuth `refresh_token`, which gives full access to your Google Drive. If it leaks, revoke rclone's access in your Google account settings and run `rclone config reconnect gdrive:`.
4. **The 4th floor is split across 5 bags** (`31b`, `32`, `33`, `34`, `35a`). The `a`/`b` suffixes mean the floor boundary falls inside that bag. `extract_frames.py` reads all bags as one continuous stream.
5. **ZED topics exist in the ISEC bags, but ZED calibration is only provided for the Snell library dataset.** Use the front camera array (`cam0`–`cam4`) instead.
6. **Images are raw `bgr8`, 720×540.** Reshape them as `(height, width, 3)`, not `(height, step)`. Getting this wrong produces a gray image three times as wide.
7. **Run scripts from the project root.** Relative output paths otherwise end up in unexpected folders.

### Environment

8. **CUDA version mismatch.** Ubuntu 22.04's `nvidia-cuda-toolkit` package is CUDA 11.5, which cannot compile for the RTX 4090 (sm_89 needs ≥ 11.8). The newest NVIDIA toolkit (13.x) has no matching PyTorch build. Use CUDA 12.8 with PyTorch 2.7.1 (cu128). Install `cuda-toolkit-12-8`, never the `cuda` meta-package, which also replaces the driver.
9. **Do not put CUDA paths in `~/.bashrc`.** That affects every project on the machine. Use conda activation hooks instead. Our first version of the hooks saved and restored the whole `PATH`, which wiped `PATH` (even `git` disappeared) when deactivating before the hook had ever run. The final hooks only remove the CUDA entry, which is safe in every case.
10. **`No module named 'torch'` when building extensions.** pip builds packages in an isolated temporary environment that does not contain your PyTorch. Fix: `pip install --no-build-isolation ...` and install `setuptools wheel ninja` yourself.
11. **`ModuleNotFoundError: moderngl`.** The visualizer is optional in the install guide but enabled by default in the demo. Install `moderngl moderngl-window`, or run with `--disable_vis`.
12. **Sample data and EuRoC downloads fail.** `download_sample_data.sh` only partially succeeded for us. The EuRoC download script still points to `robotics.ethz.ch/~asl-datasets/`, which no longer serves files; EuRoC is now hosted on the ETH Research Collection (DOI: 10.3929/ethz-b-000690084). We used TUM-RGBD for reproduction instead.
13. **`ape() got an unexpected keyword argument 'est_name'`.** DROID-SLAM's evaluation scripts were written for an older `evo`; in evo 1.38 `main_ape.ape()` no longer accepts `est_name`. Removing it with the `sed` command above fixes all three scripts (`test_tum.py`, `test_euroc.py`, `test_eth3d.py`). It is only a label and does not affect the ATE.

### Interpreting results

14. **The demo skips frames by default (`stride=3`).** The `tstamps` stored in the reconstruction are indices into the strided sequence, so the original frame index is `tstamp × stride`.
15. **Saved poses are world-to-camera (`T_cw`), stored as `[tx, ty, tz, qx, qy, qz, qw]`.** The camera center is `c = −Rᵀ t`, not `t`. The first keyframe defines the world frame.
16. **Monocular SLAM has no metric scale.** Always use Sim(3) alignment against ground truth, or report scale-free metrics such as drift as a percentage of path length.
17. **Do not judge drift from the shape alone.** The ISEC 4th-floor corridor is genuinely curved, so a curved reconstruction is not by itself evidence of yaw drift. Compare against the dataset's lidar map and the loop-closure error.
18. **The visualizer background is white,** so white walls and floors seem to "disappear". The visualizer also hides low-confidence points, so textureless areas look sparse. This is expected, not a failure.

### Recording videos

19. **GNOME's built-in screencast (`Ctrl+Shift+Alt+R`) stops after 30 seconds by default.** We used OBS instead: one scene with two window captures (input image + visualizer), recorded as `mkv` (survives crashes) and remuxed to `mp4`. Mute desktop audio and disable cursor capture.

---

## Dataset notes (NUFR-M3F, ISEC)

- Cameras: 7 global-shutter cameras at 20 Hz (`/camera_array/cam0..cam6/image_raw`), plus IMUs, a 128-channel Ouster lidar, and a ZED2i.
- Front array: `cam0`–`cam4` in a horizontal line, all facing forward, ~16.4 cm apart (left to right). `cam2` is the center camera. `cam5`/`cam6` face sideways.
- `cam2` intrinsics: fx ≈ 890.7, fy ≈ 891.0, cx ≈ 365.5, cy ≈ 279.2 (pixels), radtan distortion with k1 ≈ −0.21 (strong barrel distortion, must be undistorted).
- Field of view of `cam2`: about 44° horizontal × 34° vertical, which is narrow compared with TUM (~60°) and makes textureless corridors harder.

---

## References

- Z. Teed and J. Deng, "DROID-SLAM: Deep Visual SLAM for Monocular, Stereo, and RGB-D Cameras," *NeurIPS*, 2021. [Code](https://github.com/princeton-vl/DROID-SLAM)
- P. Kaveti et al., "Challenges of Indoor SLAM: A Multi-Modal Multi-Floor Dataset for SLAM Evaluation," *IEEE CASE*, 2023. [Dataset](https://github.com/neufieldrobotics/NUFR-M3F)
- J. Sturm et al., "A Benchmark for the Evaluation of RGB-D SLAM Systems," *IROS*, 2012. (TUM-RGBD)
- M. Grupp, "evo: Python package for the evaluation of odometry and SLAM." [Code](https://github.com/MichaelGrupp/evo)
