# CLAUDE.md

Guidance for Claude Code when working in this repository. Read README.md for the full background, results, and pitfall list.

## Project context

- Course final project (EECE 5554, Northeastern). Team of 4; everyone presents for equal time.
- Goal: read the DROID-SLAM paper, run the official code on the developer's data, run it on NU data (NUFR-M3F dataset, ISEC 4th floor), and compare against the developers' claims.
- Deadlines: presentation Dec 2 (focus on project description, algorithm analysis, and reproduction); final slides + all code + optional 2–3 page report due on Canvas Dec 12, 10 PM.
- Current state: environment works, TUM-RGBD reproduction done (avg ATE 0.029 m vs. 0.038 m in the paper), first NU run done. Open work: quantitative NU evaluation (loop-closure drift), comparison with the dataset paper's benchmark, stretch goals.

## Repository layout

- `scripts/` — our code. All new analysis code goes here.
- `nufr_m3f/` — raw NU bags (~43 GB, untracked) and `cams_calib.yaml` (tracked).
- `data/<sequence>_<camera>/` — extracted frames (`images/`), `calib.txt`, `timestamps.txt`. Untracked.
- `DROID-SLAM/` — official repo cloned separately. Untracked. Treat as third-party code.
- `results/` — reconstructions (`.pth`), trajectories, plots, logs, videos. Untracked.

## Environments

There are two conda environments. Always activate the right one before running anything.

- `nufr`: data processing (rosbags, OpenCV, numpy, pyyaml). No GPU. Used by `inspect_bag.py`, `check_image.py`, `extract_frames.py`.
- `droid`: DROID-SLAM (PyTorch 2.7.1 + cu128, CUDA 12.8 via conda activation hooks). Used by `DROID-SLAM/*.py`, `inspect_reconstruction.py`, `plot_trajectory.py` (needs torch).

The environments only exchange files through `data/` and `results/`. Do not install packages from one environment's purpose into the other. Never install anything that changes the PyTorch or CUDA version in `droid`.

DROID-SLAM only runs on the RTX 4090 machine where `droid` is set up. On other machines, work on analysis scripts using existing files in `results/`.

## Common commands

Run everything from the project root unless noted.

```bash
# Extract frames from a floor's bags (env: nufr)
python scripts/extract_frames.py --bag_dir nufr_m3f/isec_4th_floor --calib nufr_m3f/cams_calib.yaml --cam cam2 --out_dir data/isec_4th_floor_cam2

# Run DROID-SLAM on NU data (env: droid, run inside DROID-SLAM/)
cd DROID-SLAM && python demo.py --imagedir=../data/isec_4th_floor_cam2/images --calib=../data/isec_4th_floor_cam2/calib.txt --reconstruction_path=../results/isec_4th_floor_cam2.pth --disable_vis

# Reproduce TUM-RGBD (env: droid, run inside DROID-SLAM/)
./tools/evaluate_tum.sh 2>&1 | tee ../results/tum_eval.txt

# Analyze a reconstruction (env: droid)
python scripts/inspect_reconstruction.py results/isec_4th_floor_cam2.pth
python scripts/plot_trajectory.py --recon results/isec_4th_floor_cam2.pth --timestamps data/isec_4th_floor_cam2/timestamps.txt --stride 3 --out_prefix results/isec_4th_floor_cam2
```

## Data and convention facts (verified)

- NU bags: cameras `/camera_array/cam0..cam6/image_raw`, `sensor_msgs/Image`, encoding `bgr8`, 720×540, 20 Hz. Reshape as `(height, width, 3)`.
- ISEC 4th floor = 5 bags (`31b, 32, 33, 34, 35a`), 2620 frames for one camera, ~131 s, ~66 m closed loop. First and last frames show the same sign, so the robot returns to the start.
- Front cameras `cam0`–`cam4` form a horizontal line, ~16.4 cm apart, left to right. `cam2` is the center camera. `cam5`/`cam6` are side-facing. ZED topics exist but ISEC has no ZED calibration; do not use them.
- `cams_calib.yaml` is Kalibr format. `T_cn_cnm1` maps points from camera n−1 to camera n. Distortion model is radtan `[k1, k2, p1, p2]`, which matches OpenCV and DROID-SLAM's calib format.
- DROID-SLAM `calib.txt` format: one line, `fx fy cx cy k1 k2 p1 p2`. Calibration is given at full resolution; the demo rescales intrinsics internally. If images are resized before running, scale fx, fy, cx, cy by the same factor (not the distortion coefficients).
- Frame filenames are 19-digit zero-padded nanosecond timestamps so that alphabetical order equals time order. Keep this convention.
- `demo.py` uses `stride=3` by default. Reconstruction `tstamps` are indices into the strided sequence: original frame index = `tstamp * stride`.
- Reconstruction `poses` are world-to-camera (`T_cw`), shape `(N, 7)`, order `[tx, ty, tz, qx, qy, qz, qw]` (quaternion w last). Camera center is `c = -R^T t`. World frame = first keyframe. Camera axes: x right, y down, z forward, so the ground plane is roughly x–z (plot x vs. z for top-down views).
- Monocular results have arbitrary scale. Use Sim(3) alignment (`align=True, correct_scale=True` in evo) or scale-free metrics (drift / path length).

## Rules

- Never commit bags, extracted frames, `.pth` files, videos, or anything large. Check `git status` before every commit. `.gitignore` already excludes `*.bag`, `data/`, `results/`, `DROID-SLAM/`, `*.png`.
- Do not modify files inside `DROID-SLAM/` unless necessary. Every change there must be recorded in README.md (pitfalls section), because `DROID-SLAM/` is not tracked and teammates must be able to reproduce the patch. Current patch: remove `est_name='traj', ` from `evaluation_scripts/test_*.py` (evo 1.38 compatibility).
- Never print or log credentials (for example, `rclone config show` contains OAuth tokens).
- Do not delete or overwrite anything in `nufr_m3f/`, `data/`, or `results/` without asking. Re-downloading the bags takes hours.
- When something fails, find the root cause before changing code. Check the installed library version and its actual API (for example with `inspect.signature`) instead of guessing.
- Do not make claims about results that have not been computed. If a number is needed for slides, compute it from files in `results/` and state which file it came from.

## Code style

- Python 3.10, scripts runnable from the project root with `argparse` for all paths and parameters. No hard-coded absolute paths.
- Comment every non-trivial line in English, in the style of the existing scripts.
- Save figures at `dpi=200` to `results/` with descriptive names (`<sequence>_<camera>_<what>.png`) so they can go straight into slides.
- Export trajectories in TUM format (`timestamp tx ty tz qx qy qz qw`, camera-to-world, seconds) so they work with `evo`.

## Open tasks (good places to help)

1. Run `plot_trajectory.py` on the NU reconstruction and report loop drift (absolute, scale-corrected, and as a percentage of path length).
2. Compare the NU result against the DROID-SLAM benchmark in the NUFR-M3F paper and the dataset's lidar map.
3. Repeat the TUM evaluation 2–3 times and report mean ± std per sequence.
4. Failure analysis on NU: curved corridor, atrium with glass facades, pedestrians. Relate each to the method (dense optical flow, confidence weights, keyframe selection).
5. Stretch: `--stride=1`; stereo with rectified `cam1` + `cam3` (~32.8 cm baseline); a second floor (ISEC 1st floor is the other small sequence, ~43 GB).
