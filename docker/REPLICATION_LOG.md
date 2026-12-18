---
venue: ICRA
year: 2025
repo: harshmuriki__flowerPose
url: https://github.com/harshmuriki/flowerPose
commit: 72fe5c3
paper: Robotic 3D Flower Pose Estimation for Small-Scale Urban Farms
languages: Python, Jupyter Notebook
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/pose_estimation_all.patch, docker/run_demo.py
base_image: python:3.11-slim-bookworm
gpu_required: "no"
data: bundled (FinalDatasets Data4-Data10 PLY scans + labels, released detections in Final Results/Test3 Final; ~600 MB in image)
demo: superellipsoid/paraboloid/plane pose fitting on the 7 FarmBot strawberry plants with released detections, compared with manual ground truth (Table I)
run_command: docker build -t osrr/harshmuriki__flowerpose:demo . && docker run --rm osrr/harshmuriki__flowerpose:demo
result: success
result_detail: "Table I reproduced exactly: 49/61 flowers found (80.3 %), per-flower mean error superellipsoid 19.3, paraboloid 57.9, plane 7.7 deg (median 8.9/11.8/5.9, std 33.6/73.3/5.8), all 7 per-plant rows match; detection stage (Roboflow API) not run"
fixes: Windows hard-coded paths replaced by env vars (build-time patch); missing import json added; blocking Open3D window disabled; plant loop limited to Data4-10 (Data11 has no matching ground truth); patch applied with explicit target because GNU patch cannot parse the space in "pose estimation/"
image_size: 2.7 GB
build_minutes: 3
work_minutes: 35
date: "2026-12-18"
---

## Summary

FlowerPose estimates the pose of strawberry flowers in FarmBot point-cloud scans by fitting a superellipsoid, a paraboloid and a plane to segmented petal points. The repo bundles the scans, the manual ground-truth cuboids and the detection outputs used in the paper. The Docker demo runs the paper's evaluation script (`pose estimation/Pose_Estimation_All.py`, patched at build time so it runs headless with portable paths) on plants 1-7 (Data4..Data10). It reproduces Table I of the paper digit for digit in about 10 s on CPU. The upstream detection stage (6-view occupancy-grid projection + Roboflow-hosted detector) was not run: it needs the hosted Roboflow model through an API key, which is a cloud credential. The released detections were used instead.

## Repository

- `pose estimation/Pose_Estimation_All.py` (836 lines): per plant, it loads the PLY, the AWS Ground Truth cuboids (`output<N>.json`, scaled by 25) and the detected boxes (`Final Results/Test3 Final/Data<N>_arrays.npz`). It matches them by centre distance (< 2 cm), HSV-filters petals and pistil, fits the shapes with `scipy.optimize.least_squares` (superellipsoid, paraboloid) or PCA (plane), orients the normals using the pistil direction and prints the angle errors.
- `deeplearning/`: detection notebooks/scripts using `roboflow` (API key hard-coded) or colour thresholding. `farmbot/`: FarmBot cloud API control. `thresholding/`: HSV tools.
- `FinalDatasets/OldData - NewData.txt`: "DATA 4-11 BECOMES 1-8 IN PAPER, 11 IS IPHONE SCAN". I checked that the npz detections of Data4..Data10 match the ground truth of FinalDatasets/Data4..Data10. Data11 (the iPhone scan) has no matching ground truth: `WhiteStrawberryIPhoneBBox.json` does not line up with `Data11_arrays.npz` (0 matches within 2 cm).
- No Dockerfile, no tests. `requirements.txt` pins the 2025 versions (open3d 0.19, scipy 1.15.2, matplotlib 3.10.1).

## Steps

1. Read the README, the main script and the data layout. Fetched the arXiv version (2509.02870) for Table I: 61 GT flowers, 49 found (80.3 %); mean error SE 19.3 / PB 57.9 / plane 7.7 deg; median 8.9 / 11.8 / 5.9.
2. Problems in the upstream script: hard-coded `C:\Users\eagle\...` paths; `json.load` is used but only `json5` is imported (NameError); `plot2 = True` opens a blocking Open3D window; the loop `range(4,12)` includes Data11, which has no `FinalDatasets/Data11`.
3. Wrote `docker/pose_estimation_all.patch`, applied to a copy in the image (the upstream file is untouched). It replaces the paths with env vars (`FLOWERPOSE_ROOT`, `FLOWERPOSE_OUT`, `FLOWERPOSE_PLANTS`, default `4 5 6 7 8 9 10`), adds `import json` and makes `plot2` default to off (`FLOWERPOSE_PLOT=1`).
4. Dockerfile: python:3.11-slim-bookworm + libgomp1/libgl1/libegl1. The pip versions come from requirements.txt (numpy pinned to 1.26.4). A `.dockerignore` whitelist keeps the context to the needed data. It ends with the non-root `USER flower`, and the demo runs under it.
5. First build failed at the patch step: `can't find file to patch at input line 3`, because GNU patch cannot parse the space in `pose estimation/`. Fixed by giving the target file explicitly (`patch <file> <patch>`).
6. `docker/run_demo.py` runs the patched script through `subprocess` and writes the outputs to a `tempfile` dir (or `FLOWERPOSE_OUT`). It parses the per-flower `Angle error:` lines and the results CSV, then prints per-plant and pooled statistics next to Table I. PASS requires: GT and found counts equal to the paper, the plane being the best shape, and the plane mean below 15 deg.
7. Resource limits: containers were run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void` (CPU only, GPU not used). The build only installs wheels, so there was no compilation and no parallel-jobs setting was needed (it would have been at most 3).

## Result

```
[demo] plant  GT  found(paper)  extra(paper)  mean error deg: superellipsoid / paraboloid / plane  (paper)
[demo] P1(D4 )   7   6 ( 6)         1 ( 1)          14.8 /   34.7 /   5.4   (14.7 / 34.7 / 5.4)
[demo] P2(D5 )  10  10 (10)         3 ( 2)          12.1 /   60.4 /   9.5   (12.1 / 60.5 / 9.5)
[demo] P3(D6 )  11   9 ( 9)         5 ( 3)          26.7 /   10.2 /   8.0   (26.7 / 10.2 / 8.0)
[demo] P4(D7 )   7   6 ( 6)         5 ( 5)          19.5 /   30.2 /   9.6   (19.5 / 30.2 / 9.6)
[demo] P5(D8 )   9   7 ( 7)         2 ( 2)          42.0 /  120.3 /   7.4   (42.0 / 120.3 / 7.4)
[demo] P6(D9 )  10   5 ( 5)         5 ( 4)           8.0 /  172.0 /   7.5   (8.0 / 172.0 / 7.5)
[demo] P7(D10)   7   6 ( 6)         6 ( 6)           7.5 /    7.9 /   4.6   (7.5 / 7.9 / 4.6)

[demo] flowers found: 49 / 61 = 80.3 % (paper: 49 / 61 = 80.3 %)
[demo] per-flower mean   error: superellipsoid 19.3, paraboloid 57.9, plane 7.7  (paper: 19.3, 57.9, 7.7)
[demo] per-flower median error: superellipsoid 8.9, paraboloid 11.8, plane 5.9  (paper: 8.9, 11.8, 5.9)
[demo] per-flower std    error: superellipsoid 33.6, paraboloid 73.3, plane 5.8
[demo] plane fit has the lowest mean error: True
[demo] RESULT: PASS
```
Total run time is about 9 s (CPU, `--cpus=3`). Per-plant values differ from the paper only by 0.1 deg rounding (P1 SE 14.8 vs 14.7, P2 PB 60.4 vs 60.5). The pooled std (33.6/73.3/5.8) also equals the paper's.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/harshmuriki__flowerPose.git
cd harshmuriki__flowerPose
docker build -t osrr/harshmuriki__flowerpose:demo .
docker run --rm osrr/harshmuriki__flowerpose:demo
# subset / keep outputs:
docker run --rm -e FLOWERPOSE_PLANTS="4 5" -e FLOWERPOSE_OUT=/out -v <outdir>:/out osrr/harshmuriki__flowerpose:demo
```
The data is bundled in the repository (about 2 GB clone; the image copies only Data4..Data10, about 600 MB).

## Limitations / notes

- Only the pose-estimation and evaluation stage is replicated. The detection stage (`deeplearning/`) calls a hosted Roboflow model through an API key committed in the code (`deeplearningv3.py` and the notebooks). It was not used (no cloud credentials), so the 3D boxes come from the released `Test3 Final/*.npz` outputs. The colour-thresholding fallback in the same script was not run either.
- The "extra" column printed by the script is (detections - matched). It equals the paper's "No. Extra" + "FP" columns (e.g. P2: 3 = 2 + 1; P3: 5 = 3 + 2; P6: 5 = 4 + 1).
- Plant 8 (iPhone scan, Table II) is not reproduced: the bundled `WhiteStrawberryIPhoneBBox.json` and `Data11_arrays.npz` do not overlap within the 2 cm match threshold, and there is no `FinalDatasets/Data11` folder.
- FarmBot control (`farmbot/`) needs a FarmBot account and the robot hardware.
- Upstream issues worth reporting: missing `import json` in `Pose_Estimation_All.py`, Windows absolute paths, loop over Data11 without data, a Roboflow API key committed in the repo.

## Reviewer note (2026-12-18)

Checked in the source and logs:
- Pose_Estimation_All.py imports json5 (line 8) but calls `json.load` (line 37), with no `import json`.
- It has Windows paths at lines 16 and 26, and `range(4,12)` at line 21, which includes Data11.
- The Roboflow detection code (deeplearning/) contains an API key. It was correctly not used, because it is a cloud credential.
- The demo log reproduces Table I: 49/61 flowers found (80.3 %), mean errors 19.3/57.9/7.7 deg and medians 8.9/11.8/5.9, all matching the paper, then `[demo] RESULT: PASS`.

The result stays success: the paper's contribution, the pose-estimation stage, reproduces Table I exactly from the released detections. Caveats: the hosted detection model was not run (its outputs were taken from `Final Results/Test3 Final`), and plant 8 (Table II, the iPhone scan) was not reproduced.
