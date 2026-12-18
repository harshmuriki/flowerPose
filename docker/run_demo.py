"""Headless FlowerPose demo: pose estimation on the bundled FarmBot scans.

Runs the (patched, headless) `pose estimation/Pose_Estimation_All.py` on plants
Data4..Data10 (paper plants 1..7) with the released flower detections
(`Final Results/Test3 Final/Data<N>_arrays.npz`) and the manually labelled
ground truth (`FinalDatasets/Data<N>/output<N>.json`), then compares the flower
counts and the per-flower normal errors of the three fitted shapes
(superellipsoid, paraboloid, plane) with Table I of the paper.

Environment:
  FLOWERPOSE_SCRIPT  patched script (default /opt/flowerpose/Pose_Estimation_All.py)
  FLOWERPOSE_ROOT    repository root holding FinalDatasets/ and Final Results/
  FLOWERPOSE_OUT     output directory (default: a new temporary directory)
  FLOWERPOSE_PLANTS  plant numbers to run (default "4 5 6 7 8 9 10")
"""
import csv
import os
import re
import subprocess
import sys
import tempfile

import numpy as np

# Table I of the paper (FarmBot scans). Paper plant k = dataset Data(k+3).
PAPER = {
    4: dict(gt=7, found=6, extra=1, err=(14.7, 34.7, 5.4)),
    5: dict(gt=10, found=10, extra=2, err=(12.1, 60.5, 9.5)),
    6: dict(gt=11, found=9, extra=3, err=(26.7, 10.2, 8.0)),
    7: dict(gt=7, found=6, extra=5, err=(19.5, 30.2, 9.6)),
    8: dict(gt=9, found=7, extra=2, err=(42.0, 120.3, 7.4)),
    9: dict(gt=10, found=5, extra=4, err=(8.0, 172.0, 7.5)),
    10: dict(gt=7, found=6, extra=6, err=(7.5, 7.9, 4.6)),
}
PAPER_SUMMARY = {"mean": (19.3, 57.9, 7.7), "median": (8.9, 11.8, 5.9)}
SHAPES = ("superellipsoid", "paraboloid", "plane")
NUM = r"(nan|-?\d+(?:\.\d+)?)"
ANGLE_RE = re.compile(r"Angle error: superellipsoid: %s, paraboloid: %s, plane: %s" % (NUM, NUM, NUM))


def main():
    script = os.environ.get("FLOWERPOSE_SCRIPT", "/opt/flowerpose/Pose_Estimation_All.py")
    out_dir = os.environ.get("FLOWERPOSE_OUT") or tempfile.mkdtemp(prefix="flowerpose_")
    os.makedirs(out_dir, exist_ok=True)
    env = dict(os.environ, FLOWERPOSE_OUT=out_dir, MPLBACKEND="Agg")
    print("[demo] running %s (outputs in %s)" % (script, out_dir), flush=True)
    proc = subprocess.run([sys.executable, script], env=env, capture_output=True, text=True, check=False)
    log_path = os.path.join(out_dir, "pose_estimation.log")
    with open(log_path, "w") as fh:
        fh.write(proc.stdout)
        fh.write(proc.stderr)
    if proc.returncode != 0:
        print(proc.stdout[-3000:])
        print(proc.stderr[-3000:])
        print("[demo] RESULT: FAIL (script exited with %d)" % proc.returncode)
        return 1

    # Per-flower angle errors from stdout
    errors, plant = {}, None
    for line in proc.stdout.splitlines():
        if line.startswith("Plant "):
            plant = int(line.split()[1])
            errors[plant] = []
        match = ANGLE_RE.search(line)
        if match and plant is not None:
            errors[plant].append([float(v) for v in match.groups()])

    # Detection counts from the results CSV written by the script
    counts = {}
    with open(os.path.join(out_dir, "results.csv"), newline="") as fh:
        for row in csv.reader(fh):
            if row and row[0].startswith("Plant "):
                counts[int(row[0].split()[1])] = [int(row[1]), int(row[2]), int(row[3])]

    print("\n[demo] plant  GT  found(paper)  extra(paper)  mean error deg: superellipsoid / paraboloid / plane  (paper)")
    ok_counts = True
    all_err = []
    for num in sorted(counts):
        gt, found, extra = counts[num]
        err = np.array(errors.get(num, []), dtype=float).reshape(-1, 3)
        all_err.append(err)
        means = np.nanmean(err, axis=0) if len(err) else np.full(3, np.nan)
        ref = PAPER.get(num)
        if ref:
            ok_counts &= (gt, found) == (ref["gt"], ref["found"])
            print("[demo] P%d(D%-2d) %3d  %2d (%2d)        %2d (%2d)        %6.1f / %6.1f / %5.1f   (%s)" % (
                num - 3, num, gt, found, ref["found"], extra, ref["extra"], means[0], means[1], means[2],
                " / ".join("%.1f" % e for e in ref["err"])))
        else:
            print("[demo] D%-2d %3d  %2d  %2d  %6.1f / %6.1f / %5.1f" % (num, gt, found, extra, *means))

    all_err = np.vstack(all_err) if all_err else np.empty((0, 3))
    total_gt = sum(c[0] for c in counts.values())
    total_found = sum(c[1] for c in counts.values())
    recall = 100.0 * total_found / max(total_gt, 1)
    stats = {
        "mean": np.nanmean(all_err, axis=0),
        "median": np.nanmedian(all_err, axis=0),
        "std": np.nanstd(all_err, axis=0),
    }
    print("\n[demo] flowers found: %d / %d = %.1f %% (paper: 49 / 61 = 80.3 %%)" % (total_found, total_gt, recall))
    for key in ("mean", "median", "std"):
        ref = PAPER_SUMMARY.get(key)
        print("[demo] per-flower %-6s error: %s%s" % (
            key, ", ".join("%s %.1f" % (s, v) for s, v in zip(SHAPES, stats[key])),
            "  (paper: %s)" % ", ".join("%.1f" % v for v in ref) if ref else ""))
    plane_best = stats["mean"][2] < min(stats["mean"][0], stats["mean"][1])
    print("[demo] plane fit has the lowest mean error: %s" % plane_best)
    print("[demo] full log: %s" % log_path)

    passed = len(counts) > 0 and ok_counts and plane_best and stats["mean"][2] < 15.0
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
