"""Replay one single-camera recording through matched AutoURDF variants."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

from evaluation.compare_models import axis_errors
from experiments.scene import K, camera, render, trajectory
from RealWorld.preprocess import project

ROOT = Path(__file__).resolve().parents[1]
RAW = Path("data/raw/fixed_cam_arm/4_deg_20_cams/V0000")
MODES = {"baseline": [], "masked": ["--visibility"],
         "proposed": ["--visibility", "--hold_hidden"]}


def generate(out, args, cfg):
    out.mkdir(parents=True, exist_ok=False)
    rng = np.random.default_rng(args.seed)
    q = trajectory(args.seed, args.frames)
    eye, R = camera(args.azimuth)
    manifest = dict(options=vars(args), eye=eye.tolist(), world_to_camera=R.tolist(),
                    K=K.tolist(), angles_rad=q.tolist(), frames=[])
    for i, (depth, labels, axes) in enumerate(render(
            args.scene, q, args.azimuth, ROOT/cfg["wx200_5"]["gt"])):
        mask = labels >= 0
        before = int(mask.sum())
        # Same initial frame across occlusion levels. Remove a vertical band
        # for the middle third of the sequence, without adding object points.
        if args.frames//3 <= i < 2*args.frames//3 and args.strip and before:
            center = int(np.median(np.nonzero(mask)[1]))
            mask[:, max(0, center-args.strip//2):center+(args.strip+1)//2] = False
        depth = np.where(mask, depth, 0.).astype(np.float32)
        depth[mask] += rng.normal(0, args.noise_mm/1000, depth.shape)[mask]
        xyz = project(depth, K, mask)
        if len(xyz) < args.points:
            raise ValueError(f"Frame {i}: {len(xyz)} pixels. Reduce --points or --strip in a new run")
        ids = np.argsort(rng.random(depth.shape)[mask])[:args.points]
        d = out / "frames" / f"{i:04}"
        d.mkdir(parents=True)
        header = f"ply\nformat ascii 1.0\nelement vertex {args.points}\nproperty float x\nproperty float y\nproperty float z\nend_header"
        np.savetxt(d/"robot.ply", xyz[ids], header=header, comments="", fmt="%.8f")
        np.savez_compressed(d/"camera.npz", depth=depth, K=K)
        manifest["frames"].append(dict(visible=len(xyz), removed=before-len(xyz),
            pixels_by_link=np.bincount(labels[mask], minlength=6).tolist()))
        if i == 0:
            np.savez(out/"truth.npz", xyz=xyz[ids], labels=labels[mask][ids], axes=axes)
    (out/"scene.json").write_text(json.dumps(manifest, indent=2, default=str))


def score(truth, points, membership, edges):
    """Assign links by first-frame overlap, never by the errors being scored."""
    dist, idx = cKDTree(truth["xyz"]).query(points)
    if len(idx) != len(truth["xyz"]) or dist.max() > 1e-5 or len(np.unique(idx)) != len(idx):
        raise ValueError("Initial cluster membership does not match rendered cloud")
    counts = np.zeros((int(membership.max())+1, 6), int)
    np.add.at(counts, (membership, truth["labels"][idx]), 1)
    rows, cols = linear_sum_assignment(-counts)
    match = {int(i):int(j) for i,j in zip(rows, cols) if counts[i,j]}
    metrics = {}
    for edge in edges:
        parent, child = match.get(edge["parent"]), match.get(edge["child"])
        if child and parent == child-1:
            point, axis = truth["axes"][child-1]
            metrics[str(child)] = axis_errors(dict(point=point, axis=axis), edge)
    return dict(links=len(counts), exact_tree=len(metrics)==5 and len(counts)==6 and len(edges)==5,
                matched=len(metrics), extra=len(edges)-len(metrics), missing=5-len(metrics),
                degrees=np.mean([x["degrees"] for x in metrics.values()]) if metrics else None,
                mm=np.mean([x["mm"] for x in metrics.values()]) if metrics else None,
                per_joint=metrics, overlap=counts.tolist(), mapping=match)


def evaluate(folder):
    with np.load(folder.parent/"truth.npz") as truth, np.load(folder/"links.npz") as est:
        result = score(truth, est["points"], est["membership"],
                       json.loads((folder/"axes.json").read_text()))
    (folder/"metrics.json").write_text(json.dumps(result, indent=2))
    return {k:v for k,v in result.items() if k not in ("mapping","per_joint","overlap")}


def run(out, mode, cfg, args):
    folder = out/mode
    raw = folder/RAW
    raw.parent.mkdir(parents=True)
    raw.symlink_to((out/"frames").resolve(), target_is_directory=True)
    (folder/"parameters.json").write_text(json.dumps({"fixed_cam_arm":cfg["fixed_cam_arm"]}))
    common = ["--robot", "fixed_cam_arm"]
    commands = [["mlp_reg.py", *common, "--num_video", "1", "--headless", "--seed", str(args.seed), *MODES[mode]],
                ["coord_map.py", *common, "--end_video", "1", "--end_steps", str(args.frames),
                 "--unknown_dof", "--kinematics_only"]]
    if mode == "proposed":
        commands[1].append("--support_aware")
    env = dict(os.environ, MPLBACKEND="Agg", PYTHONHASHSEED=str(args.seed), OMP_NUM_THREADS="1")
    start = time.monotonic()
    with (folder/"run.log").open("w") as log:
        for script, *flags in commands:
            print(mode, script, flush=True)
            subprocess.run([sys.executable, "-u", str(ROOT/"PointCloud"/script), *flags],
                           cwd=folder, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
    return dict(seconds=round(time.monotonic()-start, 2), **evaluate(folder))


def paired(a, b):
    shared = sorted(a.keys() & b.keys())
    return dict(shared=shared, baseline_only=sorted(a.keys()-b.keys()),
                proposed_only=sorted(b.keys()-a.keys()),
                proposed_minus_baseline={
                    k: float(np.mean([b[j][k]-a[j][k] for j in shared])) if shared else None
                    for k in ("degrees", "mm")})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scene", choices=["wx200", "boxes"], default="wx200")
    p.add_argument("--frames", type=int, default=12)
    p.add_argument("--points", type=int, default=2000)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--strip", type=int, default=24, help="width of temporary missing-depth band in pixels")
    p.add_argument("--azimuth", type=float, default=20.)
    p.add_argument("--noise-mm", type=float, default=0.)
    p.add_argument("--generate-only", action="store_true")
    p.add_argument("--ablation", action="store_true", help="also run the masked-loss-only variant")
    args = p.parse_args()
    if args.frames < 6 or args.points < 100 or args.noise_mm < 0 or args.strip < 0 or args.seed < 0:
        p.error("Require >=6 frames, >=100 points and nonnegative seed, noise and strip")
    out = args.out.resolve()
    if out.exists():
        p.error("Choose a new --out directory, existing results are protected")
    cfg = json.loads((ROOT/"parameters.json").read_text())
    generate(out, args, cfg)
    print("Scene saved in", out, flush=True)
    if args.generate_only:
        return
    fields = ["method","status","links","exact_tree","matched","missing","extra","degrees","mm","seconds"]
    failed = False
    with (out/"summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for mode in (list(MODES) if args.ablation else ["baseline","proposed"]):
            try:
                row = dict(method=mode, status="ok", **run(out, mode, cfg, args))
            except (subprocess.CalledProcessError, ValueError, OSError) as exc:
                failed = True
                print(exc, "See", out/mode/"run.log", file=sys.stderr)
                row = dict(method=mode, status="failed")
            writer.writerow(row)
            f.flush()
            print(row, flush=True)
    paths = [out/m/"metrics.json" for m in ("baseline", "proposed")]
    if all(path.exists() for path in paths):
        comparison = paired(*(json.loads(path.read_text())["per_joint"] for path in paths))
        (out/"paired.json").write_text(json.dumps(comparison, indent=2))
        print(comparison)
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
