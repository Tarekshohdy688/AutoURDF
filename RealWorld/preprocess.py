"""Prepare one camera-frame sequence from metric depth NPZ files."""
import argparse
import json
from pathlib import Path
import numpy as np
from RealWorld.select_frames import choose


def project(depth, K, mask):
    v, u = np.nonzero(mask)
    rays = np.column_stack((u, v, np.ones(len(u)))) @ np.linalg.inv(K).T
    return rays * depth[v, u, None]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("--robot", required=True)
    p.add_argument("--background", type=Path, help="one empty-scene capture NPZ")
    p.add_argument("--roi", nargs=4, type=int, metavar=("X", "Y", "W", "H"))
    p.add_argument("--near", type=float, default=.2)
    p.add_argument("--far", type=float, default=2.)
    p.add_argument("--margin", type=float, default=.02)
    p.add_argument("--coverage", type=float, default=.02)
    p.add_argument("--motion", nargs=2, type=float, default=[.002, .08])
    p.add_argument("--mode", choices=["uniform", "motion"], default="uniform")
    p.add_argument("--count", type=int, default=10)
    p.add_argument("--points", type=int, default=5000)
    a = p.parse_args()
    cfg = json.loads(Path("parameters.json").read_text())[a.robot]
    if not (0 < a.near < a.far and 0 <= a.coverage <= 1 and
            0 <= a.motion[0] <= a.motion[1] and a.points > cfg["num_seg"]):
        p.error("Check depth, coverage, motion and point budget")
    root = Path("data/raw") / a.robot / "4_deg_20_cams"
    if root.exists():
        p.error(f"{root} exists. Use a fresh robot key")
    records = []
    background = None
    for path in sorted(a.source.glob("*.npz")):
        with np.load(path) as f:
            d, K, stamp = f["depth"], f["K"], int(f["stamp_ns"])
            frame = str(f["frame"]) if "frame" in f else ""
        h, w = d.shape
        if not records:
            if K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0,0], K[1,1]) <= 0:
                p.error("Invalid camera matrix")
            K0, shape, frame0 = K, d.shape, frame
            if a.background:
                with np.load(a.background) as bg:
                    background = bg["depth"]
                    if background.shape != shape or not np.allclose(bg["K"], K):
                        p.error("Background calibration mismatch")
        elif (shape != d.shape or not np.allclose(K, K0) or frame != frame0
              or stamp <= records[-1]["stamp_ns"]):
            p.error(f"Camera changed or timestamps out of order at {path}")
        x, y, rw, rh = a.roi or (0, 0, w, h)
        if min(x, y) < 0 or min(rw, rh) <= 0 or x+rw > w or y+rh > h:
            p.error("ROI outside image")
        mask = np.zeros_like(d, dtype=bool)
        mask[y:y+rh, x:x+rw] = True
        mask &= np.isfinite(d) & (d >= a.near) & (d <= a.far)
        if background is not None:
            mask &= np.isfinite(background) & (background > d + a.margin)
        coverage = float(mask.sum() / (rw*rh))
        ok = coverage >= a.coverage and mask.sum() >= a.points
        records.append(dict(source=path.name, stamp_ns=stamp, coverage=coverage,
                            depth=d, mask=mask, reason="candidate" if ok else "sparse"))
    selected = choose(records, a.count, a.mode, *a.motion)
    root.mkdir(parents=True)
    rng = np.random.default_rng(0)
    for j, i in enumerate(selected):
        r = records[i]
        r.update(reason="selected", output=j)
        out = root / "V0000" / f"{j:04}"
        out.mkdir(parents=True)
        xyz = project(r["depth"], K0, r["mask"])
        xyz = xyz[rng.choice(len(xyz), a.points, replace=False)]
        header = f"ply\nformat ascii 1.0\nelement vertex {len(xyz)}\nproperty float x\nproperty float y\nproperty float z\nend_header"
        np.savetxt(out/"robot.ply", xyz, header=header, comments="", fmt="%.8f")
        np.savez(out/"camera.npz", depth=r["depth"], K=K0, mask=r["mask"], stamp_ns=r["stamp_ns"])
    manifest = [{k:v for k,v in r.items() if k not in ("depth","mask")} for r in records]
    (root/"manifest.json").write_text(json.dumps(dict(options=vars(a), frames=manifest), default=str, indent=2))
    print("Prepared", len(selected), "frames in", root)


if __name__ == "__main__":
    main()
