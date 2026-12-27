"""Score matched axes in a common frame. Coordinates in metres."""
import argparse
import json
from pathlib import Path
import numpy as np


def axis_errors(ref, est):
    p, q = [np.asarray(x["point"], float) for x in (ref, est)]
    u, v = [np.asarray(x["axis"], float) for x in (ref, est)]
    if any(x.shape != (3,) or not np.isfinite(x).all() for x in (p,q,u,v)):
        raise ValueError("Expected finite XYZ triples")
    if min(np.linalg.norm(u), np.linalg.norm(v)) < 1e-10:
        raise ValueError("Zero axis")
    u, v = u/np.linalg.norm(u), v/np.linalg.norm(v)
    n = np.cross(u, v)
    d = (abs((p-q) @ n)/np.linalg.norm(n) if np.linalg.norm(n) > 1e-6
         else np.linalg.norm(np.cross(p-q, u)))
    return dict(degrees=float(np.degrees(np.arccos(np.clip(abs(u@v), 0, 1)))), mm=float(1000*d))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("estimate", type=Path)
    args = parser.parse_args()
    a, b = [json.loads(f.read_text()) for f in (args.reference, args.estimate)]
    print(json.dumps(dict(missing=sorted(a.keys()-b.keys()), extra=sorted(b.keys()-a.keys()),
                          matched={i:axis_errors(a[i], b[i]) for i in sorted(a.keys() & b.keys())}), indent=2))
