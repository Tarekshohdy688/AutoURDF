"""Uniform or quality/motion-based keyframes."""
import numpy as np


def choose(records, count, mode, low, high):
    valid = [i for i, r in enumerate(records) if r["reason"] == "candidate"]
    if count < 5 or len(valid) < count:
        raise ValueError(f"Need at least five frames and {count} usable samples, got {len(valid)}")
    if mode == "uniform":
        return [valid[j] for j in np.linspace(0, len(valid)-1, count, dtype=int)]
    selected = [valid[0]]
    for i in valid[1:]:
        a, b = records[selected[-1]], records[i]
        common = a["mask"] & b["mask"]
        if common.sum() < 0.15 * min(a["mask"].sum(), b["mask"].sum()):
            raise ValueError(f"Lost overlap at {i}. Split recording or increase capture rate")
        motion = float(np.median(np.abs(a["depth"][common] - b["depth"][common])))
        b["motion_m"] = motion
        if motion > high:
            raise ValueError(f"Motion gap at {i}. Split recording or increase capture rate")
        if motion < low:
            b["reason"] = "low motion"
            continue
        selected.append(i)
        if len(selected) == count:
            return selected
    raise ValueError(f"Only {len(selected)} selected. Inspect thresholds or capture more motion")
