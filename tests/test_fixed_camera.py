import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import numpy as np
from PointCloud.visibility import visible, masked_profiles
from RealWorld.preprocess import project
from evaluation.compare_models import axis_errors


class FixedCamera(unittest.TestCase):
    def test_depth(self):
        d = np.array([[1., 0., 2.]])
        pts = project(d, np.eye(3), d > 0)
        np.testing.assert_allclose(pts, [[0,0,1],[4,0,2]])
        pts = np.vstack([pts, [0,0,1.3], [1,0,1], [-1,0,1], [0,0,-1], [2,0,1]])
        np.testing.assert_array_equal(visible(pts, d, np.eye(3), .01),
                                      [True, False, False, False, False, False, True])

    def test_hidden(self):
        m = np.tile(np.eye(4), (4,3,1,1))
        mask = np.ones((4,3), bool)
        mask[0,1] = False
        m[0,1,0,3] = 10
        np.testing.assert_allclose(masked_profiles(m, mask, 2), 0)
        mask[1,1] = False
        with self.assertRaises(ValueError):
            masked_profiles(m, mask, 2)

    def test_axes(self):
        a = dict(point=[0,0,0], axis=[0,0,1])
        b = dict(point=[.01,0,0], axis=[0,0,-1])
        self.assertEqual(axis_errors(a,b), dict(mm=10., degrees=0.))
        b["axis"] = [0,1,0]
        self.assertEqual(axis_errors(a,b), dict(mm=10., degrees=90.))

    def test_recording(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            (base/"parameters.json").write_bytes((root/"parameters.json").read_bytes())
            for i in range(10):
                np.savez(base/f"{i}.npz", depth=np.ones((10,10)) + i*.01,
                         K=np.eye(3), stamp_ns=i)
            cmd = [sys.executable, "-m", "RealWorld.preprocess", ".", "--robot",
                   "fixed_cam_arm", "--mode", "motion", "--points", "50"]
            import os
            env = dict(os.environ, PYTHONPATH=str(root))
            subprocess.run(cmd, cwd=base, env=env, check=True)
            self.assertEqual(len(list(base.rglob("robot.ply"))), 10)
            manifest = json.loads(next(base.rglob("manifest.json")).read_text())
            self.assertEqual(manifest["frames"][-1]["output"], 9)
            self.assertNotEqual(subprocess.run(cmd, cwd=base, env=env, capture_output=True).returncode, 0)
