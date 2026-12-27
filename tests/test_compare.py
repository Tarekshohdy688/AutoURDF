import unittest
import numpy as np
from experiments.compare import score
from experiments.scene import camera, trajectory, boxes, K
from RealWorld.preprocess import project


class Simulation(unittest.TestCase):
    def test_camera(self):
        q = trajectory(7, 6)
        np.testing.assert_allclose(q, trajectory(7, 12)[:6])
        eye, R = camera(20)
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-10)
        d, groups, axes = boxes(q[0], eye, R)
        mask = groups >= 0
        self.assertGreater(mask.sum(), 2000)
        pts = project(d, K, mask)
        uv = pts @ K.T
        np.testing.assert_allclose(uv[:, :2]/uv[:, 2:], np.argwhere(mask)[:, ::-1])
        self.assertEqual(len(axes), 5)

    def test_paired(self):
        from experiments.compare import paired
        a = {"1": dict(mm=10, degrees=1), "2": dict(mm=30, degrees=4)}
        b = {"1": dict(mm=4, degrees=2)}
        diff = paired(a, b)
        self.assertEqual(diff["proposed_minus_baseline"], {"mm": -6, "degrees": 1})
        self.assertEqual(diff["baseline_only"], ["2"])
        self.assertIsNone(paired({}, b)["proposed_minus_baseline"]["mm"])

    def test_assignment(self):
        xyz = np.eye(6, 3) + np.arange(6)[:,None]
        truth = dict(xyz=xyz, labels=np.arange(6), axes=[([0,0,0],[0,0,1])]*5)
        edges = [dict(parent=5-i, child=4-i, point=[.01,0,0], axis=[0,0,-1]) for i in range(5)]
        result = score(truth, xyz, np.arange(6)[::-1], edges)
        self.assertTrue(result["exact_tree"])
        self.assertAlmostEqual(result["mm"], 10)
        self.assertEqual(result["degrees"], 0)
        result = score(truth, xyz, np.arange(6)[::-1], edges[:-1])
        self.assertFalse(result["exact_tree"])
        self.assertEqual(result["missing"], 1)
