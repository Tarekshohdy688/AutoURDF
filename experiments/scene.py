"""Fixed optical frame (+Z forward, +Y down). All distances in metres."""
import numpy as np
from scipy.spatial.transform import Rotation

W, H = 640, 480
F = 540.
K = np.array([[F, 0, W/2], [0, F, H/2], [0, 0, 1.]])
TARGET = np.array([.13, 0., .21])


def camera(azimuth):
    a = np.deg2rad(azimuth)
    eye = TARGET + np.array([.95*np.sin(a), -.95*np.cos(a), .32])
    z = TARGET-eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0., 0., 1.])
    x /= np.linalg.norm(x)
    return eye, np.stack([x, np.cross(z, x), z])


def trajectory(seed, frames):
    phase = np.random.default_rng(seed).uniform(0, 2*np.pi, 5)
    t = np.arange(frames)[:, None]
    return np.array([0, -.25, .32, -.35, 0]) + np.sin(
        t * [.26, .34, .42, .51, .57] + phase) * [.32, .22, .19, .18, .21]


def boxes(q, eye, R):
    """Ray/box slab intersection for a five-joint synthetic test fixture."""
    v, u = np.indices((H, W))
    rays = np.stack([(u-W/2)/F, (v-H/2)/F, np.ones_like(u)], -1) @ R
    depth = np.full((H, W), np.inf)
    labels = np.full((H, W), -1)
    axes = []
    origin, rot = np.zeros(3), np.eye(3)
    joint_axes = np.array([[0,0,1], [0,1,0], [0,1,0], [0,1,0], [1,0,0]])
    lengths = [[0,0,.09], [0,0,.11], [.06,0,.17], [.16,0,0], [.09,0,0], [.09,0,0]]
    for i, length in enumerate(np.array(lengths)):
        if i:
            axis = joint_axes[i-1]
            axes.append((R @ (origin-eye), R @ rot @ axis))
            rot = rot @ Rotation.from_rotvec(axis*q[i-1]).as_matrix()
        center = origin + rot @ (length/2)
        half = np.maximum(length/2, [.032, .026, .025])
        if i == 5:
            half[1] = .055
        ray = rays @ rot
        offset = (eye-center) @ rot
        with np.errstate(divide="ignore", invalid="ignore"):
            a, b = (-half-offset)/ray, (half-offset)/ray
        near = np.minimum(a, b).max(axis=2)
        far = np.maximum(a, b).min(axis=2)
        hit = (near <= far) & (near > 0) & (near < depth)
        depth[hit], labels[hit] = near[hit], i
        origin = origin + rot @ length
    return depth, labels, axes


def render(scene, angles, azimuth, urdf):
    eye, R = camera(azimuth)
    if scene == "boxes":
        for q in angles:
            yield boxes(q, eye, R)
        return
    import pybullet as p
    p.connect(p.DIRECT)
    try:
        body = p.loadURDF(str(urdf), useFixedBase=True)
        joints = [i for i in range(p.getNumJoints(body))
                  if p.getJointInfo(body, i)[2] == p.JOINT_REVOLUTE][:5]
        names = [p.getJointInfo(body, i)[1].decode() for i in joints]
        if names != ["waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate"]:
            raise ValueError(f"Unexpected WX200 joints: {names}")
        view = p.computeViewMatrix(eye.tolist(), TARGET.tolist(), [0,0,1])
        near, far = .05, 3.
        proj = p.computeProjectionMatrixFOV(float(np.degrees(2*np.arctan(H/(2*F)))), W/H, near, far)
        for q in angles:
            for j, value in zip(joints, q):
                p.resetJointState(body, j, float(value))
            axes = []
            for j in joints:
                state = p.getLinkState(body, j, computeForwardKinematics=True)
                # Bullet's local axis is in the inertial frame. The joint origin
                # is the URDF child link origin, not its centre of mass.
                axis = Rotation.from_quat(state[1]).apply(p.getJointInfo(body, j)[13])
                axes.append((R @ (np.asarray(state[4])-eye), R @ axis))
            _, _, _, buf, seg = p.getCameraImage(
                W, H, view, proj, renderer=p.ER_TINY_RENDERER,
                flags=p.ER_SEGMENTATION_MASK_OBJECT_AND_LINKINDEX)
            buf = np.asarray(buf).reshape(H, W)
            seg = np.asarray(seg).reshape(H, W)
            labels = np.searchsorted(joints, (seg >> 24)-1, side="right")
            labels[seg < 0] = -1
            yield far*near/(far-(far-near)*buf), labels, axes
    finally:
        p.disconnect()
