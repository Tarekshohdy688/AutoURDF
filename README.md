# AutoURDF replication and fixed-camera experiments

This research fork of [Lin et al.'s AutoURDF](https://github.com/jl6017/AutoURDF) estimates a robot's links, revolute axes and kinematic tree from ordered 3D point clouds. The new experiment asks whether ignoring hidden surfaces and tracking which clusters remain visible improves reconstruction from one stationary depth camera.

**How it works.** Either simulate a reference robot or record depth while a physical arm moves. Each pose becomes a robot-only point cloud. Registration tracks small clusters over time. Motion analysis groups those clusters into links and fits the joints between them. The exporter writes a URDF and separate STL meshes.

```mermaid
flowchart TD
    A["Reference URDF in PyBullet"] --> C["Ordered robot.ply files"]
    B["Fixed ROS 2 depth camera"] --> D["Filter depth and select frames"]
    D --> C
    C --> E["Fit cluster transforms"]
    D -->|"Optional depth masks"| E
    E --> F["Infer rigid links, tree and revolute axes"]
    F --> G["Export URDF and STL meshes"]
    F --> H["Compare matched axes with reference"]
```

**Status.** The fixed-camera code is an experimental prototype. Synthetic tests cover preprocessing, visibility, shared observations and axis metrics. Live ROS capture, CUDA training and complete physical reconstruction remain unverified. The mesh stage still uses the original fusion logic. Do not treat placeholder dynamics or joint limits as hardware parameters.

## Documentation

| Guide | Use it to |
|---|---|
| [Controlled single-camera experiment](docs/single_camera_experiment.md) | Compare the original and proposed methods on identical simulated observations and score their recovered axes. |
| [Original pipeline](docs/pipeline.md) | Trace the algorithm, equations and files from simulation to URDF. |
| [Existing robots](docs/existing_robots.md) | Set up the environment, reproduce WX200 and check each stage. |
| [New robot](docs/new_robot.md) | Configure your own simulated arm or import recorded PLY files. |
| [Literature comparison](docs/literature_comparison.md) | Check the evidence for each contribution and identify the closest baselines. |
| [Proposed pipeline](docs/proposed_pipeline.md) | Review the fixed-camera hypothesis, equations, experiment design and outstanding work. |

## 1. Reproduce the original baseline

Run from the repository root on the replication branch. Prefer a fresh experiment directory. Back up existing data before rerunning. The simulator can remove rejected sequence directories.

```bash
conda create -n autourdf python=3.9 -y
conda activate autourdf
unset PYTHONPATH
```

Skip environment creation if already configured. The authors used Ubuntu 22.04, CUDA 12.4, torch 2.4.1, torchvision 0.19.1 and pytorch3d 0.7.7. Install matching [PyTorch](https://pytorch.org/get-started/previous-versions/) and [PyTorch3D](https://github.com/facebookresearch/pytorch3d/blob/v0.7.7/INSTALL.md) builds first. See [environment checks](docs/existing_robots.md#1-check-the-environment).

```bash
python -m pip install -r requirements.txt roma scikit-image==0.22.0 vtk==9.3.1
python -m pip check
mkdir -p data/image
bash scripts/dataset.sh
bash scripts/registration.sh
python PointCloud/coord_map.py --robot wx200_5 --end_video 5 --end_steps 10 --unknown_dof
```

Run the stages individually and check for errors. Expect five accepted sequences of ten frames. The reconstruction script defaults to one sequence, so the explicit five matters. Close interactive plots to continue. Inspect `data/urdf/wx200_5_20_seg/4_deg_20_cams.urdf` and preserve the referenced mesh directory.

## 2. Record a fixed camera

Use a **separate ROS 2 Jazzy terminal** with sensor_msgs, cv_bridge, NumPy and the camera driver running. The recorder subscribes to rectified depth and matching CameraInfo. It does not command a robot or require color. Substitute your actual topic names. Choose a new output folder on each run.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
python3 -m RealWorld.capture recordings/session01 \
  --depth /camera/depth/image_rect_raw --info /camera/depth/camera_info --frames 300
```

Use fixed intrinsics and one optical frame. 32FC1 is interpreted in metres. For 16UC1, set `--unit` to metres per count (default 0.001). The recorder uses the latest calibration. Keep the camera fixed and verify the depth scale. To subtract a static background, separately capture a robot-free scene from the same pose. Do not use an image containing the stationary robot base as the background.

## 3. Prepare and reconstruct one sequence

Back in the **Conda terminal**, the following example assumes a 640 × 480 image. Adjust the crop and near/far distances to isolate the robot. Add `--background recordings/empty/000000.npz` if available. Inspect the foreground before training. Cropping alone can leave tables or other objects.

```bash
conda activate autourdf
unset PYTHONPATH
mkdir -p data/image
python -m RealWorld.preprocess recordings/session01 --robot fixed_cam_arm \
  --roi 0 0 640 480 --near 0.2 --far 2.0 --mode motion --count 10 --points 5000
```

Inputs are sorted NPZ files containing depth in metres, a 3 × 3 intrinsic matrix K and increasing stamp_ns. The processor writes a manifest and paired robot.ply and camera.npz files under `data/raw/fixed_cam_arm/4_deg_20_cams/`. This legacy folder label does not describe the physical camera count. Check the recorded mask and depth. Too few valid points, large motion gaps or calibration changes stop processing.

For the experimental support-aware run:

```bash
python PointCloud/mlp_reg.py --robot fixed_cam_arm --num_video 1 \
  --visibility --hold_hidden --tau 0.015 --min_support 0.2
python PointCloud/coord_map.py --robot fixed_cam_arm --end_video 1 \
  --end_steps 10 --unknown_dof --support_aware
```

The included fixed_cam_arm key is for recordings only. It has no simulation URDF. Use automatic DoF estimation for this template. The count search starts at four links. The exported example path is `data/urdf/fixed_cam_arm_20_seg/4_deg_20_cams.urdf`.

| Condition | Preprocessing mode | Extra registration flags | Extra reconstruction flag |
|---|---|---|---|
| A | uniform | none | none |
| B | motion | none | none |
| C | uniform | `--visibility` | none |
| D | motion | `--visibility` | none |
| E | motion | `--visibility --hold_hidden` | `--support_aware` |

Use separate working copies or fresh robot keys with identical settings for each run. Keep the same frames for B/D/E and A/C. The visibility gate uses measured and predicted depth with a 15 mm starting tolerance. The support log is `support.npz` in the registration sequence folder. A held cluster retains its template and pose. In E the graph uses shared observations, spatial adjacency uses the initial pose, and joint fitting requires supported endpoints. E is limited to one sequence starting at frame zero. Too little evidence may prevent export. Count these failures in evaluation. The spatial adjacency change is an additional variable when comparing D and E.

## 4. Test and evaluate

```bash
python -m unittest discover -s tests -v
python evaluation/compare_models.py reference.json estimate.json
```

The second command requires two user-prepared JSON files. Assign matching joint IDs and express points in metres and axes in the same coordinate frame. Example for one file:

```json
{"elbow": {"point": [0.0, 0.0, 0.35], "axis": [0.0, 1.0, 0.0]}}
```

The evaluator reports sign-invariant axis angles in degrees, line distances in millimetres and unmatched names. It does not automatically align frames or score tree topology. Record those separately. Keep recordings and logs local unless reviewed for release.

## Original project

[Project page](https://jl6017.github.io/AutoURDF/) · [Paper](https://arxiv.org/abs/2412.05507)

![Original AutoURDF overview](assets/intro.svg)

### Robot URDF demos
<div align="center">
  <img src="assets/results_hq.gif" alt="Demo Results" width="100%">
</div>


## Acknowledgments

We sincerely thank [Changxi Zheng](https://www.cs.columbia.edu/~cxz/) and [Ruoshi Liu](https://ruoshiliu.github.io/) for their invaluable feedback.


## BibTex

```
@article{lin2024autourdf,
  title={AutoURDF: Unsupervised Robot Modeling from Point Cloud Frames Using Cluster Registration},
  author={Lin, Jiong and Zhang, Lechen and Lee, Kwansoo and Ning, Jialong and Goldfeder, Judah and Lipson, Hod},
  journal={arXiv preprint arXiv:2412.05507},
  year={2024}
}
```

## Website Template

Our website template is based on:
- [BundleSDF](https://github.com/bundlesdf/bundlesdf.github.io)
- Which in turn was based on [Nerfies](https://nerfies.github.io/)

## Website License

<a rel="license" href="http://creativecommons.org/licenses/by-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-sa/4.0/88x31.png" /></a><br />
This work is licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-sa/4.0/">Creative Commons Attribution-ShareAlike 4.0 International License</a>.