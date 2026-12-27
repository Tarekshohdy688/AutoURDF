# Proposed contribution: reconstruct a moving arm from one fixed RGB-D camera

**Status: experimental prototype.** See the [run instructions](../README.md) and [literature comparison](literature_comparison.md). Capture, preprocessing, visibility filtering, support-aware motion inference and axis scoring have prototype implementations. The complete experiment, supported-only surface fusion and confidence report remain open. No accuracy gain or priority is claimed.

**Research question.** Can one stationary RGB-D camera recover a robot arm's link structure and joint axes during continuous motion, despite self-occlusion, without using a reference URDF or encoder readings for reconstruction?

The proposed contribution is a way to decide **which observations to trust** when parts of the robot disappear. First build a reproducible camera-to-PLY baseline. Then test whether frame selection and visibility-aware registration improve the recovered kinematics over applying AutoURDF directly to the same recording.

## 1. What changes relative to AutoURDF?

The [original paper, Appendix A.2 and Figure 13](https://arxiv.org/html/2412.05507v1) already demonstrates reconstruction of a physical WX200 from ten scans. The authors reconstructed individual poses from phone video and extracted cropped point clouds. The repository also supplies a PyBullet dataset generator. The proposed experiment changes the observation conditions and the treatment of missing surfaces.

| Stage | Original workflow | Proposed experiment |
|---|---|---|
| Acquisition | Simulated depth views or externally prepared scans | One fixed RGB-D camera observing continuous arm motion |
| Frame preparation | Ordered point clouds supplied to registration | Timestamp, crop, suppress background, reject degraded frames and preserve depth maps |
| Registration | Cluster MLP with bidirectional Chamfer loss | Retain the MLP and compare only surfaces expected to be visible |
| Link discovery | Cluster motion profiles, graph clustering and silhouette selection | Reuse unchanged initially. Measure failures under partial visibility |
| Joint and mesh estimation | Tree, revolute axes, link fusion and STL export | Reuse the estimator and report uncertain axes and incomplete surfaces |
| Evaluation | Compare recovered geometry and kinematics | Pair every method on identical recordings and test held-out poses |

## 2. End-to-end design

```mermaid
flowchart TD
    A["One fixed RGB-D camera"] --> B["Record depth, intrinsics and timestamps"]
    B --> C["Crop workspace and remove background"]
    C --> D["Check frame quality and motion"]
    D -->|"Reject"| E["Log reason and inspect next frame"]
    D -->|"Accept"| F["Save robot.ply, depth and camera metadata"]
    F --> G["Initialize AutoURDF clusters"]
    G --> H["Fit transforms using visibility-aware loss"]
    H --> I["Group links and infer the kinematic tree"]
    I --> J["Estimate revolute axes and fuse visible link points"]
    J --> K["Export URDF, STL meshes and confidence report"]
    K --> L["Evaluate on held-out poses"]
    M["Reference model and synchronized encoder data"] -->|"Evaluation only"| L
```

Acquisition runs during motion. The first version reconstructs offline after recording. Real-time inference, automatic robot control and physical parameter identification are outside this experiment.

### Inputs and assumptions

- Start with one fixed-base serial arm with revolute joints. A Franka FR3 or AUBO is a candidate. Record the actual model and lock the gripper for the first trial.
- Fix the camera relative to the base. Use calibrated depth intrinsics, depth scale and a stable clock. Keep the camera frame as the reconstruction frame. Estimate a camera-to-base transform independently for evaluation.
- Use one continuous sequence first. For multiple sequences, return to a comparable initial pose because registration reuses the first cluster layout.
- Keep commanded poses, encoder data, CAD and the reference URDF separate from the estimator. Use existing approved robot operation procedures for data collection. The estimated model must never command the physical robot.

## 3. Acquisition and automatic frame selection

Capture an empty workcell before the experiment where feasible. Estimate static background depth from multiple frames. Retain the stationary robot base using a workspace mask or a robot-free reference. Subtracting the first robot pose would erase static links. Reject invalid depth and isolated outliers before sampling.

For a pixel $(u,v)$ with valid metric depth $z$ and depth-camera intrinsics $K$, back-project into the fixed camera frame:

$$
p_C=zK^{-1}\begin{bmatrix}u\\v\\1\end{bmatrix}.
$$

Preserve the original depth image for occlusion tests. Keep an organized foreground mask, a timestamp and a point cloud for each accepted observation. Do not independently center the clouds because that removes actual motion.

Let $q_t$ be valid foreground depth coverage within a tracked robot region. Let $m_t$ be the median absolute depth change over jointly valid foreground pixels since the last accepted frame. A first selection rule is

$$
q_t\geq q_{\min},\qquad m_{\min}\leq m_t\leq m_{\max}.
$$

Small changes provide little new motion. Large changes can break registration. Tune the thresholds on development sequences, freeze them for evaluation and log rejected frames. Median depth change can miss lateral motion or a moving wrist. Compare it with foreground silhouette change and inspect per-link coverage. If tracking loses overlap, split the sequence and flag the gap instead of silently connecting distant poses.

## 4. Proposed visibility-aware registration

A single depth image samples the nearest visible surface along each ray. A previously observed cluster can move behind another link. Penalizing every predicted point against the current scan can pull the hidden cluster onto the occluder.

```mermaid
flowchart TD
    A["Transform tracked points into the camera frame"] --> B["Project to depth pixels"]
    B --> C{"Valid depth and inside view?"}
    C -->|"No"| D["Unknown: omit from depth loss"]
    C -->|"Yes"| E{"Behind measured surface by more than tolerance?"}
    E -->|"Yes"| F["Occluded: exclude direct match"]
    E -->|"No"| G["Visible candidate: keep residual"]
    F --> H["Check support per cluster"]
    G --> H
    H --> I["Update supported poses and flag weak estimates"]
```

Let $A_t$ be predicted points and $B_t$ observed robot points. Project each positive-depth prediction $a$ to the image using $\pi_K$. A binary visibility weight is

$$
w_t(a)=\mathbf{1}\left[\pi_K(a)\in\Omega_t,\quad z(a)\leq D_t(\pi_K(a))+\tau\right].
$$

Here $\Omega_t$ contains valid in-view depth pixels, $D_t$ is measured scene depth in metres and $\tau$ is a sensor-noise tolerance. Keep points in front of the measured surface penalized. Apply a predicted depth buffer to suppress self-occluded predictions. Compute masks from the current fit and hold them fixed during each inner update.

With $V_t$ the surviving predicted points and $d(x,S)=\min_{y\in S}\lVert x-y\rVert_1$, test the objective

$$
\mathcal L_t=
\frac{1}{|V_t|}\sum_{a\in V_t}d(a,B_t)
+\frac{\lambda}{|B_t|}\sum_{b\in B_t}d(b,V_t).
$$

Start with $\lambda=1$. If all predictions are visible, this reduces to the baseline bidirectional L1 Chamfer objective. Reject empty sets before evaluating the loss. Log the visible fraction of every cluster. Below a support threshold, retain its last pose as a flagged prediction and exclude that interval from kinematic evidence. A held pose is not evidence that a link is stationary.

**Implementation dependency.** The existing registration stage resamples clusters, and the motion analysis expects dense trajectories. A complete method must preserve hidden cluster templates during resampling and propagate validity masks into motion scoring and axis fitting. For each pair, average only over jointly supported intervals. Report insufficient overlap as unknown, never as zero dissimilarity. If support is too sparse to construct a tree, report reconstruction failure.

## 5. Integration with this fork

| Planned component | Responsibility | Interface |
|---|---|---|
| `RealWorld/capture.py` | Record calibrated depth, optional RGB and timestamps | ROS 2 Jazzy or camera SDK to raw recordings |
| `RealWorld/preprocess.py` | Foreground extraction, back-projection and quality checks | PLY frames and a separate metadata directory |
| `RealWorld/select_frames.py` | Uniform and motion-based sampling | Ordered frame manifest with original timestamps |
| [mlp_reg.py](../PointCloud/mlp_reg.py) | Keep original loss available and add optional visibility filtering | Per-frame transforms, clusters and support flags |
| [coord_map.py](../PointCloud/coord_map.py) and [compute_joints.py](../PointCloud/compute_joints.py) | Handle missing evidence and estimate axes | Tree and joint estimates with support counts |
| [link.py](../PointCloud/link.py) | Fuse supported geometry and flag missing coverage | STL meshes and coverage summary |
| `evaluation/compare_models.py` | Compare predicted and reference models after reconstruction | Per-run metrics and failure records |

This table describes the target interfaces. The current evaluator accepts manually aligned axes and reports missing and extra joints. On Ubuntu 24.04, keep ROS Jazzy capture in its Python 3.12 environment and run the existing registration code in the Python 3.9 Conda environment. Use recorded files as the boundary. This avoids mixing incompatible Python packages.

### First runnable baseline

Follow [the recorded-cloud instructions](new_robot.md) for the included key `fixed_cam_arm` in [parameters.json](../parameters.json). Use the same initial cluster count for every comparison. For unknown DoF, keep the required dof field as a placeholder and pass `--unknown_dof`. Supply ten accepted frames numbered 0000 through 0009 under V0000:

```text
data/raw/fixed_cam_arm/4_deg_20_cams/V0000/0000/robot.ply
data/raw/fixed_cam_arm/4_deg_20_cams/V0000/0001/robot.ply
data/raw/fixed_cam_arm/4_deg_20_cams/V0000/0009/robot.ply
```

The folder name is a compatibility label for the existing path builder. This is a **single-camera** experiment. Record the actual camera count, timing and motion in the manifest. Keep metadata outside the frame tree because the loader enumerates subdirectories.

After preparing the files, these existing commands run the unmodified estimator:

```bash
conda activate autourdf
unset PYTHONPATH
mkdir -p data/image
python PointCloud/mlp_reg.py --robot fixed_cam_arm --num_video 1
python PointCloud/coord_map.py --robot fixed_cam_arm --end_video 1 --end_steps 10 --unknown_dof
```

Use a separate robot key or isolated checkout for every condition to prevent cached clusters or overwritten outputs from contaminating comparisons. These commands run condition A or B. Add `--visibility` to registration for C or D. For the additional support experiment, add `--visibility --hold_hidden` to registration and `--support_aware` to reconstruction. The exporter still assigns placeholder inertial properties and limits.

## 6. How to test the contribution

First render a fixed viewpoint in simulation with known poses and controlled occlusions. Verify camera placement from the actual view matrices. Changing only the camera count does not establish a fixed viewpoint. Then replay the same physical recordings through each condition. Keep the number of selected frames, initial clusters, point budget and optimization budget matched.

| Run | Frame selection | Registration | Question |
|---|---|---|---|
| A | Uniform | Original | How far does the unchanged method get? |
| B | Motion and quality | Original | Does selection help on its own? |
| C | Uniform | Visibility-aware | Does occlusion handling improve the fit? |
| D | Motion and quality | Visibility-aware | Do both changes work together? |

Compare A with C and B with D using precisely the same selected frames within each pair. Repeat across recording sessions, viewpoints and levels of occlusion. Keep a separate test set and count unsuccessful reconstructions. A multi-view scan may serve as a reference condition, but it has access to different observations.

### Primary outcomes

1. **Topology.** Record exact rooted-tree recovery, absolute joint-count error and missing or extra edges. Match links by physical correspondence before comparing IDs.
2. **Axis direction.** For matched unit axes in the same frame, ignore the sign ambiguity and report degrees:

$$
e_\theta=\frac{180}{\pi}\arccos\left(\min(1,|\hat u^\top u|)\right).
$$

3. **Axis location.** For estimated and reference axis lines with points $\hat q,q$ and directions $\hat u,u$, report shortest line distance in millimetres. For near-parallel axes use the parallel approximation with a documented tolerance $\epsilon$:

$$
e_d=\begin{cases}
\frac{|(\hat q-q)^\top(\hat u\times u)|}{\lVert\hat u\times u\rVert_2}, & \lVert\hat u\times u\rVert_2>\epsilon,\\
\lVert(\hat q-q)\times u\rVert_2, & \text{otherwise}.
\end{cases}
$$

Report angle and distance together because intersecting axes can have zero line distance and a large angular error. Convert metre inputs to millimetres by multiplying by 1,000.

4. **Held-out geometry.** Render the recovered model at independent poses after aligning base frames, axis signs and joint zero offsets on development data. Report visible-depth error and foreground overlap. Evaluate unseen geometry separately against a reference mesh where available.
5. **Feasibility.** Report acquisition time, reconstruction time, peak GPU memory, rejected-frame fraction and reconstruction failures. The target laptop has a 4 GB GTX 1650. Measure throughput before making any real-time claim.

### Decision rule

The primary hypothesis is that visibility-aware registration reduces paired joint-axis errors under occlusion without reducing exact-tree recovery. Report per-session differences, medians and uncertainty intervals. Separate failed or unmatched joints from successful estimates and report their counts. If only acquisition succeeds, describe the outcome as an integration result. Claims of algorithmic novelty require a separate comparison with prior single-view articulated reconstruction methods.

## 7. Milestones

- [ ] Reproduce the [existing WX200 baseline](existing_robots.md) and archive settings.
- [ ] Validate one fixed simulated viewpoint and measure the baseline failure modes.
- [ ] Record one physical sequence and run the unmodified estimator on ten prepared frames.
- [ ] Implement selection and visibility filtering independently, including missing-data handling.
- [ ] Run the four matched conditions and the additional support experiment and publish results, failure examples and reproducibility instructions.
