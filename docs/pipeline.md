# AutoURDF pipeline: from motion to a robot model

**What can a robot's motion reveal about its construction?** AutoURDF tracks small regions of a moving robot, groups regions that move together, and estimates how those groups connect. It exports a URDF and one surface mesh per inferred link. The reconstruction input is an ordered set of 3D point clouds.

This guide follows the default code path in this fork. For commands, see [reproduce a configured model](existing_robots.md) or [add a new robot or recordings](new_robot.md). The numbers below describe the intended WidowX 200 experiment. They are not measured results from this fork.

## 1. Where the implementation starts and ends

```mermaid
flowchart TD
    A["Reference URDF and meshes"] --> B["PyBullet poses and depth rendering"]
    B --> C["Ordered robot.ply frames"]
    D["Physical robot at successive poses"] --> E["External capture, 3D reconstruction and cropping"]
    E --> C
    C --> F["Oversegment the first frame"]
    F --> G["Register clusters through time"]
    G --> H["Group clusters into rigid links"]
    H --> I["Infer a rooted tree and joint axes"]
    H --> J["Fuse link points and extract STL surfaces"]
    I --> K["Write URDF with mesh references"]
    J --> K
    K --> L["Inspect in PyBullet"]
```

**Simulation.** [Sim/sim_data.py](../Sim/sim_data.py) uses the reference URDF to produce observations. It fixes the base, drives the first configured number of revolute joints, renders depth views, combines the observations, and downsamples them. Each accepted sequence gets its own directory. Joint configurations are saved alongside the scans, but the registration loader reads the point clouds. The source URDF is useful again for evaluation.

**Physical robot.** In [Appendix A.2 and Figure 13](https://arxiv.org/html/2412.05507v1), the authors describe ten WX200 scans with five motors controlled through ROS 2. They used an iPhone, reconstructed individual poses from video, cropped the scene and downsampled the points. See the [real-world demonstration](https://jl6017.github.io/AutoURDF/). This was a separate acquisition process. The supplied dataset script runs PyBullet. It does not control a real arm, stream a camera or reconstruct raw RGB video.

For recorded data, supply one robot-only PLY per pose in a common metric frame. Maintain a stable base, comparable initial poses across sequences and enough motion at each joint. A static scan can reveal a surface but cannot show which parts move independently.

## 2. Trace one experiment

Run these commands from the repository root with the environment active. Use a fresh output directory or back up existing results first. The simulator can delete rejected seed directories and the exporter reuses output names.

```bash
mkdir -p data/image
bash scripts/dataset.sh
bash scripts/registration.sh
python PointCloud/coord_map.py --robot wx200_5 --end_video 5 --end_steps 10 --unknown_dof
```

Run each stage after the previous one succeeds. With prepared recordings, skip dataset generation and use the matching robot key in both Python stages. The shell wrappers select wx200_5. The reconstruction command explicitly selects five sequences because its default is one. Close interactive plots and 3D viewers to advance.

| Stage | WX200 example | Artifact relative to the repository root |
|---|---|---|
| Acquisition | 5 sequences × 10 poses, 20 simulated views per pose, 5,000 points per frame | `data/raw/wx200_5/4_deg_20_cams/V0000/0000/robot.ply` |
| Registration | 20 cluster transforms per frame | `data/part/wx200_5_20_seg/4_deg_20_cams/V0000/matrix/0000.npy` |
| Resampling | Local point sets indexed by cluster | `data/part/wx200_5_20_seg/4_deg_20_cams/V0000/cluster/0000.npz` |
| Meshing | Numbered link meshes from the first selected sequence | `data/mesh/wx200_5_20_seg/4_deg_20_cams/V0000/0000.stl` |
| Export | One model referencing the meshes | `data/urdf/wx200_5_20_seg/4_deg_20_cams.urdf` |

V0000 illustrates an accepted seed. Rejected seeds can produce gaps. The two occurrences of 20 have different meanings: **20 cameras** describe acquisition, while **20 clusters** describe the initial partition. Neither is the estimated number of links.

## 3. Track clusters across frames

[cluster_icp.py](../PointCloud/cluster_icp.py) loads frame folders in sorted order. Initial K-means separates the first point cloud into small spatial groups. A single physical link can contain several groups. [mlp_reg.py](../PointCloud/mlp_reg.py) reuses the initial cluster layout for subsequent sequences, which is why they should start from comparable poses.

```mermaid
flowchart TD
    A["Frame t: local clusters and poses"] --> B["Predict cluster transforms with QRegMLP"]
    C["Observed frame t+1"] --> D["Compute nearest-point loss"]
    B --> D
    D --> E["Optimize and refine the fit"]
    E --> F["Resample the observed frame in cluster coordinates"]
    F --> G["Save matrices and local points"]
    G -->|"Next frame"| A
```

Let $W$ be the world frame, $i$ a cluster index, and $t$ a frame index. With column vectors, the rigid transform mapping cluster-local points into world coordinates is

$$
{}^{W}T_i(t)=
\begin{bmatrix}
R_i(t)&p_i(t)\\
0_{1\times3}&1
\end{bmatrix}\in SE(3),
\qquad x^W=R_i(t)x^i+p_i(t).
$$

For local point sets $C_i$, the predicted cloud is the union of their transformed points. Hats indicate model estimates.

$$
\widehat P_{t+1}
=\bigcup_{i=1}^{K}\{\widehat R_i x+\widehat p_i \mid x\in C_i\}.
$$

The default [quaternion MLP](../PointCloud/model_utils.py) uses a step fit followed by an MLP refinement. Adam minimizes PyTorch3D's bidirectional Chamfer loss with `norm=1`. For predicted points $A$ and observed points $B$, the single-cloud objective is

$$
\mathcal L(A,B)=
\frac{1}{|A|}\sum_{a\in A}\min_{b\in B}\lVert a-b\rVert_1
+\frac{1}{|B|}\sum_{b\in B}\min_{a\in A}\lVert b-a\rVert_1.
$$

The two terms penalize predicted points far from any observation and observations left uncovered. No point-to-point labels are required. A small loss alone cannot rule out swapped or drifting clusters. The optional `--mlp_icp` path uses masked ICP for registration refinement. Later link-mesh refinement also uses ICP independently.

The downstream products of training are the per-frame transforms and resampled points. For this example, expect 50 matrix arrays of shape (20, 4, 4) and 50 cluster archives.

## 4. Decide which clusters form links

**Physical intuition.** If two tracked frames are attached to one rigid link, their relative transform should remain approximately constant even as the link rotates:

$$
{}^iT_j(t)=({}^{W}T_i(t))^{-1}{}^{W}T_j(t)\approx {}^iT_j(0).
$$

**Implemented score.** [coord_map.py](../PointCloud/coord_map.py) uses distance profiles as a proxy. The default path compares poses at each frame. For one sequence let $L$ be the diagonal of the bounding box of its raw scans. The translation and rotation distances are

$$
D^p_{ij}(t)=\frac{\lVert p_i(t)-p_j(t)\rVert_2}{2L},
\qquad D^R_{ij}(t)=\frac{\theta(R_i(t)^\top R_j(t))}{\pi},
$$

where the principal rotation angle satisfies $\theta(Q)=\arccos((\operatorname{tr}(Q)-1)/2)$ for an ideal rotation. Each row describes one cluster's distances to all clusters. The code compares rows, sums across frames, and averages over $S$ sequences:

$$
M_{ij}=\frac{1}{S}\sum_{s=1}^{S}\sum_t
\left(\lVert D^p_{i,:}-D^p_{j,:}\rVert_2+
\lVert D^R_{i,:}-D^R_{j,:}\rVert_2\right)_{s,t}.
$$

The matrix is min–max normalized. A constant matrix gives no usable separation. Check registration and motion excitation before interpreting the clustering. The plotted heatmap shows one minus the normalized dissimilarity. The optional `--diff` flag uses frame-to-frame changes instead.

### Estimating the link count

Connect clusters whose dissimilarity is below a threshold. Decrease the threshold until the graph has at least the requested number of connected components. With `--unknown_dof`, the code scores the partitions using the silhouette coefficient. For a non-singleton cluster assignment, $a_i$ is the mean dissimilarity to other members of the same group and $b_i$ is the smallest mean dissimilarity to any other group.

$$
s_i=\frac{b_i-a_i}{\max(a_i,b_i)},\qquad
k^\star=\arg\max_k\frac{1}{K}\sum_{i=1}^{K}s_i(k).
$$

The search tests requested counts from 4 to $\min(24,K-1)$. For 20 initial clusters that means 4 through 19. A threshold step can split several groups together, so inspect the actual component count. Without the flag the target is configured DoF plus one. Use that mode for a one- or two-joint object.

## 5. Build the kinematic tree

Two graphs serve different purposes. Motion similarity determines membership. Spatial proximity supplies candidate connections.

```mermaid
flowchart TD
    A["Dissimilarity across sequences"] --> B["Connected components: rigid links"]
    C["First sequence: summed cluster positions"] --> D["Spatial minimum spanning tree"]
    B --> E["Map cluster edges to link edges"]
    D --> E
    E --> F["Check connectivity and cycles"]
    F --> G["Choose least-moving link as root"]
    G --> H["Traverse outward to assign parents"]
```

For the spatial tree the edge cost is the distance between summed positions in the first sequence:

$$
w_{ij}=\left\lVert\sum_t p_i(t)-\sum_t p_j(t)\right\rVert_2.
$$

The code drops within-link edges and collects distinct neighboring links. It ranks links by the accumulated changes in their mean pose coordinates. The least-moving link is a plausible base for a fixed robot. Check the graph diagnostics before trusting the tree. The code can print a warning and continue even if the graph fails the test.

For a connected tree of $N$ links with one independent revolute joint per edge,

$$
N_{\mathrm{joints}}=N-1,\qquad \widehat{\mathrm{DoF}}=N-1.
$$

For wx200_5 the **target** is six links and five joints. This counting rule does not establish independent mobility for coupled joints or closed loops.

## 6. Estimate a revolute axis for each edge

[compute_joints.py](../PointCloud/compute_joints.py) aggregates cluster poses for the parent and child. Denote the world poses by $P_t$ and $C_t$. The parent-relative child pose and its change between two samples are

$$
H_t=P_t^{-1}C_t,\qquad
\Delta H=H_t^{-1}H_{t+h}=
\begin{bmatrix}R&d\\0&1\end{bmatrix}.
$$

The reconstruction call uses a four-frame interval and samples different offsets. Factoring out parent motion lets the algorithm study the joint even when upstream links move. For ideal pure rotation, a unit axis direction $u$ and any point $q$ on its line satisfy

$$
Ru=u,\qquad (I-R)q=d,\qquad
\ell=\{q+\lambda u:\lambda\in\mathbb R\}.
$$

These fixed-point equations explain the geometry. The code extracts axis, angle and a point with `aff2axangle`. It aligns signs of normalized axis estimates and takes the leading left singular vector of the stacked directions:

$$
A=[u_1\;u_2\;\cdots\;u_m]=U\Sigma V^\top,\qquad
\hat u=U_{:,1}.
$$

The exporter needs one origin on the axis. The implementation averages representative points and refines a position along a line by minimizing the sum of distances to the parent and child centers. Inspect the result in a common coordinate frame. Near-zero rotation makes axis recovery poorly constrained. Reversing the axis and the joint-angle convention together describes the same motion.

## 7. Recover geometry and export

[link.py](../PointCloud/link.py) combines clusters assigned to each link. A measured world point can be accumulated in a link's local frame as

$$
x^{L}(t)=R_L(t)^\top\left(x^W(t)-p_L(t)\right).
$$

The script refines alignment with ICP, voxelizes the accumulated points using `voxel_size`, extracts surfaces with marching cubes, repairs meshes and saves numbered STL files. **The default export meshes only the first selected sequence**, even when several sequences inform the motion analysis. Check its surface coverage.

[create_urdf](../PointCloud/compute_joints.py) writes link geometry, parent-child relations, joint origins and local axis directions. The PyBullet viewer is a qualitative inspection step. The URDF references external STLs, so copy the meshes and resolve their paths when moving the model.

| Recovered or estimated from motion | Supplied, assumed or missing |
|---|---|
| Link segmentation, tree and approximate joint lines | Revolute joint type, fixed-base assumption and initial cluster count |
| Link surfaces for visual and collision geometry | Unobserved surfaces and collision fidelity require review |
| Candidate link count when requested | True masses, inertias, friction, joint limits, effort and velocity limits are not identified |

The exporter assigns placeholder mass, inertia and joint limits. **Do not use the exported values as physical control or safety limits.**

## 8. Validate the reconstruction

1. Confirm five accepted sequences and ten readable clouds per sequence. Check matched matrix and cluster counts with the [replication guide](existing_robots.md).
2. Inspect registration overlays. If a stationary base appears to drift, check camera alignment and first-frame consistency.
3. Compare the inferred graph against the reference or held-out motion. If two links merge, capture motion that separates them. If one link fragments, inspect occlusion and tracking before increasing cluster count.
4. Match corresponding axes in the same frame. For unit directions, a sign-invariant angular error is

$$
e_\theta=\arccos\!\left(\min(1,|\hat u^\top u_{\mathrm{ref}}|)\right).
$$

This suggested check returns radians. Also compare axis location and held-out poses. Parallel axes can have zero angular error while passing through different points. These checks are evaluation suggestions, not metrics automatically reported by the three commands.

## References

- [Lin et al., AutoURDF: Unsupervised Robot Modeling from Point Cloud Frames Using Cluster Registration](https://arxiv.org/abs/2412.05507)
- [Original repository](https://github.com/jl6017/AutoURDF) and [project demonstrations](https://jl6017.github.io/AutoURDF/)
- [Robot parameters](../parameters.json), [dataset wrapper](../scripts/dataset.sh) and [registration wrapper](../scripts/registration.sh)
