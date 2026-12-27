# Generate a URDF for a new robot

AutoURDF estimates a kinematic tree and link geometry from **motion across point clouds**. A single static scan cannot show which parts move together. Start from the [existing robot guide](existing_robots.md#1-check-the-environment) for the environment and GPU check. Run from the repository root.

| Starting material | Route | What supplies the motion |
|---|---|---|
| Existing URDF and meshes, e.g. a custom simulated arm | A | PyBullet renders a reference model. Compare the recovered model with that reference. |
| Recorded robot motion with no URDF | B | You supply ordered, aligned robot-only PLY frames. Skip PyBullet collection. |

Both routes converge at registration. This workflow assumes rigid links and a tree structure. The [exporter](../PointCloud/compute_joints.py) writes revolute joints. Prismatic mechanisms, deformable bodies and closed chains require code changes for a faithful model.

## 1. Register a new key

Use a unique name such as `my_arm`. The scripts look up this key in [parameters.json](../parameters.json), so no shell script edits are needed. For route A, place your input at `Robot/my_arm/my_arm.urdf` with the mesh paths it references. Use metres and radians and resolve ROS package URIs to paths PyBullet can read. Route B needs no input URDF.

Open parameters.json in your editor. Insert the entry **inside** the existing outer object, separating adjacent entries with a comma. The following is a complete one-entry example for a five-joint arm. Preserve the other entries.

```json
{
  "my_arm": {
    "num_seg": 20,
    "dof": 5,
    "ori": [
      0,
      0,
      0
    ],
    "voxel_size": 0.003,
    "collision_exclusion": false,
    "excluded_pairs": [],
    "cam_dist": 1.5,
    "sim_ori": [
      0,
      0,
      0
    ],
    "gt": "Robot/my_arm/my_arm.urdf",
    "front": [
      0,
      -1,
      0.3
    ],
    "lookat": [
      0,
      0,
      0.2
    ],
    "up": [
      0,
      0,
      1
    ],
    "zoom": 0.5
  }
}
```

| Setting | How to choose it |
|---|---|
| gt | Input URDF path for route A. For B use an empty string and skip simulation. |
| dof | Number of revolute joints to drive in A. In B use the known count, or 0 as an unused placeholder with --unknown_dof. Registration still reads this key. |
| num_seg | Initial cluster count, not link count. Start around 20 for an arm like this example. Keep more clusters than expected links and fewer than the points per frame. |
| sim_ori, cam_dist | Simulator base Euler orientation in radians and camera radius in metres. Adjust until the full workspace is visible. |
| ori | Orientation for the reconstructed model viewer. |
| collision_exclusion, excluded_pairs | Enable pair filtering only when needed. Use pairs of link names, e.g. [["base_link","cover"]], after checking geometry. |
| voxel_size | Meshing resolution in the same units as the points. 0.003 means 3 mm for metre-scale input. Smaller voxels cost more memory. |
| front, lookat, up, zoom | Open3D viewing parameters. Adjust for the model's position and scale. |

```bash
python -m json.tool parameters.json >/dev/null
robot=my_arm
seg=$(python -c 'import json,sys; print(json.load(open("parameters.json"))[sys.argv[1]]["num_seg"])' "$robot")
raw="data/raw/$robot/4_deg_20_cams"
part="data/part/${robot}_${seg}_seg/4_deg_20_cams"
urdf="data/urdf/${robot}_${seg}_seg/4_deg_20_cams.urdf"
mkdir -p logs data/image
set -o pipefail
```

Use a fresh key if any of these paths contain a previous experiment. The simulator may delete directories for rejected seeds. Registration can reuse earlier cluster assignments.

## 2A. Simulate from a reference URDF

Check that PyBullet can load the geometry and that the controlled joints are the intended ones:

```bash
python - "$robot" <<'PY'
import json, sys, pybullet as p
cfg = json.load(open("parameters.json"))[sys.argv[1]]
p.connect(p.DIRECT)
body = p.loadURDF(cfg["gt"], useFixedBase=True)
joints = [p.getJointInfo(body, i) for i in range(p.getNumJoints(body))]
rev = [j for j in joints if j[2] == p.JOINT_REVOLUTE]
assert 0 < cfg["dof"] <= len(rev), "Check dof and joint types"
for j in rev[:cfg["dof"]]:
    print(j[0], j[1].decode(), j[8], j[9])
    assert j[8] < j[9], "Provide usable angular limits"
p.disconnect()
PY
```

[The simulator](../Sim/sim_data.py) fixes the base and drives the first dof revolute joints in PyBullet order. To drive a different subset, adapt the joint selection **and** command indexing in Sim/sim_data.py. Check for continuous joints with invalid bounds, missing meshes and repeated self-collisions. Inspect the printed dof_list. For a seven-axis arm, verify all seven intended joints before setting dof to 7.

```bash
python Sim/sim_data.py --robot "$robot" --epoch 5 --num_step 10 \
  --step_size 4 --num_cameras 20 --num_points 5000 --gui
```

Add --ground only if appropriate for your scene. Close visualization windows as needed. If the simulator continually rejects seeds, inspect the starting pose and collision meshes. Continue at section 3.

## 2B. Use recorded point clouds without a reference URDF

Skip section 2A. The repo reads PLY files directly. Camera capture, calibration, depth conversion and background removal are your responsibility.

1. Capture several independent motion sequences from a common initial pose. Registration reuses the first sequence's initial clusters. Keep the base fixed and excite each joint independently across the dataset.
2. Transform each camera's observations to the same fixed coordinate frame in metres. Synchronize and merge views per timestamp. Remove the floor, workcell, people and unrelated objects. Avoid centering or rotating each frame independently.
3. Keep comparable point density across frames. Start near 5,000 valid XYZ points per frame. Save one Open3D-readable robot.ply per frame. No joint_cfg.txt is needed by [the registration loader](../PointCloud/cluster_icp.py).
4. For the commands below, supply five sequences V0000 through V0004 with ten frames 0000 through 0009 each. The 4_deg_20_cams directory is a lookup convention here. Record actual sensor count and motion separately. Extra subdirectories are interpreted as data.

Example first, second and last file paths:

```text
data/raw/my_arm/4_deg_20_cams/V0000/0000/robot.ply
data/raw/my_arm/4_deg_20_cams/V0000/0001/robot.ply
data/raw/my_arm/4_deg_20_cams/V0004/0009/robot.ply
```

## 3. Validate inputs and register motion

```bash
python - "$raw" "$seg" <<'PY'
import sys, numpy as np, open3d as o
from pathlib import Path
seq = sorted(d for d in Path(sys.argv[1]).iterdir() if d.is_dir())
assert len(seq) == 5, seq
for d in seq:
    frames = sorted(f for f in d.iterdir() if f.is_dir())
    assert len(frames) == 10, d
    for f in frames:
        xyz = np.asarray(o.io.read_point_cloud(str(f/"robot.ply")).points)
        assert len(xyz) > int(sys.argv[2]) and np.isfinite(xyz).all(), f
    print(d.name, "OK")
PY
```

Once all five pass:

```bash
python -u PointCloud/mlp_reg.py --robot "$robot" --num_video 5 \
  --step_size 4 --num_cameras 20 2>&1 | tee "logs/registration_${robot}.log"
```

Check [the registration outputs](existing_robots.md#4-train-the-registration-model) before continuing. Expect ten matrix files and ten cluster archives per sequence in the part directory.

## 4. Recover the tree and export

```bash
python PointCloud/coord_map.py --robot "$robot" --num_cameras 20 \
  --step_size 4 --end_video 5 --end_steps 10 --unknown_dof
```

[coord_map.py](../PointCloud/coord_map.py) searches candidate link counts from 4 through min(24, num_seg − 1). For a known joint count, set dof accurately and omit --unknown_dof. This is particularly important for one- and two-joint mechanisms. Keep the directory flags aligned across stages. Keep at least five frames because axis estimation uses a four-frame interval. For shorter recordings change both the sequence limit and frame limit to fit the available data.

Close plots and interactive viewers to advance. After export, Ctrl+C exits the final PyBullet loop. Inspect the generated file:

```bash
printf '%s\n' "$urdf"
grep -E '<joint |<parent |<child |<axis |<mesh ' "$urdf"
```

With the example settings the file is `data/urdf/my_arm_20_seg/4_deg_20_cams.urdf`. Link STLs are under `data/mesh/my_arm_20_seg/4_deg_20_cams/`. Reconstruction uses the first selected sequence for meshing. Keep those meshes and adjust references when moving the output to another package.

## 5. Validate before reuse

- Compare link count, base, parent-child relationships and axis positions/directions with the reference or held-out observations. Compare axes in a common frame, accounting for sign conventions.
- Inspect several poses in simulation. Merged links can indicate insufficient relative motion. Fragmented geometry can indicate occlusion, registration drift or poor voxel resolution.
- The exporter uses placeholder masses, inertias and limits. Supply independently validated dynamics, collision geometry and hardware limits before considering control use.
- Record input provenance, configuration, commands and failure cases. Generated data is ignored by Git. Review mesh redistribution permissions and privacy before sharing.
