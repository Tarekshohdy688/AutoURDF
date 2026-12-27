# Reproduce AutoURDF with an existing robot

Start with the five-joint WidowX example. It generates 50 simulated point clouds, estimates the motion of 20 clusters, and exports a URDF with STL meshes. For a different robot, see [the configuration table](#configured-models). For your own geometry or recordings, use [the new robot guide](new_robot.md).

These commands target the [replication branch](https://github.com/Tarekshohdy688/AutoURDF/tree/replication) of the [authors' implementation](https://github.com/jl6017/AutoURDF). Run them in **one Bash terminal from the repository root** on a graphical Ubuntu desktop. They describe a reproduction procedure, not measured accuracy or a guarantee that every model runs.

## 1. Check the environment

For an existing clone, change the directory below if needed. Confirm the branch before continuing. If your fork is named origin, fetch the guides with `git fetch origin` and switch with `git switch replication` after saving local changes.

```bash
cd ~/VS-env/AutoURDF
git branch --show-current
conda activate autourdf
unset PYTHONPATH
python -m pip check
python - <<'PY'
import torch, pytorch3d, open3d, pybullet, roma, skimage, pyvista, pymeshfix, mcubes
from pytorch3d.loss import chamfer_distance
assert hasattr(mcubes, "marching_cubes")
assert torch.cuda.is_available(), "Check nvidia-smi and your PyTorch build"
x = torch.rand(1, 256, 3, device="cuda")
print(torch.__version__, pytorch3d.__version__, torch.cuda.get_device_name(0))
print("Self-distance (near zero):", chamfer_distance(x, x)[0].item())
PY
```

Unsetting PYTHONPATH in this terminal keeps ROS Jazzy's Python 3.12 packages out of Python 3.9. The GPU test checks the compiled PyTorch3D operation used in registration. For a fresh environment, follow the [README](../README.md) for Python 3.9, PyTorch 2.4.1 with CUDA 12.4, torchvision 0.19.1 and PyTorch3D 0.7.7. Once those are installed, use:

```bash
python -m pip install -r requirements.txt roma scikit-image==0.22.0 vtk==9.3.1
```

The fork pins PyMCubes, imported as mcubes. Repeat the checks before proceeding.

## 2. Select a model and check paths

```bash
robot=wx200_5
seg=$(python -c 'import json,sys; print(json.load(open("parameters.json"))[sys.argv[1]]["num_seg"])' "$robot")
raw="data/raw/$robot/4_deg_20_cams"
part="data/part/${robot}_${seg}_seg/4_deg_20_cams"
urdf="data/urdf/${robot}_${seg}_seg/4_deg_20_cams.urdf"
mkdir -p logs data/image
set -o pipefail
python - "$robot" <<'PY'
import json, sys
from pathlib import Path
p = json.load(open("parameters.json"))[sys.argv[1]]
print(p["gt"], "controlled joints:", p["dof"], "clusters:", p["num_seg"])
assert Path(p["gt"]).is_file(), "Fix the gt path or select another model"
PY
ls -ld "$raw" "$part" "$urdf" 2>/dev/null
```

No output from ls is normal on a fresh run. **If paths already exist, back up the experiment or reuse the completed stage.** Simulation can delete rejected seed directories, registration can reuse earlier clusters, and reconstruction overwrites the same URDF even if you change the number of sequences. Use a fresh robot key for independent trials.

## 3. Generate the dataset

For wx200_5 the short command is `bash scripts/dataset.sh`. Run it **or** the equivalent parameterized block below once. The Python default is 20 cameras despite an older shell comment.

```bash
ground=()
if [[ "$robot" == wx200_5 ]]; then ground=(--ground); fi
python -u Sim/sim_data.py --robot "$robot" "${ground[@]}" \
  --epoch 5 --num_step 10 --step_size 4 --num_cameras 20 --num_points 5000 \
  2>&1 | tee "logs/dataset_${robot}.log"
```

Here epoch counts accepted motion sequences. The simulator retries collisions, so seed numbers can have gaps. Add `--gui` for PyBullet or `--vis` for extra visualization. The script also animates accepted sequences at the end. Close interactive viewers to continue.

```bash
python - "$raw" <<'PY'
from pathlib import Path
import sys, open3d as o
seq = sorted(Path(sys.argv[1]).glob("V*/"))
assert len(seq) == 5, seq
for d in seq:
    clouds = sorted(d.glob("*/robot.ply"))
    assert len(clouds) == 10, (d, len(clouds))
    sizes = [len(o.io.read_point_cloud(str(f)).points) for f in clouds]
    print(d.name, sizes)
    assert min(sizes) > 0
PY
```

## 4. Train the registration model

For wx200_5 the shortcut is `bash scripts/registration.sh`. The following equivalent command saves a log. Run only one.

```bash
python -u PointCloud/mlp_reg.py --robot "$robot" \
  --num_video 5 --step_size 4 --num_cameras 20 \
  2>&1 | tee "logs/registration_${robot}.log"
```

Expect five raw directories. Watch GPU memory with `watch -n 1 nvidia-smi` in another terminal. The outputs needed downstream are transforms and clusters per frame. Check them before reconstructing:

```bash
python - "$raw" "$part" <<'PY'
import sys, numpy as np
from pathlib import Path
raw, part = map(Path, sys.argv[1:])
seq = sorted(raw.glob("V*/"))
assert len(seq) == 5
for d in seq:
    for i in range(10):
        m = part/d.name/"matrix"/f"{i:04}.npy"
        c = part/d.name/"cluster"/f"{i:04}.npz"
        assert np.isfinite(np.load(m)).all(), m
        with np.load(c) as z:
            assert z.files, c
    print(d.name, "10 matrix/cluster pairs OK")
PY
```

## 5. Reconstruct and inspect

```bash
python PointCloud/coord_map.py --robot "$robot" --step_size 4 \
  --num_cameras 20 --end_video 5 --end_steps 10 --unknown_dof
```

Explicitly request five sequences. The default is one. Omit `--unknown_dof` to use the configured joint count. Use known count for one- or two-joint objects because the automatic search starts at four links. Close plots and Open3D windows as they appear. The final PyBullet viewer runs until Ctrl+C after export.

```bash
python - "$urdf" <<'PY'
import sys, pathlib, xml.etree.ElementTree as ET
f = pathlib.Path(sys.argv[1])
r = ET.parse(f).getroot()
links, joints = r.findall("link"), r.findall("joint")
print(f, len(links), "links,", len(joints), "joints")
assert len(links) == len(joints)+1
for m in r.iter("mesh"):
    p = pathlib.Path(m.get("filename"))
    assert p.is_file() or (f.parent/p).is_file(), p
PY
```

For wx200_5 inspect whether the result has six links and five revolute joints. Check the parent chain, axes and meshes against the input. A valid XML file alone does not establish accuracy. Keep the referenced data/mesh files with the URDF. The exporter uses placeholder dynamics and limits. Never use these as hardware control parameters.

## Configured models

Values come from [parameters.json](../parameters.json). Change robot in section 2 and rerun the path setup. The counts describe this experiment, not necessarily the manufacturer's full mechanism.

| Key | Controlled DoF | Initial clusters |
|---|---:|---:|
| `wx200_4` | 4 | 15 |
| `wx200_5` | 5 | 20 |
| `franka` | 6 | 20 |
| `ur5` | 5 | 20 |
| `bolt` | 6 | 30 |
| `allegro` | 11 | 30 |
| `allegro_16` | 16 | 35 |
| `solo8` | 8 | 35 |
| `nao` | 11 | 35 |
| `pxs` | 18 | 45 |
| `op3` | 13 | 45 |
| `laptop` | 1 | 10 |
| `dishwasher` | 1 | 20 |
| `trashcan` | 1 | 10 |
| `faucet` | 1 | 50 |
| `storage` | 2 | 40 |
| `toilet` | 1 | 40 |
| `wx200_real_4` | 4 | 20 |
| `wx200_real_5` | 5 | 20 |

The franka entry uses a Panda model with six controlled joints, not an FR3. The configured nao file could not be verified in this branch. Check its assets first. wx200_real keys do not download recordings. Running the simulator uses their configured URDF.

## Troubleshooting

- Zero raw directories usually means mismatched robot, step size, camera count or working directory. Keep these identical across stages.
- For a quick trial use one sequence at all stages (epoch, num_video and end_video set to 1). This reduces total work but may not lower peak GPU memory. For memory pressure reduce num_points during fresh simulation.
- If results differ, record the commit (`git rev-parse HEAD`), accepted seeds, package versions and flags. Keep logs local unless reviewed. The repository ignores generated data directories.

Source code: [simulator](../Sim/sim_data.py), [registration](../PointCloud/mlp_reg.py), [reconstruction](../PointCloud/coord_map.py), [exporter](../PointCloud/compute_joints.py).
