# Controlled single-camera experiment

**Question.** For identical partial observations of a moving five-joint arm, does using visibility during registration and kinematic inference recover more correct joints or reduce axis errors? This benchmark stops after estimating the tree and axes. It measures kinematics independently of meshing, URDF packaging and the GUI. It does not test camera acquisition or adaptive keyframe selection.

[Original pipeline](pipeline.md) · [Proposed approach](proposed_pipeline.md) · [Prior work](literature_comparison.md) · [Runner](../experiments/compare.py)

```mermaid
flowchart TD
    A["Seeded five-joint motion"] --> B["One stationary depth camera"]
    B --> C["Sample each cloud once"]
    C --> D["Original registration and inference"]
    C --> E["Visibility and held clusters"]
    C --> F["Optional visibility-only ablation"]
    D --> G["First-frame link assignment and axis scoring"]
    E --> G
    F --> G
    A -->|"Labels and joint lines for scoring only"| G
    G --> H["Summary, failed trials and paired errors"]
```

## 1. Prepare Ubuntu

Use the existing [AutoURDF environment](existing_robots.md). From the repository root:

```bash
conda activate autourdf
unset PYTHONPATH
python -m unittest discover -s tests -v
python -c 'import torch, pybullet, open3d; from pytorch3d.loss import chamfer_distance; x=torch.rand(1,128,3,device="cuda"); print(torch.cuda.get_device_name(0),chamfer_distance(x,x,norm=1)[0].item())'
```

Expect the GPU name and a self-distance near zero. No ROS node, physical arm or external camera is needed. Every command requires a **new** output directory. The runner protects existing results, including incomplete ones. Use a new suffix on retries.

## 2. Render a preview

```bash
python -m experiments.compare --scene wx200 --seed 7 --generate-only --out data/preview7
cat data/preview7/scene.json
```

Check the constant camera pose, per-link pixel counts and the number of removed pixels. The preview skips fitting. Each full run regenerates the same seeded scene. For an asset-independent check replace wx200 with boxes and choose a new output directory. This second renderer intersects rays with a synthetic articulated box arm. Do not pool its scores with WX200.

## 3. Compare two observation conditions

Run these blocks separately. Both use the same WX200 configuration, motion, optical frame, sampling budget and seed.

```bash
python -m experiments.compare --scene wx200 --seed 7 --strip 0 --out data/wx7_clear
cat data/wx7_clear/summary.csv
```

```bash
python -m experiments.compare --scene wx200 --seed 7 --strip 24 --ablation --out data/wx7_strip
cat data/wx7_strip/summary.csv
cat data/wx7_strip/paired.json
```

The first command compares two methods under natural self-occlusion. The second adds a missing-depth band and a third method. Add --ablation to both commands for the full design. For a quick laptop smoke test use --frames 8 --points 1000, keeping both settings identical across comparisons. Short trials may provide too few supported rotations.

| Method | Registration | Kinematic inference |
|---|---|---|
| baseline | Original MLP and bidirectional L1 Chamfer | Original motion profiles and tree |
| masked | Depth-filtered Chamfer | Original inference |
| proposed | Depth-filtered fit, preserve poorly observed poses and templates | Shared support profiles, initial-pose adjacency, supported root motion and axis increments |

The baseline uses the fork's default algorithm, with seed control, headless execution and metric export. All methods use the same PLY files through symlinks, one sequence, 20 initial clusters and unknown DoF. Only visibility variants read camera depth and intrinsics. Ground-truth axes, poses and link identities are never passed to the estimator. Loss-only versus proposed bundles several changes, so a gain cannot be attributed to one of them without further ablations.

## 4. Controls and replication

- The [renderer](../experiments/scene.py) fixes a 640 × 480 camera with focal length 540 pixels at one azimuth for the entire trajectory. WX200 uses PyBullet DIRECT and TinyRenderer. The arm is posed kinematically, without a physics controller or collision rejection. The five arm joints move along smooth seeded sinusoids. The gripper is treated as part of link five.
- Defaults are 12 frames, 2,000 points, seed 7, azimuth 20 degrees, zero added axial noise and a 24-pixel strip. The camera frame uses positive Z forward and Y down. Depth and axis positions are in metres. The output folder label 4_deg_20_cams is inherited from the loader and does not describe this camera or motion.
- Natural self-occlusion comes from the depth buffer. The strip removes a band centered on the median foreground column in the middle third of the sequence. It models missing depth, not an opaque object returning a nearer depth. Use --strip 0 to disable. Foreground isolation is idealized using the rendered silhouette.
- All variants see the same selected timestamps. Random depth noise and sampling priorities are generated over the full pixel grid to avoid changing later frames when a band is removed. NumPy, Python and Torch seeds are set. CUDA kernels may still vary. Record the git revision, device and package versions.
- Use --azimuth to change viewpoint between trials and --noise-mm for independent pixel depth noise. Vary one factor at a time. Inspect coverage and motion before interpreting poor results.

Example paired sweep in Bash, after the smoke test:

```bash
for seed in 11 23 37; do
  for width in 0 24; do
    python -m experiments.compare --scene wx200 --seed "$seed" --strip "$width" \
      --ablation --out "data/wx_${seed}_w${width}" || echo "Inspect trial $seed width $width"
  done
done
```

## 5. Read the results

Each run writes frames, scene.json, truth.npz and one directory per method. During training use `tail -f data/wx7_strip/baseline/run.log` in another terminal. The stages run sequentially to avoid sharing GPU memory.

| Artifact | Meaning |
|---|---|
| summary.csv | Per-method status, link count, exact tree, matched/missing/extra joints, mean angle in degrees, line distance in mm and elapsed registration plus inference seconds |
| paired.json | Proposed minus baseline mean error over **common correct edges only** and IDs found exclusively by either method. Negative means lower error. Null means no shared joints. |
| METHOD/metrics.json | Per-joint errors, overlap counts and estimated-to-reference assignment |
| METHOD/links.npz and axes.json | First-frame point memberships and predicted joint lines in the camera frame |
| METHOD/run.log | Training output and exceptions. Inspect the last lines if a stage fails. |

Assignment uses nearest-point recovery of first-frame sample identities and maximum-overlap one-to-one Hungarian matching. Zero-overlap matches are rejected. Reference link zero is the base. Reference joint j connects j−1 to j. Only correctly directed edges enter axis scoring. Exact recovery requires six links and five correct edges. Missing initial coverage can prevent matching a true link. Inspect overlap counts before treating a match as reliable.

The [axis evaluator](../evaluation/compare_models.py) uses sign-invariant angular error and shortest line distance. Intersecting lines can have zero distance despite incorrect angles. Read both metrics together. A low error on one recovered joint is weak evidence compared with five correct joints. Report unmatched joints, failed trials and exact tree recovery before comparing paired errors. Do not count a failed trial as zero error.

If a method fails, the runner records failed in summary.csv, attempts remaining methods and exits nonzero. Paired scores require both principal runs to succeed. Inspect logs for unsupported graph, inadequate joint rotation, CUDA errors or missing packages. Never relax thresholds for just one test trial. Use a new development seed to tune settings.

## Validation status

Synthetic tests cover projection, repeatable poses, pose-independent label assignment, visibility, missing observations and paired errors. In a 12-frame box test at seed 7, changing the strip from 0 to 24 altered only frames 4–7. These are implementation checks. No WX200 performance results or improvements are claimed.
