# Literature comparison: what would the fixed-camera experiment contribute?

**Assessment • 27 December 2026.** Single-view capture, motion-based segmentation, automatic articulation recovery and occlusion-aware registration all have precedents. A defensible research question is whether **carrying cluster visibility from the depth fit into kinematic evidence** reduces false rigid connections and axis error on a moving serial arm. This is a hypothesis. Neither priority nor improved performance has been established.

[Original pipeline](pipeline.md) · [Proposed experiment](proposed_pipeline.md)

## Closest comparisons

This targeted review compares the task, observation regime and treatment of missing motion. The links point to primary papers or author summaries. The 2026 preprints are abstract-level comparisons. A difference in emphasis does not establish absence of a feature in another method.

| Study | What overlaps with this proposal | What to distinguish or test |
|---|---|---|
| [Chang and Zwicker, Global Registration of Dynamic Range Scans (2011)](https://cseweb.ucsd.edu/~wychang/papers/chang11global.html) | Jointly registers dynamic range scans to reconstruct articulated geometry. | Registration of moving parts is prior art. Evaluate the inferred joint lines as well as surface alignment. |
| [ArticulatedFusion, ECCV 2018](https://www.ecva.net/papers/eccv_2018/papers_ECCV/html/Chao_Li_ArticulatedFusion_Real-time_Reconstruction_ECCV_2018_paper.php) | A live single RGB-D stream already supports joint estimation of geometry, motion and segmentation through a deformation graph. | Single-camera streaming is engineering here. Score the explicit rooted tree and revolute axes of the arm. |
| [Nunes and Demiris, ICCV 2019](https://openaccess.thecvf.com/content_ICCV_2019/papers/Nunes_Online_Unsupervised_Learning_of_the_3D_Kinematic_Structure_of_Arbitrary_ICCV_2019_paper.pdf#page=1) | Online 3D kinematic structure learning from RGB-D with incomplete trajectories. | Do not claim first missing-track handling. Compare partial track support with explicit ray-depth visibility of rigid clusters. |
| [Heiden et al., Inferring Articulated Rigid Body Dynamics from RGBD Video (2022)](https://arxiv.org/abs/2203.10488) | Inverse rendering and differentiable simulation recover articulated parameters from video. | This fork targets geometric and kinematic recovery. It does not identify inertias or friction. |
| [AutoURDF, Lin et al., CVPR 2025](https://arxiv.org/html/2412.05507v1) | Direct baseline. Cluster registration, grouping, topology, axis estimation and URDF export. Appendix A.2 uses ten physical WX200 scans. | Replace separately reconstructed pose scans with continuous fixed-camera observations. Use the unchanged estimator on the same observations as the control. |
| [ArtiPoint, Articulated Object Estimation in the Wild, CoRL 2025](https://proceedings.mlr.press/v305/werby25a.html) | RGB-D tracks and factor graphs recover part trajectories and axes under partial observation and camera motion. | Particularly close. Test whether depth support changes downstream graph and joint accuracy, even with a stationary camera. A fixed camera alone is a restriction. |
| [Occlusion-Aware Registration, ICLR 2025](https://proceedings.iclr.cc/paper_files/paper/2025/hash/525338e0d98401a62950bc7c454eb83d-Abstract-Conference.html) | Robust non-rigid alignment under occlusion via adaptive correntropy and local reconstruction. | Robust loss design is established. Compare explicit visibility to a robust or trimmed correspondence baseline. |
| [Track2Art, September 2026 preprint](https://arxiv.org/abs/2609.27675) | RGB-D interaction video, lifted tracks, rigid-part grouping and directed kinematic relationships. | Compare cluster-based fitting with learned point tracking. Evaluate missed links and target the same joints. |
| [ArtKit, November 2026 preprint](https://arxiv.org/abs/2611.33403) | Often single-view RGB-D video, part completion, tree and typed joints using a generative geometry prior. | No claim to first video-to-model reconstruction. Evaluate observed geometry separately from unseen surfaces and avoid claiming complete recovery. |

## Claim boundaries

| Proposed element | Assessment | Evidence still needed |
|---|---|---|
| ROS 2 logging, foreground extraction, keyframe sampling, PLY conversion | Reproducibility and systems contribution | Release calibration, synchronization, thresholds and failure cases. |
| A depth gate on Chamfer distance | Adaptation of established visibility reasoning | Compare full, trimmed and visibility-filtered losses at equal point budgets. Test sensitivity to depth tolerance. |
| Exclude unsupported clusters from both linkage and joint estimation | Candidate algorithmic contribution within AutoURDF | Compare against registration-only masking. Show that a held estimate never counts as zero motion. |
| Controlled fixed-view robot benchmark | Potential empirical contribution | Publish repeatable splits, motion and occlusion annotations, failure rates and evaluation code. |
| Accurate hidden geometry, unconstrained joint types, online inference | Unsupported claims | The baseline exports revolute joints and placeholder physical values. Missing observations cannot verify hidden surfaces. |

## Decisive experiment

Run the [four conditions](proposed_pipeline.md) on identical sessions. Add a fifth condition with **the same frames and masked fit as D**, but also propagate support into resampling, graph estimation and axis fitting. Compare D against this fifth condition to isolate the proposed mechanism. Record how often a valid tree cannot be formed. Compare with ArtiPoint and Track2Art where available and disclose differences in inputs or supervision.

For cluster validity indicators $v_{it}$, use pair support $n_{ij}=\sum_t v_{it}v_{jt}$. For observed pair scores $d_{ijt}$, evaluate $\sum_t v_{it}v_{jt} d_{ijt}/n_{ij}$ only above a prespecified support minimum. Insufficient evidence is unknown. For a joint increment require both links at both endpoints plus measurable relative rotation. These are experimental design choices.

Hold out entire trajectories and viewpoints. Use CAD and encoders only in evaluation. Report exact tree recovery, missed and unmatched joints, angular error in degrees, axis distance in mm, and failure rates by occlusion severity. Estimate paired uncertainty over sessions, not correlated frames. Reject the improvement claim if apparent gains come from dropping hard joints or reducing tree recovery.

**Scope.** Targeted search of primary literature for robot model recovery, single-view RGB-D articulation, incomplete trajectory learning and occluded point registration. This is not an exhaustive review. Verify full preprints, new releases and equivalent methods before asserting originality in a submission.
