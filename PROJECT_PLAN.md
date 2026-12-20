# ObjSLAM MT Modernization — Project Plan

## 1. Project objective

Modernize [MT_ObjSLAM](https://github.com/khuang93/MT_ObjSLAM?utm_source=chatgpt.com) from its 2018 **InfiniTAM + RGB-D + instance segmentation + per-object TSDF** architecture into a modern object-centric SLAM and reconstruction research platform.

The project should preserve the strongest idea from the original thesis:

> **Objects are persistent 3D entities with their own geometry, pose, appearance and identity—not merely semantic labels attached to a global map.**

The target system should eventually combine:

**modern visual geometry → persistent object association → Gaussian/SDF reconstruction → semantic spatial memory → object-aware localization and loop closure.**

---

## 2. Target architecture

```text
                       RGB / RGB-D
                            │
             ┌──────────────┴───────────────┐
             │                              │
             ▼                              ▼
     Geometry / SLAM Frontend       Instance Understanding
       VGGT / MASt3R etc.            SAM + DINO/CLIP
             │                              │
             ├── camera poses               ├── masks
             ├── depth/point maps           ├── embeddings
             ├── correspondences            └── semantics
             │                              │
             └──────────────┬───────────────┘
                            ▼
                   Object Association
              geometry + appearance + motion
                            │
                 ┌──────────┴──────────┐
                 ▼                     ▼
           Background Map       Persistent Objects
                 │                     │
                 │              ┌──────┼──────┐
                 │              ▼      ▼      ▼
                 │            pose   semantic motion
                 │                     │
                 ▼                     ▼
             Gaussian / SDF Scene Representation
                            │
             ┌──────────────┼──────────────┐
             ▼              ▼              ▼
         Tracking     Reconstruction   Relocalization
                                          /
                                    Loop Closure
```

---

# 3. Workstreams

### WS1 — Legacy baseline

**Goal:** preserve the 2018 implementation as a reproducible reference.

- Containerize original MT_ObjSLAM.
- Document InfiniTAM dependency versions.
- Remove hard-coded filesystem assumptions.
- Recover original TUM/LPD evaluation pipeline.
- Reproduce original trajectory and reconstruction results.
- Export standardized trajectories, masks, meshes and timing.
- Tag frozen version as `legacy-2018`.

**Deliverable:** reproducible baseline rather than spending significant effort modernizing legacy C++.

---

### WS2 — New codebase

Create a clean implementation rather than progressively replacing InfiniTAM internals.

Suggested layout:

```text
objslam2/
├── configs/
├── datasets/
│   ├── tum/
│   ├── replica/
│   ├── scannet/
│   └── custom/
├── frontend/
│   ├── tracking/
│   ├── geometry/
│   └── keyframes/
├── perception/
│   ├── segmentation/
│   ├── features/
│   └── object_detection/
├── association/
├── objects/
│   ├── object.py
│   ├── object_manager.py
│   └── motion_model.py
├── mapping/
│   ├── gaussian/
│   ├── sdf/
│   └── hybrid/
├── optimization/
│   ├── pose_graph/
│   └── bundle_adjustment/
├── loop_closure/
├── visualization/
├── evaluation/
└── third_party/
```

Default stack:

- Python 3.12+
- PyTorch
- CUDA
- modern CMake only for native modules
- Eigen/Sophus or equivalent SE(3) library
- CUDA Gaussian rasterizer
- PyTorch bindings for performance-critical components
- `uv`/Conda + Docker for reproducibility

Avoid making ROS a core dependency. Add ROS 2 integration later as an I/O layer.

---

# 4. Phase I — Modern static reconstruction baseline

**Target: 2–4 weeks**

Before object-level mapping, establish a strong modern scene-level baseline.

### Inputs

Initially retain **RGB-D**, because it makes direct comparison with MT_ObjSLAM substantially easier.

Datasets:

1. TUM RGB-D
2. Replica
3. ScanNet / ScanNet++
4. Original MT_ObjSLAM data, if recoverable

### Implement

```text
RGB-D
  ↓
camera tracking
  ↓
keyframe selection
  ↓
Gaussian initialization
  ↓
Gaussian optimization
  ↓
novel-view rendering
```

Use existing implementations as references rather than inventing the entire Gaussian mapper.

Compare against systems such as SplaTAM and Gaussian-SLAM.

### Metrics

**Tracking**

- ATE RMSE
- RPE translation
- RPE rotation

**Rendering**

- PSNR
- SSIM
- LPIPS

**Geometry**

- depth L1
- accuracy
- completion
- Chamfer distance where GT geometry exists

**System**

- FPS
- VRAM
- map size
- Gaussians/keyframe

### Milestone M1

> **Modern GS-SLAM baseline running reproducibly on TUM and Replica.**

---

# 5. Phase II — Modern object perception

**Target: 2–3 weeks**

Replace the original prepared semantic masks.

Pipeline:

```text
RGB
 ↓
SAM-family segmentation
 ↓
instance masks
 ↓
DINO / CLIP features
 ↓
ObjectObservation
```

Define a central abstraction:

```python
@dataclass
class ObjectObservation:
    frame_id: int
    mask: Tensor
    bbox: Tensor

    semantic_embedding: Tensor
    appearance_embedding: Tensor

    depth_points: Tensor | None

    confidence: float
```

Importantly:

**do not assign persistent object IDs at segmentation time.**

Segmentation produces observations. The association layer decides identity.

### Milestone M2

> **Online open-vocabulary instance observations generated directly from RGB/RGB-D input.**

---

# 6. Phase III — Persistent 3D object association

This should become one of the project's major research components.

Replace the old:

```text
same semantic label
       +
2D overlap
       +
3D overlap
```

with probabilistic/multi-cue association.

For observation \(z_i\) and persistent object \(O_j\):

\[
C_{ij} =
\lambda_g C_{geometry} +
\lambda_a C_{appearance} +
\lambda_s C_{semantic} +
\lambda_m C_{motion}
\]

Candidate cues:

### Geometry

- 3D bounding-box overlap
- projected-map IoU
- Gaussian visibility
- point-to-SDF residual
- relative object position

### Appearance

DINO-style embedding similarity:

\[
C_a = 1-\cos(f_i,f_j)
\]

### Semantic

CLIP/open-vocabulary embedding agreement.

### Temporal

Predicted object pose and visibility.

Then solve assignment using Hungarian matching initially.

Later investigate learned association.

### Persistent entity

```python
class ObjectEntity:
    object_id

    T_world_object

    semantic_embedding
    appearance_embedding

    observations

    gaussian_map
    sdf_map

    motion_state
    pose_covariance

    lifecycle_state
```

Lifecycle:

```text
NEW
 ↓
ACTIVE
 ↓
OCCLUDED
 ↓
LOST
 ↓
REOBSERVED

or

REMOVED
```

### Milestone M3

> **An object can disappear for tens/hundreds of frames and be correctly re-associated when observed again.**

This is considerably more meaningful than frame-to-frame segmentation consistency.

---

# 7. Phase IV — Object Gaussian submaps

This is the direct modern descendant of MT_ObjSLAM.

Original:

```text
ObjectInstance
    ↓
ObjectInstanceScene
    ↓
InfiniTAM TSDF
```

Modern:

```text
ObjectEntity
    ↓
ObjectGaussianMap
    ↓
{μ, Σ, α, SH/features}
```

Every persistent object owns a reconstruction in an **object-local coordinate frame**:

\[
p_W = T^W_O p_O
\]

rather than permanently baking geometry into world coordinates.

This distinction becomes essential once objects can move.

Scene:

```text
WorldMap
│
├── BackgroundMap
│
├── ObjectMap #1
├── ObjectMap #2
├── ObjectMap #3
└── ...
```

The renderer transforms the appropriate submaps into camera coordinates.

### Key experiment

Compare:

**A. One global Gaussian map**

versus

**B. background + per-object Gaussian maps**

under identical camera poses and observations.

Evaluate:

- reconstruction quality
- object boundaries
- memory
- rendering quality
- robustness to segmentation errors
- object removal
- object movement

### Milestone M4

> **Complete object-centric Gaussian reconstruction of Replica/ScanNet scenes.**

---

# 8. Phase V — Hybrid Gaussian + SDF mapping

Don't assume 3DGS is the final geometry representation.

For robotics, an explicit surface representation remains valuable.

Use:

```text
ObjectEntity
│
├── GaussianMap
│     appearance
│     differentiable rendering
│     features
│
└── SDF
      geometry
      meshing
      collision
      geometric association
```

Potential strategy:

\[
\text{object} =
\text{coarse metric SDF}
+
\text{appearance Gaussians}
\]

Gaussians explain appearance while SDF constrains geometry.

Investigate whether the SDF can regularize Gaussian positions:

\[
L_\text{surface}
=
\sum_i |SDF(\mu_i)|
\]

so Gaussian means remain near actual surfaces.

### Milestone M5

> **Objects simultaneously expose photorealistic Gaussian rendering and metrically useful geometry.**

---

# 9. Phase VI — Modern tracking frontend

Only after the mapping/object architecture works should the project move away from RGB-D/known depth.

Evaluate two approaches.

### Track A — Conventional robust frontend

Potential components:

- ORB-SLAM3
- DROID-style tracking
- learned features
- geometric BA

Advantages:

- understandable failure modes
- fast
- strong baseline

### Track B — foundation geometry

Investigate:

- MASt3R
- VGGT
- successors available when implementation begins

Frontend provides:

```text
T_camera
depth / point map
correspondences
confidence
```

Object mapping consumes these estimates.

The architecture should therefore expose:

```python
class GeometryFrontend:
    def process(frame) -> GeometryEstimate:
        ...
```

so frontend research remains decoupled from mapping.

### Milestone M6

> **Monocular object-centric reconstruction without depth sensors.**

---

# 10. Phase VII — Object-based loop closure

This is where the original thesis concept becomes particularly interesting again.

Instead of asking only:

> Does this image look like a previous image?

also ask:

> Am I seeing the same constellation of persistent objects?

Represent place \(P\) as an object graph:

\[
G_P = (V,E)
\]

Nodes:

```text
chair
table
monitor
plant
...
```

Edges encode spatial relationships:

\[
T^{O_i}_{O_j}
\]

Candidate retrieval can use object descriptors, followed by geometric verification.

Example:

```text
Current:
 chair #? ──1.2m── table #?
                    │
                  monitor

Map:
 chair #17 ──1.18m─ table #4
                     │
                  monitor #8
```

This gives a loop hypothesis independently of pure image appearance.

Then estimate camera/world alignment from object correspondences.

### Key evaluation

Compare:

1. image-only retrieval
2. object-only retrieval
3. combined retrieval

under:

- lighting changes
- viewpoint changes
- partial occlusion
- moved objects

### Milestone M7

> **Object-assisted relocalization and loop closure outperforming appearance-only baseline under selected perturbations.**

---

# 11. Phase VIII — Dynamic objects

This is the most ambitious research stage.

Each object receives an independent pose:

\[
T^W_{O_i}(t)
\]

and the camera:

\[
T^W_C(t).
\]

An observation constrains both.

Object motion state:

```text
STATIC
TEMPORARILY_STATIC
DYNAMIC
UNKNOWN
```

Crucially, don't automatically discard dynamic-category objects.

A parked vehicle, chair or person standing still can provide localization information until evidence indicates motion.

Estimate:

\[
P(\text{dynamic}\mid z_{1:t})
\]

from:

- optical flow
- reprojection residual
- object pose inconsistency
- segmentation
- semantic prior
- multi-frame geometry

Once an object moves:

```text
object Gaussian model remains unchanged
            +
T_world_object changes
```

rather than corrupting the static world map.

### Milestone M8

> **Camera and independently moving rigid objects jointly tracked in an object-centric map.**

---

# 12. Phase IX — Semantic spatial memory

At this point ObjSLAM becomes more than SLAM.

Queries become possible:

```text
"Find the red chair."

"Where was the backpack last seen?"

"Which objects moved?"

"Render the room without the table."

"Show all objects similar to this image."

"What is on the desk?"
```

Object database:

```text
Object #17
──────────
semantic:
    chair        0.94
    office chair 0.91

appearance embedding:
    [768-D]

pose:
    T_world_object

geometry:
    SDF

rendering:
    18,432 Gaussians

first_seen:
    frame 122

last_seen:
    frame 4912

motion:
    STATIC

observations:
    187
```

This connects SLAM with embodied/spatial AI much more strongly than merely producing a pretty 3D reconstruction.

---

# 13. Evaluation matrix

Every major feature should have an ablation.

| Experiment | Baseline | Proposed |
|---|---|---|
| Mapping | global GS | object GS |
| Geometry | GS | GS + SDF |
| Association | IoU | geometry + DINO |
| Semantics | fixed labels | open vocabulary |
| Tracking | photometric | geometry foundation model |
| Loop closure | image retrieval | image + object graph |
| Dynamics | mask dynamic | explicit object motion |
| Input | RGB-D | monocular |

Avoid changing several components simultaneously without an ablation path.

---

# 14. Proposed milestone schedule

A realistic research-oriented sequence:

```text
Month 1
├── legacy reproduction
├── new repo
└── GS baseline
          M1

Month 2
├── SAM/DINO perception
└── persistent association
          M2/M3

Month 3
├── object Gaussian submaps
└── evaluation
          M4

Month 4
├── SDF integration
└── geometry experiments
          M5

Month 5
├── MASt3R/VGGT frontend
└── monocular operation
          M6

Month 6
├── object loop closure
└── relocalization
          M7

Month 7–8
├── dynamic objects
├── joint pose estimation
└── extensive evaluation
          M8

Month 9
├── semantic spatial memory
├── ablations
└── paper/demo
```

For a spare-time project, I'd treat these as **phases rather than literal months**.

---

# 15. First concrete MVP

The first MVP should be deliberately narrower:

### **ObjSLAM2-MVP**

**Input:** RGB-D + online segmentation  
**Dataset:** Replica  
**Camera poses:** ground truth initially  
**Representation:** 3D Gaussian submaps  
**Objects:** static only  
**Association:** geometry + DINO  
**Semantics:** CLIP  
**Output:** independently reconstructed background and persistent objects.

Success criterion:

```text
Replica RGB-D sequence
        ↓
online segmentation
        ↓
persistent IDs
        ↓
┌───────────────┐
│ Background GS │
├───────────────┤
│ Chair #1 GS   │
│ Chair #2 GS   │
│ Table #1 GS   │
│ Sofa #1 GS    │
└───────────────┘
        ↓
combined rendering
```

**Do not implement SLAM initially.**

Use GT poses.

That isolates the central hypothesis:

> **Does a persistent object-centric Gaussian representation provide a useful map abstraction?**

Once that works, replace GT poses with a SLAM frontend.

---

# 16. Immediate backlog

### P0 — Foundation

- [ ] Preserve/tag current repository.
- [ ] Recover original thesis/datasets/evaluation.
- [ ] Create `ObjSLAM2` branch or preferably a new repository.
- [ ] Establish Docker/CUDA environment.
- [ ] Implement common camera/SE(3)/frame abstractions.
- [ ] Implement Replica loader.
- [ ] Add trajectory/rendering/reconstruction evaluation.

### P1 — MVP

- [ ] Integrate Gaussian renderer.
- [ ] Reconstruct static scene from GT RGB-D poses.
- [ ] Integrate segmentation.
- [ ] Generate `ObjectObservation`.
- [ ] Extract DINO/CLIP descriptors.
- [ ] Implement persistent association.
- [ ] Implement `ObjectEntity`.
- [ ] Create per-object Gaussian maps.
- [ ] Composite object maps into full scene.
- [ ] Evaluate against global GS baseline.

### P2 — Research system

- [ ] Add SDF representation.
- [ ] Replace GT poses with SLAM.
- [ ] Add object graph.
- [ ] Implement object relocalization.
- [ ] Implement object-assisted loop closure.
- [ ] Add monocular frontend.
- [ ] Add object motion states.
- [ ] Joint camera/object optimization.

### P3 — Publication/demo

- [ ] ScanNet++ evaluation.
- [ ] Dynamic-scene dataset evaluation.
- [ ] Ablation study.
- [ ] Runtime profiling.
- [ ] Interactive semantic map viewer.
- [ ] Object search/query demo.
- [ ] Reproducible benchmark scripts.
- [ ] Paper/report.

---

## 🎯 North-star deliverable

The end product should **not** be defined as “Gaussian-Splatting MT_ObjSLAM.”

It should be:

> **A real-time object-centric spatial mapping system that reconstructs a scene as persistent semantic 3D entities, jointly reasons about camera and object poses, and uses those entities for reconstruction, relocalization, loop closure and dynamic-scene understanding.**

That preserves what was distinctive about the original MT_ObjSLAM while replacing essentially every component whose state of the art has moved on since 2018.