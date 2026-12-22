# GTA SA skeleton bridge — read-only milestone

This stage adds a read-only RenderWare/HAnim sampler and a host-testable mapping
from the GTA SA skeleton to Newdoll's 21 controller segments. It does not drive
a ped, pause animation, alter health/state, change a matrix, or enable ragdoll.

## Source bone tags

The probe requests these GTA SA HAnim eBoneTag IDs:

| Bone | Tag |
| --- | ---: |
| Pelvis | 1 |
| Spine | 2 |
| Spine1 | 3 |
| Neck | 4 |
| Head | 5 |
| Right clavicle / upper arm / forearm / hand | 21 / 22 / 23 / 24 |
| Left clavicle / upper arm / forearm / hand | 31 / 32 / 33 / 34 |
| Left thigh / calf / foot | 41 / 42 / 43 |
| Right thigh / calf / foot | 51 / 52 / 53 |

These are HAnim node IDs, not PED_NODE indexes in the ped's 19-entry
m_apBones array. The adapter resolves every ID through RpHAnimIDGetIndex()
and checks the returned index against numNodes; it never uses a tag directly
as a matrix-array offset.

## Mapping to controller segments

Newdoll has 21 body segments while this GTA SA mapping uses 19 source bones.
Two controller centres are derived without inventing new skeleton nodes:
Spine2 is the midpoint between Spine1 and Neck, and Chest is the midpoint
between the two clavicle transforms. Quaternion midpoints use sign-corrected
normalized linear interpolation.

## Sampling and coordinate space

The Android-only probe finds a skin HAnim hierarchy on the ped's RenderWare
clump, reads its matrix array, and extracts transforms for the required tags.
The returned pose is in ped object space. For the ordinary world-space HAnim
hierarchy, the ped entity matrix is used to inverse-transform the sampled bone
matrices into that object space. This is read-only and does not write matrices
back to the entity or hierarchy.

An optional diagnostic can be enabled with [Diagnostics] probe_player_skeleton=1.
It listens after CPed::PreRenderAfterTest for the player only and samples once
per 120 player pre-render callbacks. This is a diagnostic hook, not a physics
hook. It logs whether the source pose is valid plus a few object-space points.

With log_bone_orientations=1 (default), every third successful world-space
sample logs a 3x3 orientation matrix for each of the 19 source bones relative
to the ped root, plus a second matrix relative to the nearest ancestor that is
also one of those 19 sampled bones. The parent chain is reconstructed from the
HAnim node array's matrix indices and PUSH/POP flags, matching RenderWare's
matrix-stack traversal. RpHAnimNodeInfo::pFrame is only an optional attachment
mapping and is not used as the authoritative topology. The log also reports
the immediate HAnim parent node ID. Matrix rows are the reference
right/forward/up axes and columns are the bone right/forward/up axes. Local-space
hierarchies skip these root-relative diagnostics until their transform
composition is implemented.

The same sample records each bone's complete ped-local transform and, when a
sampled ancestor exists, its complete transform in that ancestor's local space.
The log includes relative position, quaternion, and Euclidean parent-relative
segment length. These offsets are calculated from the original world-space
HAnim transforms before ped-root removal, so common world translation and
rotation should cancel out. They are calibration observations, not a bind pose
or finalized physics-joint anchor. All sampling and logging remain read-only.

The sampler is read-only. It does not call UpdateRpHAnim, call
GetBonePosition(updateSkinBones=true), edit HAnim matrices, touch the ped's
animation flags, or hand animation ownership to Newdoll.

## Gates still required

- Enable the optional diagnostic on GTA SA 2.10 ARM64 and confirm it logs valid
  player poses without a crash.
- Runtime-check every bone's ped-root and nearest sampled-parent relative
  orientation and transform on standing, walking, running, turning, and mirrored
  limb poses.
- Confirm parent-relative segment lengths remain stable across those poses and
  character movement; investigate any drift before treating them as joint offsets.
- Confirm the actual HAnim frame parent chain and any bones whose nearest
  ancestor is not represented in the 19 sampled tags.
- Confirm the chosen skin atomic/hierarchy is stable across skin/clothing models.
- Convert object-space pose and velocity to a consistent world-space solver basis.
- Build final segment offsets/anchors from verified CJ/NPC proportions. The
  current parent-relative values are sampled pose offsets, not validated
  bind-pose joint anchors.
- Implement write-back and native death/ragdoll ownership handoff behind a
  kill-switch only after read-only sampling is proven stable.

Until these gates are passed, this is a mapping/probe build, not an in-game
active ragdoll.
