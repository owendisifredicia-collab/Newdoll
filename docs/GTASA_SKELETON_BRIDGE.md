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

## Mapping to controller segments and joint anchors

The 19 HAnim transforms are treated as joint/pivot origins, not automatically as
the centres of 21 rigid body segments. The mapper builds segment centres from
the source pivots:

- Pelvis remains at the pelvis transform.
- Thigh and shin centres are the midpoints of hip-to-knee and knee-to-ankle.
  The terminal foot remains at the ankle pivot because no toe/foot-end tag is
  sampled yet.
- The pelvis-to-neck torso path runs through Spine1. It is split by arc length
  into four controller centres: Spine0, Spine1, Spine2 and Chest. The source
  Spine and Pelvis origins are nearly coincident in the current player log, so
  their midpoint defines the trunk root rather than a zero-length segment.
- Neck is the midpoint between Neck and Head pivots; Head remains at its sampled
  transform.
- Clavicle, upper-arm and forearm centres are midpoints between adjacent
  proximal/distal pivots. Terminal hands remain at the wrist pivots because no
  finger/end-of-hand tag is sampled.

The same 20-link topology used by the controller receives 20 shared joint
centres. Each centre is expressed twice: once in the parent segment's local
frame and once in the child segment's local frame. This is the data needed to
populate `JointDefinition::parentAnchor` and `childAnchor` without confusing
ped-local coordinates with part-local coordinates.

Neck/Clavicle and Pelvis/Spine origins can coincide in GTA SA. Those are
recorded as co-located pivots rather than being artificially separated. Hand
and foot centres are still endpoint approximations, and torso segmentation is
a procedural four-part fit, not a measured bind pose. Nothing in this stage
changes the controller's live joint definitions or writes to the game
skeleton; the anchor map is diagnostic/calibration output only.

## Controller pose binding and calibration

The mapper can now initialize a standalone `ActiveRagdollController` from one
valid `SkeletonPose`:

- Each of the 21 segment transforms is copied into its matching controller
  `BodyPart`. The controller's current safe mass and shape defaults are retained.
- Each of the 20 `SkeletonJointAnchor` records supplies the corresponding
  `JointDefinition::parentAnchor` and `childAnchor` in the connected parts'
  local frames.
- The sampled relative segment rotations are captured as the initial muscle
  target pose.
- A consistency pass transforms both local anchors back into ped-local space
  and measures their mismatch against the shared sampled joint centre. Binding
  is rejected if any anchor differs by more than 0.001 game units.

The optional `log_controller_binding=1` diagnostic runs this conversion on a
temporary controller every third successful player sample and reports the
bound part/joint counts plus the maximum anchor mismatch. It does not call
`ActiveRagdollController::Step()`, keep a live controller between samples,
change ped state, or write matrices to GTA. The captured target is only a
snapshot of whichever animation pose was sampled; it is not a finalized
neutral bind pose and should not yet be used as the ragdoll activation pose.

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
- Validate the 21 segment-centre and 20 joint-anchor map across idle, walking,
  running, turning and mirrored poses. Hand/foot endpoints and the procedural
  torso split remain approximations until verified against model proportions.
- Build final dimensions and mass distribution from verified CJ/NPC proportions.
- Implement write-back and native death/ragdoll ownership handoff behind a
  kill-switch only after read-only sampling is proven stable.

Until these gates are passed, this is a mapping/probe build, not an in-game
active ragdoll.
