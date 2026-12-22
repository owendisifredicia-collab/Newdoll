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
The returned pose is in ped object space. It is deliberately not converted to
world space yet; the GTA entity matrix and the exact RenderWare basis convention
must be checked against a live idle ped before the solver can consume it.

The sampler is read-only. It does not call UpdateRpHAnim, call
GetBonePosition(updateSkinBones=true), edit HAnim matrices, touch the ped's
animation flags, or attach to a render hook. This avoids accidentally forcing
an animation update or competing with the game's native pose generation.

## Gates still required

- Runtime-check matrix handedness and basis/quaternion convention on a live
  GTA SA 2.10 ARM64 ped.
- Confirm the chosen skin atomic/hierarchy is stable across skin/clothing models.
- Capture at a verified post-animation/pre-render point exactly once per frame.
- Convert object-space pose and velocity to a consistent world-space solver basis.
- Build segment offsets/anchors from actual CJ/NPC proportions.
- Implement write-back and native death/ragdoll ownership handoff behind a
  kill-switch only after read-only sampling is proven stable.

Until these gates are passed, this is a mapping/probe build, not an in-game
active ragdoll.
