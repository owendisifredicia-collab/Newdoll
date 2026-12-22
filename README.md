# Newdoll — GTA SA Android Active Ragdoll

Experimental active-ragdoll port for GTA San Andreas Android 2.10 ARM64 using Android Mod Loader (AML).

## Current build stage

This branch contains an independent active-ragdoll controller core and a read-only GTA SA skeleton bridge:

- 21 controller body segments and 20 parent/child joints.
- Per-joint angular PD muscle drive with stiffness, damping, and torque cap.
- Fixed 60 Hz accumulator and bounded substeps.
- Joint-anchor positional correction, basic ground-plane contact, and opt-in segment self-collision.
- Mapping from 19 GTA SA HAnim joint origins to 21 controller segment centres, plus 20 shared joint centres and parent/child-local anchor coordinates.
- Host-tested controller binding that copies the 21 sampled transforms into controller body parts, transfers all 20 local joint anchors, captures the sampled pose as the initial muscle target, and checks that parent/child anchors reconstruct the same shared points.
- Per-body capsule axes derived from two local joint anchors on each measured segment; ground collision uses each body's own axis instead of a single hard-coded axis.
- Optional capsule/sphere self-collision between non-adjacent body segments, with closest-point tests, bounded positional separation, and linear normal/friction impulses. Directly jointed neighbours are excluded so collision does not fight the shared anchor constraint. This solver is opt-in (ControllerSettings::bodyCollision, disabled by default).
- Initial geometry profile with 16 measured capsule segments and five conservative terminal sphere proxies, plus a provisional 67.5 kg mass distribution. Collision radii/masses are starting estimates, not measured GTA asset data.
- Optional runtime binding diagnostic (every third successful skeleton sample) to validate the live pose-to-controller conversion without stepping physics or writing to GTA matrices.
- Read-only HAnim matrix sampler using the pinned AML PSDK. World-space HAnim matrices are inverse-transformed into ped-local space using the ped world matrix; explicit local-space hierarchies are left unchanged.
- RenderWare basis conversion is explicit and host-tested: matrix columns "right", "up", and "at" represent transformed local +X, +Y (GTA SA forward), and +Z (world-up) axes. Quaternion extraction follows those columns.
- Optional player-only HAnim diagnostic after PreRenderAfterTest; disabled by default. In world-space mode it logs root-relative and nearest sampled-ancestor relative orientation matrices, complete ped-local / parent-local transforms, and parent-relative segment lengths for all 19 sampled bones. Parent topology is reconstructed from HAnim node indices and PUSH/POP flags, not optional RwFrame attachment pointers. Rows are reference right/forward/up; columns are bone right/forward/up. This remains read-only.
- To keep Newdoll.log manageable, the 19-bone orientation and transform batches are emitted every third successful diagnostic sample.
- Host-side controller and skeleton-mapping tests, plus Android ARM64 AML build.

**Important:** this is not yet a playable in-game ragdoll. The diagnostic hook reads player bone matrices, builds a temporary controller calibration snapshot, and reports per-bone relative orientations, ped-local transforms, nearest-sampled-parent local transforms, segment lengths, HAnim parent IDs, and all 20 joint centres with parent/child-local anchors. The calibration snapshot does not advance physics and is not retained as a live per-ped simulation. The optional body-contact solver is tested only in the standalone controller core; it has no angular contact torque and remains disabled by default. Per-ped physics ownership, GTA world/vehicle collision, skeleton write-back, damage reactions, and safe get-up handoff remain pending. The plugin does not modify peds in this build.

## Target

- GTA SA Android 2.10, ARM64
- AML plugin ABI: `arm64-v8a`
- Android NDK / C++17
- Primary branch: `port/active-ragdoll-core`

## Architecture reference

The controller is an independent implementation inspired by the documented Delirium/Euphoria architecture. It does not link the upstream Delirium SDK or include GTA IV executables, game assets, or extracted GTA IV tuning data. Upstream reference: https://github.com/PVCPC/delirium-physics

The source-bone tag map and segment-centre / joint-anchor derivation are documented in `docs/GTASA_SKELETON_BRIDGE.md`. Bone tags are resolved through HAnim node lookup and are not used as matrix-array indices directly.

## Build

GitHub Actions runs host-side controller/mapping tests and builds `libs/arm64-v8a/libNewdoll.so` with the Android NDK. The workflow uploads the library as the `Newdoll-AML-ARM64` artifact.

## Diagnostic config

In the generated Newdoll config, set `[Diagnostics]` `probe_player_skeleton=1` to sample the player skeleton read-only. It logs one sample every 120 player pre-render callbacks. `log_bone_orientations=1` logs the per-bone root-relative and nearest sampled-parent-relative matrices; `log_joint_anchors=1` logs the 20 shared anchors; and `log_controller_binding=1` checks the pose-to-controller binding every third successful sample. All diagnostics are read-only with respect to the game and do not call the physics step.

## Install status

This milestone validates the controller core, source mapping, PSDK integration, RenderWare basis/quaternion conversion, controller pose/anchor binding, ABI, and packaging. The per-bone diagnostics and live controller-binding residuals still require in-game review while idle, walking, running, turning, and mirrored poses. Do not install it expecting visible ragdoll behaviour. The plugin does not call the controller physics step, retain a live per-ped simulation, or write matrices back to the game.
