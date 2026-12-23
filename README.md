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
- Persistent player shadow simulation (default on): initialize one controller from the first valid player pose, retain body transforms and velocities across render callbacks, refresh only muscle target rotations from the latest animation pose, and advance the fixed-step solver using measured frame delta. Capsule/sphere self-collision stays enabled. A compact 120-frame summary reports substeps, tested pairs, contacts, anchor clamps, displacement, and finite-state status.
- Read-only HAnim matrix sampler using the pinned AML PSDK. World-space HAnim matrices are inverse-transformed into ped-local space using the ped world matrix; explicit local-space hierarchies are left unchanged.
- RenderWare basis conversion is explicit and host-tested: matrix columns "right", "up", and "at" represent transformed local +X, +Y (GTA SA forward), and +Z (world-up) axes. Quaternion extraction follows those columns.
- Optional player-only HAnim diagnostic after PreRenderAfterTest; disabled by default. In world-space mode it logs root-relative and nearest sampled-ancestor relative orientation matrices, complete ped-local / parent-local transforms, and parent-relative segment lengths for all 19 sampled bones. Parent topology is reconstructed from HAnim node indices and PUSH/POP flags, not optional RwFrame attachment pointers. Rows are reference right/forward/up; columns are bone right/forward/up. This remains read-only.
- To keep Newdoll.log manageable, the 19-bone orientation and transform batches are emitted every third successful diagnostic sample.
- Host-side controller and skeleton-mapping tests, plus Android ARM64 AML build.

**Important:** this is not yet a playable in-game ragdoll. The player now owns a persistent *shadow* controller, but it runs in ped-local coordinates with gravity and ground collision disabled. It follows sampled animation through joint muscle targets and runs self-collision continuously; its simulated transforms are not written to HAnim matrices, so CJ's visible pose is unchanged. Angular contact torque, world-space conversion, GTA world/vehicle collision, damage-triggered ownership handoff, safe skeleton write-back, and get-up recovery remain pending.

## Target

- GTA SA Android 2.10, ARM64
- AML plugin ABI: `arm64-v8a`
- Android NDK / C++17
- Integration branch: `port/persistent-player-physics` (shadow simulation; no visible skeleton write-back yet)

## Architecture reference

The controller is an independent implementation inspired by the documented Delirium/Euphoria architecture. It does not link the upstream Delirium SDK or include GTA IV executables, game assets, or extracted GTA IV tuning data. Upstream reference: https://github.com/PVCPC/delirium-physics

The source-bone tag map and segment-centre / joint-anchor derivation are documented in `docs/GTASA_SKELETON_BRIDGE.md`. Bone tags are resolved through HAnim node lookup and are not used as matrix-array indices directly.

## Build

GitHub Actions runs host-side controller/mapping tests and builds `libs/arm64-v8a/libNewdoll.so` with the Android NDK. The workflow uploads the library as the `Newdoll-AML-ARM64` artifact.

## Diagnostic config

The `[Runtime]` key `persistent_physics=1` (default on) retains one player controller and advances it on every player pre-render callback. Set it to `0` to disable the shadow solver. The simulation uses the current sampled animation as muscle targets but keeps its own body transforms and velocities. `[Diagnostics]` `probe_player_skeleton=1` enables verbose skeleton logs every 120 callbacks; `log_bone_orientations=1` logs bone orientation matrices, `log_joint_anchors=1` logs the 20 shared anchors, and `log_controller_binding=1` logs initial binding. Runtime summaries are emitted every 120 successful physics frames. No game matrices are written.

## Install status

This milestone validates the controller core, source mapping, PSDK integration, RenderWare basis/quaternion conversion, controller pose/anchor binding, animation-target refresh, and a persistent player shadow simulation. Review runtime summaries while standing, walking, running, turning, and using mirrored limb poses. Do not install it expecting visible ragdoll behaviour yet: world-space gravity, ped ownership handoff, and safe HAnim write-back are deliberately not active.
