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
- Runtime body-collision probe: on each successful player skeleton sample, initialize a temporary controller from the live HAnim pose, enable capsule/sphere self-collision, execute one fixed 60 Hz physics step, and log tested body pairs, contacts, maximum part displacement, and finite-state status. No controller state is retained and no GTA matrices are written.
- Read-only HAnim matrix sampler using the pinned AML PSDK. World-space HAnim matrices are inverse-transformed into ped-local space using the ped world matrix; explicit local-space hierarchies are left unchanged.
- RenderWare basis conversion is explicit and host-tested: matrix columns "right", "up", and "at" represent transformed local +X, +Y (GTA SA forward), and +Z (world-up) axes. Quaternion extraction follows those columns.
- Optional player-only HAnim diagnostic after PreRenderAfterTest; disabled by default. In world-space mode it logs root-relative and nearest sampled-ancestor relative orientation matrices, complete ped-local / parent-local transforms, and parent-relative segment lengths for all 19 sampled bones. Parent topology is reconstructed from HAnim node indices and PUSH/POP flags, not optional RwFrame attachment pointers. Rows are reference right/forward/up; columns are bone right/forward/up. This remains read-only.
- To keep Newdoll.log manageable, the 19-bone orientation and transform batches are emitted every third successful diagnostic sample.
- Host-side controller and skeleton-mapping tests, plus Android ARM64 AML build.

**Important:** this is not yet a playable in-game ragdoll. The diagnostic hook reads player bone matrices and builds a temporary controller snapshot. The body-collision diagnostic enables capsule/sphere self-collision and calls one fixed physics step on that snapshot for each successful player skeleton sample; it reports contact counts and positional correction but discards the controller immediately afterward. This validates the solver against live sampled geometry only; it does not create continuous ragdoll motion or alter the visible ped. There is no angular contact torque. Per-ped physics ownership, GTA world/vehicle collision, skeleton write-back, damage reactions, and safe get-up handoff remain pending.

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

In the generated Newdoll config, set `[Diagnostics]` `probe_player_skeleton=1` to sample the player skeleton. It samples every 120 player pre-render callbacks. `probe_body_collision=1` (default on) runs the capsule/sphere self-collision solver for one 60 Hz step on each sampled pose and logs `testedPairs`, `contacts`, and `maxPartShift`; set it to `0` to disable the solver probe. `log_bone_orientations=1` logs per-bone orientation matrices; `log_joint_anchors=1` logs the 20 shared anchors; and `log_controller_binding=1` logs pose-to-controller binding every third successful sample. The temporary physics state is discarded and never written to the game ped.

## Install status

This milestone validates the controller core, source mapping, PSDK integration, RenderWare basis/quaternion conversion, controller pose/anchor binding, an in-game one-step self-collision diagnostic, ABI, and packaging. The per-bone diagnostics, contact counts, and positional corrections still require in-game review while idle, walking, running, turning, and mirrored poses. Do not install it expecting visible ragdoll behaviour. The plugin runs a temporary controller physics step for diagnostics but does not retain a live per-ped simulation or write matrices back to the game.
