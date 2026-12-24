# Newdoll — GTA SA Android Active Ragdoll

Experimental active-ragdoll port for GTA San Andreas Android 2.10 ARM64 using Android Mod Loader (AML).

## Current build stage

This branch contains an independent active-ragdoll controller core and an experimental GTA SA HAnim write-back bridge:

- 21 controller body segments and 20 parent/child joints.
- Per-joint angular PD muscle drive with stiffness, damping, and torque cap.
- Fixed 60 Hz accumulator and bounded substeps.
- Joint-anchor positional correction, basic ground-plane contact, and opt-in segment self-collision.
- Mapping from 24 GTA SA HAnim joint origins to 21 controller segment centres, plus 20 shared joint centres and parent/child-local anchor coordinates.
- Host-tested controller binding that copies the 21 sampled transforms into controller body parts, transfers all 20 local joint anchors, captures the sampled pose as the initial muscle target, and checks that parent/child anchors reconstruct the same shared points.
- Per-body capsule axes derived from two local joint anchors on each measured segment; ground collision uses each body's own axis instead of a single hard-coded axis.
- Optional capsule/sphere self-collision between non-adjacent body segments, with closest-point tests, bounded positional separation, and linear normal/friction impulses. Directly jointed neighbours are excluded so collision does not fight the shared anchor constraint. This solver is opt-in (ControllerSettings::bodyCollision, disabled by default).
- Initial geometry profile with 16 measured capsule segments and five conservative terminal sphere proxies, plus a provisional 67.5 kg mass distribution. Collision radii/masses are starting estimates, not measured GTA asset data.
- Persistent player shadow simulation (default on): initialize one controller from the first valid player pose, retain body transforms and velocities across render callbacks, refresh only muscle target rotations from the latest animation pose, and advance the fixed-step solver using measured frame delta. Capsule/sphere self-collision stays enabled. A compact 120-frame summary reports substeps, tested pairs, contacts, anchor clamps, displacement, and finite-state status.
- HAnim matrix sampler using the pinned AML PSDK. World-space HAnim matrices are inverse-transformed into ped-local space using the ped world matrix; explicit local-space hierarchies are left unchanged.
- Experimental pose write-back: the controller's 21 simulated body segments are converted into 24 GTA SA bone transforms. Each source bone keeps its own calibrated rest-pose position and rotation offset relative to the mapped physics segment, then the reconstructed transforms are committed to HAnim after animation updates. Every transform is validated and staged before the write.
- Ragdoll ownership handoff: idle physics follows animation until CJ dies (default) or test mode is enabled. On handoff, animation muscles are disabled, gravity and ground/body collision are enabled, and the simulated pose is written into HAnim on each player pre-render callback.
- RenderWare basis conversion is explicit and host-tested: matrix columns "right", "up", and "at" represent transformed local +X, +Y (GTA SA forward), and +Z (world-up) axes. Quaternion extraction follows those columns.
- Optional player-only HAnim diagnostic after PreRenderAfterTest; disabled by default. In world-space mode it logs root-relative and nearest sampled-ancestor relative orientation matrices, complete ped-local / parent-local transforms, and parent-relative segment lengths for all 24 sampled bones. Parent topology is reconstructed from HAnim node indices and PUSH/POP flags, not optional RwFrame attachment pointers. Rows are reference right/forward/up; columns are bone right/forward/up. This remains read-only.
- To keep Newdoll.log manageable, the 24-bone orientation and transform batches are emitted every third successful diagnostic sample.
- Host-side controller and skeleton-mapping tests, plus Android ARM64 AML build.

**Important:** this is an experimental in-game ragdoll milestone, not a finished Euphoria replacement. By default the controller waits in shadow mode until CJ dies, then disables animation muscle targets, enables local-frame gravity/ground and body collision, and writes all 24 source-bone transforms back to HAnim each frame. Set `[Ragdoll] ragdoll_test_mode=1` to make CJ enter ragdoll immediately for visual testing; restore it to `0` for normal use. GTA world/vehicle collision, physically based angular contact torque, damage-triggered handoff while alive, and get-up recovery remain pending.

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

The `[Runtime]` key `persistent_physics=1` (default on) retains one player controller and advances it on every player pre-render callback. Set it to `0` to disable the physics system. In `[Ragdoll]`, `ragdoll_on_death=1` (default) transfers ownership to physics when CJ is dead; set `ragdoll_test_mode=1` to activate immediately after the first valid player pose. In ragdoll mode, animation targets are no longer refreshed and the controller writes 24 bone matrices after each animation update. Verbose skeleton diagnostics remain optional under `[Diagnostics]`.

## Custom character profile (Nabil-compatible)

On first startup, Newdoll creates `Newdoll.character.json` in the AML config directory from the Delirium default character profile. The file uses the `nm-character-1` JSON schema used by the custom-character loader in the YoucefNabil Delirium fork: 21 body parts, 20 joints, self-collision pairs, and the optional 21-part build definition.

Newdoll loads this file at initialization and uses the same validated profile to initialize the character asset and build the fitted ragdoll. You can edit the profile to tune part frames, masses, joint axes/limits, muscle stiffness, damping, strength, torque limits, and collision pairs. Keep the 21-part / 20-joint structure intact. If an existing profile is malformed or exceeds 1 MiB, Newdoll reports the error and refuses to silently overwrite it; remove or repair the file to regenerate the default.

This adapts the fork's custom-character data path without replacing the stable Android runtime ABI. It does not import GTA IV game assets or require extracted GTA IV character files.

## Install status

This milestone builds a rest-pose-calibrated HAnim ragdoll write-back path. A host regression test reconstructs all 24 source bones at the exact initial position and rotation before any physics step. First visual validation should use `ragdoll_test_mode=1` so the controller takes ownership immediately; set it back to `0` and retain `ragdoll_on_death=1` for normal use. GTA collision-world integration and get-up recovery are not included yet.


The write-back regression also uses non-identity neck, upper-arm, and calf rotations to check that the captured rest offsets preserve both bone positions and orientations at the exact handoff pose.


The ragdoll bridge maps the actual GTA SA `ePedBones` tags (including the separate head node) and rebuilds the full HAnim matrix hierarchy from parent-local transforms. Unmapped descendants such as head details, thumbs, and fingers inherit their moved parent instead of retaining stale animated matrices; terminal hand and foot pivots are mapped to their own physical proxies.
