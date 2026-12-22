# Newdoll — GTA SA Android Active Ragdoll

Experimental active-ragdoll port for GTA San Andreas Android 2.10 ARM64 using Android Mod Loader (AML).

## Current build stage

This branch contains an independent active-ragdoll controller core and a read-only GTA SA skeleton bridge:

- 21 controller body segments and 20 parent/child joints.
- Per-joint angular PD muscle drive with stiffness, damping, and torque cap.
- Fixed 60 Hz accumulator and bounded substeps.
- Joint-anchor positional correction and basic ground-plane contact.
- Mapping from 19 GTA SA HAnim joint origins to 21 controller segment centres, plus 20 shared joint centres and parent/child-local anchor coordinates.
- Read-only HAnim matrix sampler using the pinned AML PSDK. World-space HAnim matrices are inverse-transformed into ped-local space using the ped world matrix; explicit local-space hierarchies are left unchanged.
- RenderWare basis conversion is explicit and host-tested: matrix columns "right", "up", and "at" represent transformed local +X, +Y (GTA SA forward), and +Z (world-up) axes. Quaternion extraction follows those columns.
- Optional player-only HAnim diagnostic after PreRenderAfterTest; disabled by default. In world-space mode it logs root-relative and nearest sampled-ancestor relative orientation matrices, complete ped-local / parent-local transforms, and parent-relative segment lengths for all 19 sampled bones. Parent topology is reconstructed from HAnim node indices and PUSH/POP flags, not optional RwFrame attachment pointers. Rows are reference right/forward/up; columns are bone right/forward/up. This remains read-only.
- To keep Newdoll.log manageable, the 19-bone orientation and transform batches are emitted every third successful diagnostic sample.
- Host-side controller and skeleton-mapping tests, plus Android ARM64 AML build.

**Important:** this is not yet a playable in-game ragdoll. The diagnostic hook only reads player bone matrices and reports per-bone relative orientations, ped-local transforms, nearest-sampled-parent local transforms, segment lengths, HAnim parent IDs, and all 20 joint centres with parent/child-local anchors. Per-ped physics ownership, GTA world/vehicle collision, skeleton write-back, damage reactions, and safe get-up handoff remain pending. The plugin does not modify peds in this build.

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

In the generated Newdoll config, set `[Diagnostics]` `probe_player_skeleton=1` to sample the player skeleton read-only. It logs one sample every 120 player pre-render callbacks. `log_bone_orientations=1` logs the per-bone root-relative and nearest sampled-parent-relative matrices (default on when the probe is enabled). Leave the probe disabled for normal use until you want to inspect the HAnim bridge.

## Install status

This milestone validates the controller core, source mapping, PSDK integration, RenderWare basis/quaternion conversion, ABI, and packaging. The new per-bone root-relative and discovered-parent-relative matrices still require in-game review while idle, walking, running, and turning. Do not install it expecting visible ragdoll behaviour. No physics simulation is connected to a ped and no skeleton write-back is active.
