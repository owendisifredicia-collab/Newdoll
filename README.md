# Newdoll — GTA SA Android Active Ragdoll

Experimental active-ragdoll port for GTA San Andreas Android 2.10 ARM64 using Android Mod Loader (AML).

## Current build stage

This branch contains an independent active-ragdoll controller core and a first read-only GTA SA skeleton bridge:

- 21 controller body segments and 20 parent/child joints.
- Per-joint angular PD muscle drive with stiffness, damping, and torque cap.
- Fixed 60 Hz accumulator and bounded substeps.
- Joint-anchor positional correction and basic ground-plane contact.
- Mapping from 19 GTA SA HAnim bone tags to 21 controller segments (two segment centres are derived).
- Read-only HAnim matrix sampler using the pinned AML PSDK.
- Host-side controller and skeleton-mapping tests, plus Android ARM64 AML build.

**Important:** this is not yet a playable in-game ragdoll. The sampler is compiled but not attached to a ped/render hook. World-space conversion, per-ped physics ownership, GTA world/vehicle collision, skeleton write-back, damage reactions, and safe get-up handoff remain pending. The plugin does not modify peds in this build.

## Target

- GTA SA Android 2.10, ARM64
- AML plugin ABI: `arm64-v8a`
- Android NDK / C++17
- Primary branch: `port/active-ragdoll-core`

## Architecture reference

The controller is an independent implementation inspired by the documented Delirium/Euphoria architecture. It does not link the upstream Delirium SDK or include GTA IV executables, game assets, or extracted GTA IV tuning data. Upstream reference: https://github.com/PVCPC/delirium-physics

The source-bone tag map is documented in `docs/GTASA_SKELETON_BRIDGE.md`. Bone tags are resolved through HAnim node lookup and are not used as matrix-array indices directly.

## Build

GitHub Actions runs host-side controller/mapping tests and builds `libs/arm64-v8a/libNewdoll.so` with the Android NDK. The workflow uploads the library as the `Newdoll-AML-ARM64` artifact.

## Install status

This milestone validates the controller core, source mapping, PSDK integration, ABI, and packaging. Do not install it expecting visible ragdoll behaviour. No game hook or ped write-back is enabled yet.
