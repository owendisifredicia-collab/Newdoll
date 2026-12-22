# Newdoll — GTA SA Android Active Ragdoll

Experimental active-ragdoll port for GTA San Andreas Android 2.10 ARM64 using Android Mod Loader (AML).

## Current build stage

This branch contains the initial independent active-ragdoll controller core:

- 21 articulated body segments and 20 parent/child joints.
- Per-joint angular PD muscle drive (stiffness, damping, torque cap).
- Fixed 60 Hz accumulator and bounded substeps.
- Joint-anchor positional correction.
- Basic ground-plane contact.
- Native core self-test and Android ARM64 AML build workflow.

**Important:** this is not yet a playable in-game ragdoll. The GTA SA RenderWare skeleton bridge, per-ped physics ownership, environment collision bridge, damage reactions, and safe get-up handoff are still pending. The plugin deliberately does not alter any ped until those pieces are implemented and tested.

## Target

- GTA SA Android 2.10, ARM64
- AML plugin ABI: `arm64-v8a`
- Android NDK / C++17
- Primary branch: `port/active-ragdoll-core`

## Architecture reference

The controller is an independent implementation inspired by the documented Delirium/Euphoria architecture. It does not link the upstream Delirium SDK or include GTA IV executables, game assets, or extracted GTA IV tuning data. Upstream reference: https://github.com/PVCPC/delirium-physics

Part order follows the 21-part articulated layout documented by Delirium, but the actual GTA SA bone/tag map must be validated against GTA SA ped skeletons before activation.

## Build

GitHub Actions runs a host-side controller test and builds `libs/arm64-v8a/libNewdoll.so` with the Android NDK. The workflow uploads the library as the `Newdoll-AML-ARM64` artifact.

## Install status

Do not install this core-only build expecting visible ragdoll behaviour. It is a loader/controller-core milestone used to validate the ABI, controller math, and packaging. The game adapter will be enabled only after transform mapping and collision handoff are verified.
