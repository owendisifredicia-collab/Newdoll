# Porting notes: Delirium architecture to GTA SA AML

## Findings from the upstream source

Delirium's engine is split between a physics engine, character/behaviour controller, data readers, and a thin C SDK. Its key integration concept is FOLLOW mode: the host game owns physical bodies, passes all part transforms and velocities into the controller, then applies the resulting muscle drives.

The upstream SDK is not a drop-in runtime dependency for a standalone GTA SA mod. Its initialization path requires nm_unlock() to open tuning values read from a supported GTA IV executable. Even nm_init_character() checks that the values are open. Newdoll therefore uses the architecture as a design reference and implements its own controller core without bundling the SDK or GTA IV-derived data.

## Controller core in this branch

- 21 body segments.
- 20 parent-child joints.
- Each joint uses a quaternion orientation error and relative angular velocity to calculate a bounded PD torque.
- A fixed 60 Hz accumulator limits simulation to at most 8 substeps per frame.
- Joint anchor correction keeps connected body segments close.
- A basic ground plane prevents the initial solver test from falling through an infinite floor.

This is a deliberately small first solver. It does not yet implement the full Delirium behaviour library, self-collision, arbitrary world mesh collision, adaptive stepping, learned get-up, or autonomous balance/foot placement.

## GTA SA skeleton bridge progress

The branch now defines a 19-tag GTA SA HAnim source map and maps it to the 21 controller parts. Spine2 and Chest are virtual centres derived from pairs of neighbouring GTA SA bone transforms. The Android-only sampler finds the skin hierarchy on the ped clump, resolves each bone tag through RpHAnimIDGetIndex(), and reads the HAnim matrix array without modifying it.

The sampled matrices remain in ped object space. The basis-vector to quaternion convention is not yet validated on a live game ped, and the sampler is intentionally not hooked into the game loop. The new mapper has host-side synthetic-pose tests; the PSDK-dependent sampler is compile-checked by the Android NDK job.

## Remaining adapter requirements

1. Validate HAnim matrix handedness and quaternion convention against a live standing and mirrored limb pose.
2. Confirm the selected skin atomic/hierarchy exists across CJ and NPC models and remains stable for different skins.
3. Choose a verified post-animation/pre-render callback and sample once per ped per frame.
4. Convert object-space transforms and velocities into the controller's world-space convention.
5. Derive segment dimensions, masses, joint anchors, and bind offsets from real ped proportions.
6. Add GTA world, static collision, and moving-vehicle geometry.
7. Implement skeleton write-back with strict ownership of animation/HAnim matrices.
8. Add damage reactions and handoff to native get-up animations, with reliable restoration on failure.

## Safety gates before enabling a ped

- Validate all 19 required HAnim tags and all 21 derived controller transforms.
- Confirm there are no duplicate skeleton updates per rendered frame.
- Confirm a killed ped's native death/ragdoll path is not being driven simultaneously by a second solver.
- Keep a configuration kill-switch and restore the original animation path on every failure.
- Do not hook or patch unverified offsets.

## Current known limitations

The core's ground collision is a simple horizontal plane. It has no GTA SA terrain/world collision integration yet. Joint constraints are approximate positional corrections, and muscle drives are rotational PD controllers rather than a complete reproduction of Euphoria. This milestone is a source-map/read-only-probe validation, not a game-ready ragdoll.
