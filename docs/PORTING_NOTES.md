# Porting notes: Delirium architecture to GTA SA AML

## Findings from the upstream source

Delirium's engine is split between a physics engine, character/behaviour controller, data readers, and a thin C SDK. Its key integration concept is FOLLOW mode: the host game owns physical bodies, passes all part transforms and velocities into the controller, then applies the resulting muscle drives.

The upstream SDK is not a drop-in runtime dependency for a standalone GTA SA mod. Its initialization path requires \`nm_unlock()\` to open tuning values read from a supported GTA IV executable. Even \`nm_init_character()\` checks that the values are open. Newdoll therefore uses the architecture as a design reference and implements its own controller core without bundling the SDK or GTA IV-derived data.

## Controller core in this branch

- 21 body segments.
- 20 parent-child joints.
- Each joint uses a quaternion orientation error and relative angular velocity to calculate a bounded PD torque.
- A fixed 60 Hz accumulator limits simulation to at most 8 substeps per frame.
- Joint anchor correction keeps connected body segments close.
- A basic ground plane prevents the initial solver test from falling through an infinite floor.

This is a deliberately small first solver. It does not yet implement the full Delirium behaviour library, self-collision, arbitrary world mesh collision, adaptive stepping, learned get-up, or autonomous balance/foot placement.

## GTA SA adapter requirements

1. Map the 21 controller parts to real GTA SA skeleton nodes by inspecting the ped's RenderWare/HAnim hierarchy. Do not assume GTA SA's node tags are a 1:1 match for Delirium's part order.
2. Sample the final animated pose once per ped per frame; cache node transforms and bind/rest offsets. Avoid reading an intermediate animation pose.
3. Convert GTA SA's world convention and RenderWare matrix representation into the controller's transform convention.
4. Hand animation ownership to the ragdoll without a root teleport. Preserve the ped's incoming linear and angular velocity.
5. Feed every active body segment's state to the solver before stepping, then apply solver output through a controlled skin/skeleton bridge.
6. Add the game's nearby collision geometry and moving vehicles. Exclude the ragdoll's own collision shapes from ground sampling.
7. On recovery, blend the last physical pose into a GTA SA get-up animation and hand movement/AI ownership back to the game.

## Safety gates before enabling a ped

- Validate matrix/quaternion conventions using a standing idle pose and mirrored limb checks.
- Validate all 21 segment positions and parent links.
- Confirm no duplicate skeleton updates per rendered frame.
- Confirm a killed ped's native death/ragdoll path is not being driven simultaneously by a second solver.
- Keep a configuration kill-switch and restore the original animation path on every failure.
- Do not hook or patch unverified offsets.

## Current known limitations

The core's ground collision is a simple horizontal plane. It has no GTA SA terrain/world collision integration yet. Joint constraints are approximate positional corrections, and muscle drives are rotational PD controllers rather than a complete reproduction of Euphoria. Therefore this milestone is a controller-core/build validation, not a game-ready ragdoll.
