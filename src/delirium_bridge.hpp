#pragma once

#include "skeleton_bridge.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace newdoll {

using DeliriumLogFn = void (*)(const char* message);

struct DeliriumPoseFrame {
    std::array<Quat, kMaxHAnimNodes> localRotations{};
    std::array<std::int32_t, kMaxHAnimNodes> matrixIndices{};
    std::size_t nodeCount = 0;
    std::int32_t hipsRigIndex = -1;
    Vec3 hipsPositionMetres{};
    float metresPerGameUnit = 1.0f;
};

bool InitializeDeliriumEngine(const char* amlConfigPath, DeliriumLogFn log);
void ShutdownDeliriumEngine();
bool DeliriumEngineAvailable();

bool StartDeliriumRagdoll(CPed* ped, const SkeletonPose& pose, bool followAnimation);
// Refresh the local GTA world support patch. This is a best-effort heightfield
// adapter; unavailable rays retain the last patch/safety floor and do not stop physics.
bool UpdateDeliriumRagdollWorld(CPed* ped, const SkeletonPose& pose);
bool UpdateDeliriumRagdollAnimationPose(const SkeletonPose& pose);
bool AdvanceDeliriumRagdoll(float frameDeltaSeconds, DeliriumPoseFrame& output);
bool DeliriumRagdollMatchesPose(const SkeletonPose& pose);
void StopDeliriumRagdoll();

} // namespace newdoll
