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
bool UpdateDeliriumRagdollAnimationPose(const SkeletonPose& pose);
bool AdvanceDeliriumRagdoll(float frameDeltaSeconds, DeliriumPoseFrame& output);
bool DeliriumRagdollMatchesPose(const SkeletonPose& pose);
void StopDeliriumRagdoll();

} // namespace newdoll
