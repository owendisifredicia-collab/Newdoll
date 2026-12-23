#pragma once

#include "active_ragdoll.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

struct CPed;

namespace newdoll {

constexpr std::size_t kGtaSaBoneCount = 19;

enum HAnimNodeMatrixFlag : std::int32_t {
    HANIM_POP_PARENT_MATRIX = 0x01,
    HANIM_PUSH_PARENT_MATRIX = 0x02
};

// GTA SA HAnim bone tags (eBoneTag), not PedNode array indices.
enum GtaSaBoneTag : std::int32_t {
    BONE_PELVIS = 1,
    BONE_SPINE = 2,
    BONE_SPINE1 = 3,
    BONE_NECK = 4,
    BONE_HEAD = 5,
    BONE_R_CLAVICLE = 21,
    BONE_R_UPPER_ARM = 22,
    BONE_R_FORE_ARM = 23,
    BONE_R_HAND = 24,
    BONE_L_CLAVICLE = 31,
    BONE_L_UPPER_ARM = 32,
    BONE_L_FORE_ARM = 33,
    BONE_L_HAND = 34,
    BONE_L_THIGH = 41,
    BONE_L_CALF = 42,
    BONE_L_FOOT = 43,
    BONE_R_THIGH = 51,
    BONE_R_CALF = 52,
    BONE_R_FOOT = 53
};

constexpr std::array<std::int32_t, kGtaSaBoneCount> kGtaSaBoneTags = {
    BONE_PELVIS, BONE_SPINE, BONE_SPINE1, BONE_NECK, BONE_HEAD,
    BONE_R_CLAVICLE, BONE_R_UPPER_ARM, BONE_R_FORE_ARM, BONE_R_HAND,
    BONE_L_CLAVICLE, BONE_L_UPPER_ARM, BONE_L_FORE_ARM, BONE_L_HAND,
    BONE_L_THIGH, BONE_L_CALF, BONE_L_FOOT,
    BONE_R_THIGH, BONE_R_CALF, BONE_R_FOOT
};

struct SkeletonJointAnchor {
    // Shared joint centre in ped-local coordinates.
    Vec3 position{};
    // The same centre expressed in the connected parts' local frames.
    Vec3 parentLocal{};
    Vec3 childLocal{};
    bool valid = false;
};

struct SkeletonPose {
    std::array<Transform, kPartCount> parts{};
    std::array<SkeletonJointAnchor, kJointCount> jointAnchors{};
    // Original ped-local HAnim transforms, kept apart from the reduced
    // 21-part physics skeleton.
    std::array<Transform, kGtaSaBoneCount> sourceBones{};
    bool valid = false;
};

struct GtaSaRagdollPoseCalibration {
    // Per-bone rest transform relative to its mapped physics segment.
    std::array<Transform, kGtaSaBoneCount> boneLocalOffsets{};
    bool valid = false;
};

struct SkeletonControllerBindingDiagnostics {
    std::size_t boundPartCount = 0;
    std::size_t boundJointCount = 0;
    std::size_t measuredCapsuleAxisCount = 0;
    std::size_t terminalSphereProxyCount = 0;
    float totalMassKg = 0.0f;
    float minMeasuredSpan = 0.0f;
    float maxMeasuredSpan = 0.0f;
    float maxAnchorMismatch = 0.0f;
};

// Copies one sampled pose into the standalone controller and transfers all
// 20 shared anchors into part-local joint coordinates. This only initializes
// controller data; it does not advance physics or write to the GTA skeleton.
bool InitializeControllerFromSkeletonPose(
    ActiveRagdollController& controller,
    const SkeletonPose& pose,
    SkeletonControllerBindingDiagnostics* diagnostics = nullptr);

// Update the animation-driven position and relative-rotation targets.
// Simulated body transforms, velocities, masses, collision geometry, and joint
// anchors remain owned by the persistent physics controller.
bool UpdateControllerMuscleTargetsFromSkeletonPose(
    ActiveRagdollController& controller,
    const SkeletonPose& pose,
    float deltaSeconds = kFixedStep);

// Capture each source bone's rest offset relative to its mapped physics segment.
bool CalibrateGtaSaRagdollPose(
    const SkeletonPose& pose,
    const ActiveRagdollController& controller,
    GtaSaRagdollPoseCalibration& calibration);

// Reconstruct all source bone transforms from the current physics pose and
// the per-bone offsets captured from the original animation skeleton.
bool BuildGtaSaRagdollPose(
    const ActiveRagdollController& controller,
    const GtaSaRagdollPoseCalibration& calibration,
    std::array<Transform, kGtaSaBoneCount>& output);


// Input order is exactly kGtaSaBoneTags. Source transforms are local to the
// ped's RenderWare object; this function does not apply the ped world matrix.
bool BuildSkeletonPose(
    const std::array<Transform, kGtaSaBoneCount>& source,
    SkeletonPose& output);

// Convert RenderWare's right/up/at basis vectors (matrix columns) into a
// normalized quaternion. In GTA SA, CMatrix::GetForward() is its "up" member.
bool QuaternionFromBasis(
    const Vec3& right,
    const Vec3& up,
    const Vec3& at,
    Quat& rotation);

// Build R_reference^T * R_target. Each axis array is ordered right,
// forward, world-up; the output is row-major in the reference basis.
bool RelativeBasis(
    const std::array<Vec3, 3>& referenceAxes,
    const std::array<Vec3, 3>& targetAxes,
    std::array<float, 9>& relativeBasis);

// Reconstruct HAnim topology from RpHAnimNodeInfo traversal flags.
// nodeIndices[i] is the matrix-array index represented by node i.
bool BuildHAnimParentMap(
    const std::int32_t* nodeIndices,
    const std::int32_t* nodeFlags,
    std::size_t nodeCount,
    std::int32_t* parentByMatrixIndex,
    std::size_t matrixCount);

// Convert a world-space bone transform into the local space of its parent.
// Both transforms must contain finite positions and normalized rotations.
bool WorldToLocalTransform(
    const Transform& world,
    const Transform& parentWorld,
    Transform& local);

enum class SkeletonProbeFailure : std::uint8_t {
    None = 0,
    NullPed,
    MissingClump,
    MissingSkinHierarchy,
    InvalidHierarchy,
    MissingMatrixArray,
    MissingNodeInfo,
    InvalidHierarchyTopology,
    MissingPedMatrix,
    InvalidPedMatrix,
    MissingBoneTag,
    BoneIndexOutOfRange,
    NonFiniteMatrix,
    InvalidBasisLength,
    NonOrthogonalBasis,
    InvalidHandedness,
    PositionOutOfRange,
    QuaternionConversion,
    InvalidQuaternion,
    SkeletonBridgeRejected
};

struct SkeletonBoneOrientationDiagnostics {
    std::int32_t boneTag = -1;
    // Nearest ancestor represented in the 19-bone sample set.
    std::int32_t parentBoneTag = -1;
    // Immediate parent node from the full HAnim topology, if any.
    std::int32_t hanimParentNodeTag = -1;
    bool hasRootRelativeBasis = false;
    bool hasParentRelativeBasis = false;
    std::array<float, 9> rootRelativeBasis{};
    std::array<float, 9> parentRelativeBasis{};
    // Full transforms are expressed in ped-local and nearest-sampled-parent
    // spaces respectively. These are read-only calibration data.
    bool hasPedLocalTransform = false;
    Vec3 pedLocalPosition{};
    Quat pedLocalRotation{};
    bool hasParentLocalTransform = false;
    Vec3 parentLocalPosition{};
    Quat parentLocalRotation{};
    float parentSegmentLength = 0.0f;
};

struct SkeletonProbeDiagnostics {
    SkeletonProbeFailure failure = SkeletonProbeFailure::None;
    std::int32_t failedBoneTag = -1;
    std::int32_t nodeIndex = -1;
    std::int32_t resolvedNodeTag = -1;
    std::int32_t hierarchyNodeCount = 0;
    std::uint32_t hierarchyFlags = 0;
    bool worldToLocalApplied = false;
    bool hasPelvisBasisAlignment = false;
    // Row-major relative matrix: rows are ped right/forward/up; columns are
    // pelvis right/forward/up. Identity means both bases coincide.
    std::array<float, 9> pelvisRelativeBasis{};
    bool hasBoneOrientationDiagnostics = false;
    std::array<SkeletonBoneOrientationDiagnostics, kGtaSaBoneCount> boneOrientations{};
    std::size_t validBoneCount = 0;
    Vec3 failedMatrixPosition{};
    Vec3 pedWorldPosition{};
};

const char* SkeletonProbeFailureName(SkeletonProbeFailure failure);
const char* GtaSaBoneName(std::int32_t boneTag);

// Read-only sampler. It does not update animation or write RenderWare matrices.
// Diagnostics report the first failure while still checking all 19 source tags.
// This function is compiled only for the Android AML target.
bool CaptureGtaSaSkeletonPose(
    CPed* ped,
    SkeletonPose& output,
    SkeletonProbeDiagnostics* diagnostics = nullptr);

// Writes the simulated 21-part controller pose back into the 19 GTA SA HAnim
// node matrices after animation has updated them for the current render frame.
bool WriteGtaSaRagdollPose(
    CPed* ped,
    const ActiveRagdollController& controller,
    const GtaSaRagdollPoseCalibration& calibration);

} // namespace newdoll
