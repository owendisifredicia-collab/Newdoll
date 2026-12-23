#pragma once

#include "active_ragdoll.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

struct CPed;

namespace newdoll {

constexpr std::size_t kGtaSaBoneCount = 24;
constexpr std::size_t kMaxHAnimNodes = 128;

enum HAnimNodeMatrixFlag : std::int32_t {
    HANIM_POP_PARENT_MATRIX = 0x01,
    HANIM_PUSH_PARENT_MATRIX = 0x02
};

// GTA SA ePedBones tags, not PedNode array indices.
enum GtaSaBoneTag : std::int32_t {
    BONE_PELVIS1 = 1,
    BONE_PELVIS = 2,
    BONE_SPINE1 = 3,
    BONE_UPPERTORSO = 4,
    BONE_NECK = 5,
    BONE_HEAD = 8,
    BONE_RIGHTUPPERTORSO = 21,
    BONE_RIGHTSHOULDER = 22,
    BONE_RIGHTELBOW = 23,
    BONE_RIGHTWRIST = 24,
    BONE_RIGHTHAND = 25,
    BONE_LEFTUPPERTORSO = 31,
    BONE_LEFTSHOULDER = 32,
    BONE_LEFTELBOW = 33,
    BONE_LEFTWRIST = 34,
    BONE_LEFTHAND = 35,
    BONE_LEFTHIP = 41,
    BONE_LEFTKNEE = 42,
    BONE_LEFTANKLE = 43,
    BONE_LEFTFOOT = 44,
    BONE_RIGHTHIP = 51,
    BONE_RIGHTKNEE = 52,
    BONE_RIGHTANKLE = 53,
    BONE_RIGHTFOOT = 54
};

constexpr std::array<std::int32_t, kGtaSaBoneCount> kGtaSaBoneTags = {
    BONE_PELVIS1, BONE_PELVIS, BONE_SPINE1, BONE_UPPERTORSO, BONE_NECK,
    BONE_HEAD,
    BONE_RIGHTUPPERTORSO, BONE_RIGHTSHOULDER, BONE_RIGHTELBOW,
    BONE_RIGHTWRIST, BONE_RIGHTHAND,
    BONE_LEFTUPPERTORSO, BONE_LEFTSHOULDER, BONE_LEFTELBOW,
    BONE_LEFTWRIST, BONE_LEFTHAND,
    BONE_LEFTHIP, BONE_LEFTKNEE, BONE_LEFTANKLE, BONE_LEFTFOOT,
    BONE_RIGHTHIP, BONE_RIGHTKNEE, BONE_RIGHTANKLE, BONE_RIGHTFOOT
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
    // Current-frame local transforms for every HAnim matrix node. The parent
    // links are indexed by RpHAnimHierarchy matrix-array index.
    std::array<Transform, kMaxHAnimNodes> hanimLocalTransforms{};
    // Neutral bind pose reconstructed from RenderWare RpSkin inverse bind
    // matrices. Helper nodes without skin entries inherit their sampled local
    // offset from the nearest bound parent, matching the upstream Unity adapter.
    std::array<Transform, kMaxHAnimNodes> hanimBindLocalTransforms{};
    std::array<Transform, kGtaSaBoneCount> sourceBindBones{};
    std::array<std::int32_t, kMaxHAnimNodes> hanimParentIndices{};
    std::array<std::int32_t, kMaxHAnimNodes> hanimNodeTags{};
    std::size_t hanimNodeCount = 0;
    std::size_t hanimBindBoneCount = 0;
    bool hanimBindPoseValid = false;
    bool hanimMatricesWorldSpace = true;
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

// Applies mapped ragdoll transforms to the full HAnim hierarchy while
// preserving each unmapped node's current parent-local transform.
bool BuildHAnimHierarchyPose(
    const SkeletonPose& sourcePose,
    const std::array<Transform, kGtaSaBoneCount>& boneTargets,
    std::array<Transform, kMaxHAnimNodes>& output);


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
    // Nearest ancestor represented in the 24-bone sample set.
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
    bool bindPoseValid = false;
    std::size_t bindPoseDirectNodeCount = 0;
    std::size_t bindPoseSkinAtomicCount = 0;
    std::size_t bindPoseConflictCount = 0;
    std::size_t bindPoseSkinBoneCount = 0;
    std::size_t bindPosePaletteMatchCount = 0;
    std::size_t bindPoseUnmatchedPaletteCount = 0;
    std::size_t bindPoseInverseFailureCount = 0;
    std::size_t bindPoseMatrixRejectCount = 0;
    std::size_t validBoneCount = 0;
    Vec3 failedMatrixPosition{};
    Vec3 pedWorldPosition{};
};

const char* SkeletonProbeFailureName(SkeletonProbeFailure failure);
const char* GtaSaBoneName(std::int32_t boneTag);

// Read-only sampler. It does not update animation or write RenderWare matrices.
// Diagnostics report the first failure while still checking all 24 source tags.
// This function is compiled only for the Android AML target.
bool CaptureGtaSaSkeletonPose(
    CPed* ped,
    SkeletonPose& output,
    SkeletonProbeDiagnostics* diagnostics = nullptr);

bool WriteGtaSaDeliriumPose(
    CPed* ped,
    const SkeletonPose& currentPose,
    const std::int32_t* rigMatrixIndices,
    std::size_t rigNodeCount,
    const Quat* localRotations,
    std::int32_t hipsRigIndex,
    const Vec3& hipsPositionMetres,
    float metresPerGameUnit);

// Writes the simulated 21-part controller pose back into the 24 GTA SA HAnim
// node matrices after animation has updated them for the current render frame.
bool WriteGtaSaRagdollPose(
    CPed* ped,
    const SkeletonPose& currentPose,
    const ActiveRagdollController& controller,
    const GtaSaRagdollPoseCalibration& calibration);

} // namespace newdoll
