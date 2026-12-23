#include "skeleton_bridge.hpp"

#include <aml-psdk/game_sa/entity/Ped.h>
#include <aml-psdk/renderware/RpAtomic.h>
#include <aml-psdk/renderware/RpClump.h>
#include <aml-psdk/renderware/RpHAnim.h>
#include <aml-psdk/renderware/RpSkin.h>
#include <aml-psdk/renderware/RwMatrix.h>

#include <cmath>
#include <vector>

namespace newdoll {
namespace {

struct HierarchySearch {
    RpHAnimHierarchy* hierarchy = nullptr;
};

RpAtomic* FindSkinHierarchy(RpAtomic* atomic, void* userData) {
    auto* search = static_cast<HierarchySearch*>(userData);
    if (search && atomic && !search->hierarchy) {
        search->hierarchy = RpSkinAtomicGetHAnimHierarchy(atomic);
    }
    return atomic;
}

bool IsFinite(float value) {
    return std::isfinite(value);
}

bool IsFinite(const RwV3d& v) {
    return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
}

bool IsFinite(const Vec3& v) {
    return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
}

bool IsFinite(const Quat& q) {
    return IsFinite(q.x) && IsFinite(q.y) &&
           IsFinite(q.z) && IsFinite(q.w);
}

float Dot(const RwV3d& a, const RwV3d& b) {
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

RwV3d Cross(const RwV3d& a, const RwV3d& b) {
    return {
        a.y*b.z - a.z*b.y,
        a.z*b.x - a.x*b.z,
        a.x*b.y - a.y*b.x
    };
}

std::array<Vec3, 3> MatrixAxes(const RwMatrix& matrix) {
    return {{
        {matrix.right.x, matrix.right.y, matrix.right.z},
        {matrix.up.x, matrix.up.y, matrix.up.z},
        {matrix.at.x, matrix.at.y, matrix.at.z}
    }};
}

// The pinned PSDK CMatrix vector transform treats right/up/at as the matrix
// columns. All relative-orientation diagnostics are read-only and use the
// same right/forward/up axis order as the host-tested bridge helper.
bool MatrixToTransform(
    const RwMatrix& matrix,
    Transform& out,
    SkeletonProbeFailure& failure) {
    failure = SkeletonProbeFailure::None;

    const RwV3d& right = matrix.right;
    const RwV3d& up = matrix.up;
    const RwV3d& at = matrix.at;
    const RwV3d& pos = matrix.pos;

    if (!IsFinite(right) || !IsFinite(up) || !IsFinite(at) || !IsFinite(pos)) {
        failure = SkeletonProbeFailure::NonFiniteMatrix;
        return false;
    }

    const float rightLen = Dot(right, right);
    const float upLen = Dot(up, up);
    const float atLen = Dot(at, at);
    if (rightLen < 0.70f || rightLen > 1.30f ||
        upLen < 0.70f || upLen > 1.30f ||
        atLen < 0.70f || atLen > 1.30f) {
        failure = SkeletonProbeFailure::InvalidBasisLength;
        return false;
    }

    if (std::fabs(Dot(right, up)) > 0.25f ||
        std::fabs(Dot(right, at)) > 0.25f ||
        std::fabs(Dot(up, at)) > 0.25f) {
        failure = SkeletonProbeFailure::NonOrthogonalBasis;
        return false;
    }

    const float handedness = Dot(Cross(right, up), at);
    if (handedness < 0.50f) {
        failure = SkeletonProbeFailure::InvalidHandedness;
        return false;
    }

    const Vec3 rightAxis{right.x, right.y, right.z};
    const Vec3 forwardAxis{up.x, up.y, up.z};
    const Vec3 worldUpAxis{at.x, at.y, at.z};
    Quat rotation{};
    if (!QuaternionFromBasis(rightAxis, forwardAxis, worldUpAxis, rotation)) {
        failure = SkeletonProbeFailure::QuaternionConversion;
        return false;
    }

    out.position = {pos.x, pos.y, pos.z};
    out.rotation = rotation;
    return true;
}

void RecordFailure(
    SkeletonProbeDiagnostics& diagnostics,
    SkeletonProbeFailure failure,
    std::int32_t boneTag = -1,
    std::int32_t nodeIndex = -1) {
    if (diagnostics.failure != SkeletonProbeFailure::None) return;
    diagnostics.failure = failure;
    diagnostics.failedBoneTag = boneTag;
    diagnostics.nodeIndex = nodeIndex;
}

Quat NormalizeQuat(const Quat& q) {
    const float n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (!std::isfinite(n) || n < 1.0e-6f) return {};
    return {q.x/n, q.y/n, q.z/n, q.w/n};
}

Quat MultiplyQuat(const Quat& a, const Quat& b) {
    return {
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z
    };
}

Vec3 RotateVector(const Quat& input, const Vec3& v) {
    const Quat q = NormalizeQuat(input);
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 c1{
        u.y*v.z-u.z*v.y,
        u.z*v.x-u.x*v.z,
        u.x*v.y-u.y*v.x
    };
    const Vec3 c2{
        u.y*c1.z-u.z*c1.y,
        u.z*c1.x-u.x*c1.z,
        u.x*c1.y-u.y*c1.x
    };
    return {
        v.x+2.0f*(q.w*c1.x+c2.x),
        v.y+2.0f*(q.w*c1.y+c2.y),
        v.z+2.0f*(q.w*c1.z+c2.z)
    };
}

bool ComposeTransform(const Transform& parent, const Transform& local, Transform& world) {
    if (!IsFinite(parent.position) || !IsFinite(local.position) ||
        !IsFinite(parent.rotation) || !IsFinite(local.rotation)) return false;
    const Quat parentRotation = NormalizeQuat(parent.rotation);
    const Quat localRotation = NormalizeQuat(local.rotation);
    if (!IsFinite(parentRotation) || !IsFinite(localRotation)) return false;
    const Vec3 offset = RotateVector(parentRotation, local.position);
    world.position = {
        parent.position.x+offset.x,
        parent.position.y+offset.y,
        parent.position.z+offset.z
    };
    world.rotation = NormalizeQuat(MultiplyQuat(parentRotation, localRotation));
    return IsFinite(world.position) && IsFinite(world.rotation);
}

float Distance(const Vec3& a, const Vec3& b) {
    const float x=a.x-b.x, y=a.y-b.y, z=a.z-b.z;
    return std::sqrt(x*x+y*y+z*z);
}

bool BuildParentOrder(
    const std::int32_t* parents,
    std::size_t count,
    std::vector<std::size_t>& order) {
    order.clear();
    order.reserve(count);
    std::vector<std::uint8_t> added(count, 0);
    while (order.size() < count) {
        bool progress = false;
        for (std::size_t node = 0; node < count; ++node) {
            if (added[node]) continue;
            const std::int32_t parent = parents[node];
            if (parent < -1 || (parent >= 0 &&
                (static_cast<std::size_t>(parent) >= count ||
                 !added[static_cast<std::size_t>(parent)]))) continue;
            added[node] = 1;
            order.push_back(node);
            progress = true;
        }
        if (!progress) return false;
    }
    return true;
}

struct SkinBindPoseSearch {
    RpHAnimHierarchy* hierarchy = nullptr;
    const Transform* pedWorld = nullptr;
    std::array<Transform, kMaxHAnimNodes>* bindWorld = nullptr;
    std::array<bool, kMaxHAnimNodes>* haveBind = nullptr;
    std::size_t nodeCount = 0;
    std::size_t matchingSkinAtomics = 0;
    std::size_t skinBoneCount = 0;
    std::size_t paletteMatchCount = 0;
    std::size_t unmatchedPaletteCount = 0;
    std::size_t inverseFailureCount = 0;
    std::size_t matrixRejectCount = 0;
    std::size_t directBindNodes = 0;
    std::size_t conflictingBindNodes = 0;
};

RpAtomic* CollectSkinBindPose(RpAtomic* atomic, void* userData) {
    auto* search = static_cast<SkinBindPoseSearch*>(userData);
    if (!search || !atomic || !search->hierarchy ||
        RpSkinAtomicGetHAnimHierarchy(atomic) != search->hierarchy) return atomic;

    RpGeometry* geometry = RpAtomicGetGeometry(atomic);
    if (!geometry) return atomic;
    RpSkin* skin = RpSkinGeometryGetSkin(geometry);
    if (!skin) return atomic;

    const RwUInt32 skinBoneCount = RpSkinGetNumBones(skin);
    const RwMatrix* inverseBoneToSkin = RpSkinGetSkinToBoneMatrices(skin);
    RwFrame* atomicFrame = RpAtomicGetFrame(atomic);
    RwMatrix* atomicToWorld = atomicFrame ? RwFrameGetLTM(atomicFrame) : nullptr;
    if (skinBoneCount == 0 || !inverseBoneToSkin || !atomicToWorld) return atomic;

    ++search->matchingSkinAtomics;
    search->skinBoneCount += skinBoneCount;

    // RpSkin's inverse bind matrix array is indexed by the skin palette.
    // RpHAnimNodeInfo::nodeIndex is the corresponding skin-bone ID, while
    // pNodeInfo's ordinal (not nodeIndex) is the actual pMatrixArray slot:
    // RpHAnimHierarchyUpdateMatrices walks those two arrays in lockstep.
    // Iterate the full palette: usedBoneList omits non-weighted helper/anchor
    // bones and therefore cannot supply a complete physical rig bind pose.
    for (RwUInt32 skinBoneIndex = 0; skinBoneIndex < skinBoneCount; ++skinBoneIndex) {
        std::int32_t matrixIndex = -1;
        for (std::size_t nodeInfoIndex = 0; nodeInfoIndex < search->nodeCount; ++nodeInfoIndex) {
            const RpHAnimNodeInfo& nodeInfo = search->hierarchy->pNodeInfo[nodeInfoIndex];
            if (nodeInfo.nodeIndex == static_cast<std::int32_t>(skinBoneIndex)) {
                matrixIndex = static_cast<std::int32_t>(nodeInfoIndex);
                break;
            }
        }
        if (matrixIndex < 0 ||
            static_cast<std::size_t>(matrixIndex) >= search->nodeCount) {
            ++search->unmatchedPaletteCount;
            continue;
        }
        ++search->paletteMatchCount;

        RwMatrix boneToSkin{};
        if (!RwMatrixInvert(&boneToSkin, &inverseBoneToSkin[skinBoneIndex])) {
            ++search->inverseFailureCount;
            continue;
        }

        // RenderWare uses row-vector composition (local * parent), matching
        // RpHAnimHierarchyUpdateMatrices. Bone-to-skin precedes atomic LTM.
        RwMatrix bindWorldMatrix{};
        if (!RwMatrixMultiply(&bindWorldMatrix, &boneToSkin, atomicToWorld)) {
            ++search->matrixRejectCount;
            continue;
        }

        Transform bindWorld{};
        SkeletonProbeFailure matrixFailure = SkeletonProbeFailure::None;
        if (!MatrixToTransform(bindWorldMatrix, bindWorld, matrixFailure)) {
            ++search->matrixRejectCount;
            continue;
        }
        Transform bindPedLocal{};
        if (!WorldToLocalTransform(bindWorld, *search->pedWorld, bindPedLocal)) {
            ++search->matrixRejectCount;
            continue;
        }

        const std::size_t index = static_cast<std::size_t>(matrixIndex);
        if (!(*search->haveBind)[index]) {
            (*search->bindWorld)[index] = bindPedLocal;
            (*search->haveBind)[index] = true;
            ++search->directBindNodes;
        } else {
            const Transform& existing = (*search->bindWorld)[index];
            if (Distance(existing.position, bindPedLocal.position) > 0.035f) {
                ++search->conflictingBindNodes;
            }
        }
    }
    return atomic;
}

bool BuildNeutralHAnimBindPose(
    CPed* ped,
    RpHAnimHierarchy* hierarchy,
    const std::int32_t* parentByMatrixIndex,
    const std::int32_t* nodeTagByMatrixIndex,
    const Transform& pedWorld,
    const SkeletonPose& sampledPose,
    SkeletonPose& output,
    std::size_t* matchingSkinAtomics,
    std::size_t* conflictingBindNodes,
    std::size_t* skinBoneCount,
    std::size_t* paletteMatchCount,
    std::size_t* unmatchedPaletteCount,
    std::size_t* inverseFailureCount,
    std::size_t* matrixRejectCount) {
    const std::size_t count = sampledPose.hanimNodeCount;
    if (!ped || !hierarchy || !parentByMatrixIndex || !nodeTagByMatrixIndex ||
        count == 0 || count > kMaxHAnimNodes) return false;

    std::vector<std::size_t> order;
    if (!BuildParentOrder(parentByMatrixIndex, count, order)) return false;

    std::array<Transform, kMaxHAnimNodes> currentWorld{};
    for (const std::size_t node : order) {
        const std::int32_t parent = parentByMatrixIndex[node];
        if (parent < 0) {
            currentWorld[node] = sampledPose.hanimLocalTransforms[node];
        } else if (!ComposeTransform(
                       currentWorld[static_cast<std::size_t>(parent)],
                       sampledPose.hanimLocalTransforms[node],
                       currentWorld[node])) {
            return false;
        }
    }

    std::array<Transform, kMaxHAnimNodes> bindWorld{};
    std::array<bool, kMaxHAnimNodes> haveBind{};
    SkinBindPoseSearch search{};
    search.hierarchy = hierarchy;
    search.pedWorld = &pedWorld;
    search.bindWorld = &bindWorld;
    search.haveBind = &haveBind;
    search.nodeCount = count;
    RpClumpForAllAtomics(ped->m_pRwClump, CollectSkinBindPose, &search);
    if (matchingSkinAtomics) *matchingSkinAtomics = search.matchingSkinAtomics;
    if (conflictingBindNodes) *conflictingBindNodes = search.conflictingBindNodes;
    if (skinBoneCount) *skinBoneCount = search.skinBoneCount;
    if (paletteMatchCount) *paletteMatchCount = search.paletteMatchCount;
    if (unmatchedPaletteCount) *unmatchedPaletteCount = search.unmatchedPaletteCount;
    if (inverseFailureCount) *inverseFailureCount = search.inverseFailureCount;
    if (matrixRejectCount) *matrixRejectCount = search.matrixRejectCount;

    // The major physical anchors must come from the mesh's neutral skin pose.
    // If they are missing, do not silently promote a death/animation pose to bind.
    constexpr std::array<std::int32_t, 19> kRequiredBindTags = {
        BONE_PELVIS1, BONE_PELVIS, BONE_SPINE1, BONE_UPPERTORSO, BONE_NECK,
        BONE_RIGHTUPPERTORSO, BONE_RIGHTSHOULDER, BONE_RIGHTELBOW, BONE_RIGHTWRIST,
        BONE_LEFTUPPERTORSO, BONE_LEFTSHOULDER, BONE_LEFTELBOW, BONE_LEFTWRIST,
        BONE_LEFTHIP, BONE_LEFTKNEE, BONE_LEFTANKLE,
        BONE_RIGHTHIP, BONE_RIGHTKNEE, BONE_RIGHTANKLE
    };
    for (const std::int32_t requiredTag : kRequiredBindTags) {
        bool found = false;
        for (std::size_t node = 0; node < count; ++node) {
            if (nodeTagByMatrixIndex[node] == requiredTag && haveBind[node]) {
                found = true;
                break;
            }
        }
        if (!found) return false;
    }

    // Skin-less helper nodes (jaw details, fingers, etc.) preserve their
    // current parent-local offset, as in Delirium's upstream Unity Bind().
    for (const std::size_t node : order) {
        if (haveBind[node]) continue;
        const std::int32_t parent = parentByMatrixIndex[node];
        if (parent < 0) bindWorld[node] = currentWorld[node];
        else if (!ComposeTransform(
                     bindWorld[static_cast<std::size_t>(parent)],
                     sampledPose.hanimLocalTransforms[node],
                     bindWorld[node])) return false;
        haveBind[node] = true;
    }

    // Fit bind offsets to the current model scale using only the same
    // anatomical path used by the 21-part adapter. Facial/helper nodes must not
    // distort the scale estimate and animated joint rotations do not affect it.
    const auto nodeForTag = [&](std::int32_t tag) -> std::size_t {
        for (std::size_t node = 0; node < count; ++node) {
            if (nodeTagByMatrixIndex[node] == tag) return node;
        }
        return count;
    };
    const auto chainLength = [&](const std::array<std::int32_t, 4>& tags,
                                 const std::array<Transform, kMaxHAnimNodes>& frames,
                                 float& length) {
        length = 0.0f;
        std::size_t previous = nodeForTag(tags[0]);
        if (previous == count) return false;
        for (std::size_t i = 1; i < tags.size(); ++i) {
            const std::size_t current = nodeForTag(tags[i]);
            if (current == count) return false;
            length += Distance(frames[current].position, frames[previous].position);
            previous = current;
        }
        return std::isfinite(length);
    };
    constexpr std::array<std::int32_t, 4> kLeftLegTags = {
        BONE_LEFTHIP, BONE_LEFTKNEE, BONE_LEFTANKLE, BONE_LEFTFOOT
    };
    constexpr std::array<std::int32_t, 4> kRightLegTags = {
        BONE_RIGHTHIP, BONE_RIGHTKNEE, BONE_RIGHTANKLE, BONE_RIGHTFOOT
    };
    constexpr std::array<std::int32_t, 4> kTrunkTags = {
        BONE_PELVIS1, BONE_PELVIS, BONE_SPINE1, BONE_UPPERTORSO
    };
    float currentLeftLeg = 0.0f, currentRightLeg = 0.0f, currentTrunk = 0.0f;
    float bindLeftLeg = 0.0f, bindRightLeg = 0.0f, bindTrunk = 0.0f;
    if (!chainLength(kLeftLegTags, currentWorld, currentLeftLeg) ||
        !chainLength(kRightLegTags, currentWorld, currentRightLeg) ||
        !chainLength(kTrunkTags, currentWorld, currentTrunk) ||
        !chainLength(kLeftLegTags, bindWorld, bindLeftLeg) ||
        !chainLength(kRightLegTags, bindWorld, bindRightLeg) ||
        !chainLength(kTrunkTags, bindWorld, bindTrunk)) return false;
    const float currentLength = 0.5f*(currentLeftLeg+currentRightLeg)+currentTrunk;
    const float bindLength = 0.5f*(bindLeftLeg+bindRightLeg)+bindTrunk;
    if (!std::isfinite(currentLength) || !std::isfinite(bindLength) ||
        currentLength < 0.25f || bindLength < 0.25f) return false;
    const float grow = currentLength / bindLength;
    if (!std::isfinite(grow) || grow < 0.5f || grow > 2.0f) return false;

    const std::size_t pelvisNode = nodeForTag(BONE_PELVIS1);
    if (pelvisNode == count) return false;
    const Vec3 bindHip = bindWorld[pelvisNode].position;
    for (const std::size_t node : order) {
        Vec3& p = bindWorld[node].position;
        p = {
            bindHip.x + (p.x-bindHip.x)*grow,
            bindHip.y + (p.y-bindHip.y)*grow,
            bindHip.z + (p.z-bindHip.z)*grow
        };
    }

    // Convert the neutral world frames back into parent-local transforms and
    // verify reconstruction before allowing the Delirium adapter to consume them.
    for (const std::size_t node : order) {
        const std::int32_t parent = parentByMatrixIndex[node];
        if (parent < 0) {
            output.hanimBindLocalTransforms[node] = bindWorld[node];
        } else if (!WorldToLocalTransform(
                       bindWorld[node],
                       bindWorld[static_cast<std::size_t>(parent)],
                       output.hanimBindLocalTransforms[node])) {
            return false;
        }
        Transform rebuilt{};
        if (parent < 0) rebuilt = output.hanimBindLocalTransforms[node];
        else if (!ComposeTransform(
                     bindWorld[static_cast<std::size_t>(parent)],
                     output.hanimBindLocalTransforms[node],
                     rebuilt)) return false;
        if (Distance(rebuilt.position, bindWorld[node].position) > 0.002f) return false;
    }

    for (std::size_t source = 0; source < kGtaSaBoneCount; ++source) {
        const std::int32_t tag = kGtaSaBoneTags[source];
        bool found = false;
        for (std::size_t node = 0; node < count; ++node) {
            if (nodeTagByMatrixIndex[node] == tag) {
                output.sourceBindBones[source] = bindWorld[node];
                found = true;
                break;
            }
        }
        if (!found) return false;
    }

    output.hanimBindBoneCount = search.directBindNodes;
    output.hanimBindPoseValid = true;
    return true;
}

struct BindPoseCache {
    CPed* ped = nullptr;
    RpClump* clump = nullptr;
    RpHAnimHierarchy* hierarchy = nullptr;
    std::size_t nodeCount = 0;
    std::array<Transform, kMaxHAnimNodes> localTransforms{};
    std::array<Transform, kGtaSaBoneCount> sourceBones{};
    std::size_t directNodeCount = 0;
    std::size_t matchingSkinAtomics = 0;
    std::size_t conflictingNodes = 0;
    std::size_t skinBoneCount = 0;
    std::size_t paletteMatchCount = 0;
    std::size_t unmatchedPaletteCount = 0;
    std::size_t inverseFailureCount = 0;
    std::size_t matrixRejectCount = 0;
    bool initialized = false;
    bool valid = false;
};

BindPoseCache gBindPoseCache{};

} // namespace

const char* SkeletonProbeFailureName(SkeletonProbeFailure failure) {
    switch (failure) {
        case SkeletonProbeFailure::None: return "none";
        case SkeletonProbeFailure::NullPed: return "null-ped";
        case SkeletonProbeFailure::MissingClump: return "missing-renderware-clump";
        case SkeletonProbeFailure::MissingSkinHierarchy: return "missing-skin-hanim-hierarchy";
        case SkeletonProbeFailure::InvalidHierarchy: return "invalid-hanim-hierarchy";
        case SkeletonProbeFailure::MissingMatrixArray: return "missing-hanim-matrix-array";
        case SkeletonProbeFailure::MissingNodeInfo: return "missing-hanim-node-info";
        case SkeletonProbeFailure::InvalidHierarchyTopology: return "invalid-hanim-node-topology";
        case SkeletonProbeFailure::MissingPedMatrix: return "missing-ped-world-matrix";
        case SkeletonProbeFailure::InvalidPedMatrix: return "invalid-ped-world-matrix";
        case SkeletonProbeFailure::MissingBoneTag: return "bone-tag-not-found";
        case SkeletonProbeFailure::BoneIndexOutOfRange: return "bone-index-out-of-range";
        case SkeletonProbeFailure::NonFiniteMatrix: return "non-finite-matrix";
        case SkeletonProbeFailure::InvalidBasisLength: return "invalid-basis-length";
        case SkeletonProbeFailure::NonOrthogonalBasis: return "non-orthogonal-basis";
        case SkeletonProbeFailure::InvalidHandedness: return "invalid-basis-handedness";
        case SkeletonProbeFailure::PositionOutOfRange: return "matrix-position-out-of-range";
        case SkeletonProbeFailure::QuaternionConversion: return "matrix-to-quaternion-failed";
        case SkeletonProbeFailure::InvalidQuaternion: return "invalid-quaternion";
        case SkeletonProbeFailure::SkeletonBridgeRejected: return "skeleton-bridge-rejected-pose";
    }
    return "unknown";
}

bool CaptureGtaSaSkeletonPose(
    CPed* ped,
    SkeletonPose& output,
    SkeletonProbeDiagnostics* diagnostics) {
    output = {};
    SkeletonProbeDiagnostics localDiagnostics{};
    SkeletonProbeDiagnostics& report = diagnostics ? *diagnostics : localDiagnostics;
    report = {};

    if (!ped) {
        RecordFailure(report, SkeletonProbeFailure::NullPed);
        return false;
    }
    if (!ped->m_pRwClump) {
        RecordFailure(report, SkeletonProbeFailure::MissingClump);
        return false;
    }

    HierarchySearch search{};
    RpClumpForAllAtomics(ped->m_pRwClump, FindSkinHierarchy, &search);
    RpHAnimHierarchy* hierarchy = search.hierarchy;
    if (!hierarchy) {
        RecordFailure(report, SkeletonProbeFailure::MissingSkinHierarchy);
        return false;
    }
    if (hierarchy->numNodes <= 0) {
        RecordFailure(report, SkeletonProbeFailure::InvalidHierarchy);
        return false;
    }
    if (!hierarchy->pMatrixArray) {
        RecordFailure(report, SkeletonProbeFailure::MissingMatrixArray);
        return false;
    }
    if (!hierarchy->pNodeInfo) {
        RecordFailure(report, SkeletonProbeFailure::MissingNodeInfo);
        return false;
    }

    RwMatrix* matrices = RpHAnimHierarchyGetMatrixArray(hierarchy);
    if (!matrices) {
        RecordFailure(report, SkeletonProbeFailure::MissingMatrixArray);
        return false;
    }

    report.hierarchyNodeCount = hierarchy->numNodes;
    report.hierarchyFlags = static_cast<std::uint32_t>(hierarchy->flags);
    const auto& pedPosition = ped->GetPosition();
    report.pedWorldPosition = {
        pedPosition.x,
        pedPosition.y,
        pedPosition.z
    };

    // HAnim matrices are world-space unless LOCALSPACEMATRICES is set.
    // GTA SA's ordinary ped hierarchy currently reports 0x3000, so convert
    // each sampled matrix into the ped's local frame before the controller sees it.
    constexpr std::uint32_t kLocalSpaceMatrices = 0x4000u;
    const bool hierarchyIsWorldSpace =
        (report.hierarchyFlags & kLocalSpaceMatrices) == 0u;
    Transform pedWorldTransform{};
    RwMatrix pedRwMatrix{};
    if (hierarchyIsWorldSpace) {
        const CMatrix* pedMatrix = ped->GetMatrix();
        if (!pedMatrix) {
            RecordFailure(report, SkeletonProbeFailure::MissingPedMatrix);
            return false;
        }

        pedRwMatrix.right = {pedMatrix->right.x, pedMatrix->right.y, pedMatrix->right.z};
        pedRwMatrix.up = {pedMatrix->up.x, pedMatrix->up.y, pedMatrix->up.z};
        pedRwMatrix.at = {pedMatrix->at.x, pedMatrix->at.y, pedMatrix->at.z};
        pedRwMatrix.pos = {pedMatrix->pos.x, pedMatrix->pos.y, pedMatrix->pos.z};

        SkeletonProbeFailure pedMatrixFailure = SkeletonProbeFailure::None;
        if (!MatrixToTransform(pedRwMatrix, pedWorldTransform, pedMatrixFailure)) {
            RecordFailure(report, SkeletonProbeFailure::InvalidPedMatrix);
            return false;
        }
        report.worldToLocalApplied = true;
    }

    // pFrame is only populated when the HAnim hierarchy is explicitly
    // attached to its RwFrame tree. The authoritative topology is encoded
    // by nodeIndex plus PUSH/POP flags in pNodeInfo.
    const std::size_t hierarchyNodeCount = static_cast<std::size_t>(hierarchy->numNodes);
    std::vector<RwInt32> topologyIndices(hierarchyNodeCount);
    std::vector<RwInt32> topologyFlags(hierarchyNodeCount);
    std::vector<RwInt32> parentByMatrixIndex(hierarchyNodeCount, -2);
    std::vector<RwInt32> nodeTagByMatrixIndex(hierarchyNodeCount, -1);
    bool topologyIndicesValid = true;
    for (std::size_t i = 0; i < hierarchyNodeCount; ++i) {
        const RpHAnimNodeInfo& node = hierarchy->pNodeInfo[i];
        // The HAnim updater advances pMatrixArray beside pNodeInfo. Therefore
        // the true matrix slot is the pNodeInfo ordinal; nodeIndex is kept as
        // the skin-palette ID used only by the bind-pose lookup below.
        topologyIndices[i] = static_cast<RwInt32>(i);
        topologyFlags[i] = node.flags;
        nodeTagByMatrixIndex[i] = node.nodeID;
    }
    if (!topologyIndicesValid ||
        !BuildHAnimParentMap(
            topologyIndices.data(),
            topologyFlags.data(),
            hierarchyNodeCount,
            parentByMatrixIndex.data(),
            parentByMatrixIndex.size())) {
        RecordFailure(report, SkeletonProbeFailure::InvalidHierarchyTopology);
        return false;
    }

    std::array<Transform, kGtaSaBoneCount> source{};
    std::array<Transform, kGtaSaBoneCount> boneWorldTransforms{};
    std::array<RwInt32, kGtaSaBoneCount> boneMatrixIndices{};
    boneMatrixIndices.fill(-1);
    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        const std::int32_t boneTag = static_cast<std::int32_t>(kGtaSaBoneTags[i]);
        const RwInt32 index = RpHAnimIDGetIndex(hierarchy, static_cast<RwInt32>(boneTag));
        if (index < 0) {
            RecordFailure(report, SkeletonProbeFailure::MissingBoneTag, boneTag, index);
            continue;
        }
        if (index >= hierarchy->numNodes) {
            RecordFailure(report, SkeletonProbeFailure::BoneIndexOutOfRange, boneTag, index);
            continue;
        }

        Transform sampledTransform{};
        SkeletonProbeFailure matrixFailure = SkeletonProbeFailure::None;
        if (!MatrixToTransform(matrices[index], sampledTransform, matrixFailure)) {
            if (report.failure == SkeletonProbeFailure::None) {
                RecordFailure(report, matrixFailure, boneTag, index);
                const RwMatrix& rejected = matrices[index];
                report.failedMatrixPosition = {
                    rejected.pos.x,
                    rejected.pos.y,
                    rejected.pos.z
                };
                if (hierarchy->pNodeInfo) {
                    report.resolvedNodeTag = hierarchy->pNodeInfo[index].nodeID;
                }
            }
            continue;
        }

        boneMatrixIndices[i] = index;
        boneWorldTransforms[i] = sampledTransform;

        // Preserve the original pelvis-only line for easy comparison with old
        // logs; the same tested basis helper now powers all per-bone matrices.
        if (hierarchyIsWorldSpace && i == 0) {
            report.hasPelvisBasisAlignment = RelativeBasis(
                MatrixAxes(pedRwMatrix),
                MatrixAxes(matrices[index]),
                report.pelvisRelativeBasis
            );
        }

        if (hierarchyIsWorldSpace) {
            if (!WorldToLocalTransform(sampledTransform, pedWorldTransform, source[i])) {
                RecordFailure(report, SkeletonProbeFailure::InvalidPedMatrix, boneTag, index);
                continue;
            }
        } else {
            source[i] = sampledTransform;
        }

        const Vec3& localPosition = source[i].position;
        if (std::fabs(localPosition.x) > 1000.0f ||
            std::fabs(localPosition.y) > 1000.0f ||
            std::fabs(localPosition.z) > 1000.0f) {
            if (report.failure == SkeletonProbeFailure::None) {
                RecordFailure(report, SkeletonProbeFailure::PositionOutOfRange, boneTag, index);
                report.failedMatrixPosition = localPosition;
                if (hierarchy->pNodeInfo) {
                    report.resolvedNodeTag = hierarchy->pNodeInfo[index].nodeID;
                }
            }
            continue;
        }
        ++report.validBoneCount;
    }

    // Keep checking all source tags so validBoneCount is the total, not just
    // the number preceding the first bad bone. Never build a partial pose.
    if (report.validBoneCount != kGtaSaBoneCount) return false;

    // HAnim matrices are world-space for the ordinary GTA SA player hierarchy.
    // Derive root-relative and nearest sampled-ancestor orientations using the
    // topology reconstructed from nodeIndex and PUSH/POP traversal flags.
    if (hierarchyIsWorldSpace) {
        const std::array<Vec3, 3> pedAxes = MatrixAxes(pedRwMatrix);
        bool allRootOrientationsValid = true;

        for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
            auto& bone = report.boneOrientations[i];
            bone.boneTag = kGtaSaBoneTags[i];

            const RwMatrix& boneMatrix = matrices[boneMatrixIndices[i]];
            const auto boneAxes = MatrixAxes(boneMatrix);
            if (!RelativeBasis(pedAxes, boneAxes, bone.rootRelativeBasis)) {
                allRootOrientationsValid = false;
                break;
            }
            bone.hasRootRelativeBasis = true;

            // source[i] has already been converted from HAnim world space into
            // ped-local space. Keep its complete transform for root calibration.
            bone.hasPedLocalTransform = true;
            bone.pedLocalPosition = source[i].position;
            bone.pedLocalRotation = source[i].rotation;

            // The node stack map includes every HAnim node, not only the 24
            // controller tags. Record the direct parent node ID, then walk
            // through any intermediate nodes to find the nearest sampled bone.
            std::int32_t ancestorIndex = parentByMatrixIndex[
                static_cast<std::size_t>(boneMatrixIndices[i])
            ];
            if (ancestorIndex >= 0 &&
                static_cast<std::size_t>(ancestorIndex) < nodeTagByMatrixIndex.size()) {
                bone.hanimParentNodeTag =
                    nodeTagByMatrixIndex[static_cast<std::size_t>(ancestorIndex)];
            }

            for (std::size_t depth = 0;
                 ancestorIndex >= 0 && depth < hierarchyNodeCount;
                 ++depth) {
                if (static_cast<std::size_t>(ancestorIndex) >= hierarchyNodeCount) break;

                const std::int32_t ancestorTag =
                    nodeTagByMatrixIndex[static_cast<std::size_t>(ancestorIndex)];
                bool foundSampledParent = false;
                for (std::size_t candidate = 0; candidate < kGtaSaBoneCount; ++candidate) {
                    if (candidate != i && kGtaSaBoneTags[candidate] == ancestorTag) {
                        foundSampledParent = true;
                        bone.parentBoneTag = ancestorTag;
                        const auto parentAxes =
                            MatrixAxes(matrices[static_cast<std::size_t>(ancestorIndex)]);
                        bone.hasParentRelativeBasis = RelativeBasis(
                            parentAxes,
                            boneAxes,
                            bone.parentRelativeBasis
                        );

                        // Derive the complete child transform against its nearest
                        // sampled ancestor using both original world-space matrices.
                        // This captures the actual joint offset before ped-root removal.
                        Transform parentLocal{};
                        if (WorldToLocalTransform(
                                boneWorldTransforms[i],
                                boneWorldTransforms[candidate],
                                parentLocal)) {
                            const Vec3& offset = parentLocal.position;
                            const float lengthSquared =
                                offset.x * offset.x +
                                offset.y * offset.y +
                                offset.z * offset.z;
                            const float segmentLength = std::sqrt(lengthSquared);
                            if (std::isfinite(segmentLength)) {
                                bone.hasParentLocalTransform = true;
                                bone.parentLocalPosition = offset;
                                bone.parentLocalRotation = parentLocal.rotation;
                                bone.parentSegmentLength = segmentLength;
                            }
                        }
                        break;
                    }
                }
                if (foundSampledParent) break;
                ancestorIndex = parentByMatrixIndex[static_cast<std::size_t>(ancestorIndex)];
            }
        }

        report.hasBoneOrientationDiagnostics = allRootOrientationsValid;
    }

    // Build the object-space pose first, then retain the current-frame local
    // transform of every HAnim node. Unmapped descendants (jaw/eyes/hands/
    // feet/fingers) must follow a moved parent instead of staying in the
    // previous animation pose.
    if (!BuildSkeletonPose(source, output)) {
        RecordFailure(report, SkeletonProbeFailure::SkeletonBridgeRejected);
        return false;
    }
    if (hierarchyNodeCount > kMaxHAnimNodes) {
        RecordFailure(report, SkeletonProbeFailure::InvalidHierarchy);
        return false;
    }

    std::array<Transform, kMaxHAnimNodes> nodePedLocal{};
    for (std::size_t index = 0; index < hierarchyNodeCount; ++index) {
        Transform matrixTransform{};
        SkeletonProbeFailure matrixFailure = SkeletonProbeFailure::None;
        if (!MatrixToTransform(matrices[index], matrixTransform, matrixFailure)) {
            RecordFailure(report, matrixFailure, nodeTagByMatrixIndex[index],
                          static_cast<std::int32_t>(index));
            return false;
        }
        if (hierarchyIsWorldSpace) {
            if (!WorldToLocalTransform(
                    matrixTransform, pedWorldTransform, nodePedLocal[index])) {
                RecordFailure(report, SkeletonProbeFailure::InvalidPedMatrix,
                              nodeTagByMatrixIndex[index],
                              static_cast<std::int32_t>(index));
                return false;
            }
        } else {
            nodePedLocal[index] = matrixTransform;
        }
    }

    for (std::size_t index = 0; index < hierarchyNodeCount; ++index) {
        const std::int32_t parent = parentByMatrixIndex[index];
        output.hanimParentIndices[index] = parent;
        output.hanimNodeTags[index] = nodeTagByMatrixIndex[index];
        if (parent < -1 ||
            (parent >= 0 && static_cast<std::size_t>(parent) >= hierarchyNodeCount)) {
            RecordFailure(report, SkeletonProbeFailure::InvalidHierarchyTopology,
                          nodeTagByMatrixIndex[index],
                          static_cast<std::int32_t>(index));
            return false;
        }
        if (hierarchyIsWorldSpace && parent >= 0) {
            if (!WorldToLocalTransform(
                    nodePedLocal[index],
                    nodePedLocal[static_cast<std::size_t>(parent)],
                    output.hanimLocalTransforms[index])) {
                RecordFailure(report, SkeletonProbeFailure::InvalidHierarchyTopology,
                              nodeTagByMatrixIndex[index],
                              static_cast<std::int32_t>(index));
                return false;
            }
        } else {
            // LOCALSPACEMATRICES already stores each node relative to its
            // parent. Do not remove the parent transform a second time.
            output.hanimLocalTransforms[index] = nodePedLocal[index];
        }
    }

    output.hanimNodeCount = hierarchyNodeCount;
    output.hanimMatricesWorldSpace = hierarchyIsWorldSpace;

    std::size_t matchingSkinAtomics = 0;
    std::size_t conflictingBindNodes = 0;
    std::size_t skinBoneCount = 0;
    std::size_t paletteMatchCount = 0;
    std::size_t unmatchedPaletteCount = 0;
    std::size_t inverseFailureCount = 0;
    std::size_t matrixRejectCount = 0;
    const bool bindCacheMatches =
        gBindPoseCache.initialized &&
        gBindPoseCache.ped == ped &&
        gBindPoseCache.clump == ped->m_pRwClump &&
        gBindPoseCache.hierarchy == hierarchy &&
        gBindPoseCache.nodeCount == hierarchyNodeCount;
    if (bindCacheMatches) {
        output.hanimBindPoseValid = gBindPoseCache.valid;
        if (gBindPoseCache.valid) {
            output.hanimBindLocalTransforms = gBindPoseCache.localTransforms;
            output.sourceBindBones = gBindPoseCache.sourceBones;
            output.hanimBindBoneCount = gBindPoseCache.directNodeCount;
        }
        matchingSkinAtomics = gBindPoseCache.matchingSkinAtomics;
        conflictingBindNodes = gBindPoseCache.conflictingNodes;
        report.bindPoseSkinBoneCount = gBindPoseCache.skinBoneCount;
        report.bindPosePaletteMatchCount = gBindPoseCache.paletteMatchCount;
        report.bindPoseUnmatchedPaletteCount = gBindPoseCache.unmatchedPaletteCount;
        report.bindPoseInverseFailureCount = gBindPoseCache.inverseFailureCount;
        report.bindPoseMatrixRejectCount = gBindPoseCache.matrixRejectCount;
    } else {
        Transform pedWorldForBind = pedWorldTransform;
        bool pedWorldForBindValid = hierarchyIsWorldSpace;
        if (!hierarchyIsWorldSpace) {
            const CMatrix* pedMatrix = ped->GetMatrix();
            if (pedMatrix) {
                RwMatrix pedWorldRw{};
                pedWorldRw.right = {pedMatrix->right.x, pedMatrix->right.y, pedMatrix->right.z};
                pedWorldRw.up = {pedMatrix->up.x, pedMatrix->up.y, pedMatrix->up.z};
                pedWorldRw.at = {pedMatrix->at.x, pedMatrix->at.y, pedMatrix->at.z};
                pedWorldRw.pos = {pedMatrix->pos.x, pedMatrix->pos.y, pedMatrix->pos.z};
                SkeletonProbeFailure pedFailure = SkeletonProbeFailure::None;
                pedWorldForBindValid =
                    MatrixToTransform(pedWorldRw, pedWorldForBind, pedFailure);
            }
        }

        output.hanimBindPoseValid = pedWorldForBindValid &&
            BuildNeutralHAnimBindPose(
                ped,
                hierarchy,
                parentByMatrixIndex.data(),
                nodeTagByMatrixIndex.data(),
                pedWorldForBind,
                output,
                output,
                &matchingSkinAtomics,
                &conflictingBindNodes,
                &skinBoneCount,
                &paletteMatchCount,
                &unmatchedPaletteCount,
                &inverseFailureCount,
                &matrixRejectCount);
        gBindPoseCache.ped = ped;
        gBindPoseCache.clump = ped->m_pRwClump;
        gBindPoseCache.hierarchy = hierarchy;
        gBindPoseCache.nodeCount = hierarchyNodeCount;
        gBindPoseCache.matchingSkinAtomics = matchingSkinAtomics;
        gBindPoseCache.conflictingNodes = conflictingBindNodes;
        gBindPoseCache.skinBoneCount = skinBoneCount;
        gBindPoseCache.paletteMatchCount = paletteMatchCount;
        gBindPoseCache.unmatchedPaletteCount = unmatchedPaletteCount;
        gBindPoseCache.inverseFailureCount = inverseFailureCount;
        gBindPoseCache.matrixRejectCount = matrixRejectCount;
        gBindPoseCache.initialized = true;
        gBindPoseCache.valid = output.hanimBindPoseValid;
        if (output.hanimBindPoseValid) {
            gBindPoseCache.localTransforms = output.hanimBindLocalTransforms;
            gBindPoseCache.sourceBones = output.sourceBindBones;
            gBindPoseCache.directNodeCount = output.hanimBindBoneCount;
        }
    }
    report.bindPoseValid = output.hanimBindPoseValid;
    report.bindPoseDirectNodeCount = output.hanimBindBoneCount;
    report.bindPoseSkinAtomicCount = matchingSkinAtomics;
    report.bindPoseConflictCount = conflictingBindNodes;
    if (!bindCacheMatches) {
        report.bindPoseSkinBoneCount = skinBoneCount;
        report.bindPosePaletteMatchCount = paletteMatchCount;
        report.bindPoseUnmatchedPaletteCount = unmatchedPaletteCount;
        report.bindPoseInverseFailureCount = inverseFailureCount;
        report.bindPoseMatrixRejectCount = matrixRejectCount;
    }
    return true;
}


bool WriteGtaSaRagdollPose(
    CPed* ped,
    const SkeletonPose& currentPose,
    const ActiveRagdollController& controller,
    const GtaSaRagdollPoseCalibration& calibration) {
    if (!ped || !currentPose.valid || !controller.IsFinite() ||
        !calibration.valid || !ped->m_pRwClump) return false;

    HierarchySearch search{};
    RpClumpForAllAtomics(ped->m_pRwClump, FindSkinHierarchy, &search);
    RpHAnimHierarchy* hierarchy = search.hierarchy;
    if (!hierarchy || hierarchy->numNodes <= 0 ||
        static_cast<std::size_t>(hierarchy->numNodes) != currentPose.hanimNodeCount ||
        currentPose.hanimNodeCount > kMaxHAnimNodes ||
        !hierarchy->pNodeInfo || !hierarchy->pMatrixArray) return false;

    RwMatrix* matrices = RpHAnimHierarchyGetMatrixArray(hierarchy);
    if (!matrices) return false;

    constexpr std::uint32_t kLocalSpaceMatrices = 0x4000u;
    const bool localSpace =
        (static_cast<std::uint32_t>(hierarchy->flags) & kLocalSpaceMatrices) != 0u;
    const bool worldSpace = !localSpace;
    if (worldSpace != currentPose.hanimMatricesWorldSpace) return false;

    std::array<Transform, kGtaSaBoneCount> boneTargets{};
    if (!BuildGtaSaRagdollPose(controller, calibration, boneTargets)) return false;

    // Replace selected bone transforms, then rebuild every descendant from
    // its captured parent-local transform. Writing only the 20 mapped palette
    // entries leaves unmodelled HAnim children (head, hands, feet, etc.) stale.
    std::array<Transform, kMaxHAnimNodes> nodeTargets{};
    if (!BuildHAnimHierarchyPose(currentPose, boneTargets, nodeTargets)) return false;

    const auto normalize = [](const Quat& input, Quat& output) {
        const float norm = std::sqrt(
            input.x*input.x + input.y*input.y +
            input.z*input.z + input.w*input.w);
        if (!std::isfinite(norm) || norm <= 1.0e-6f) return false;
        output = {input.x/norm, input.y/norm, input.z/norm, input.w/norm};
        return true;
    };
    const auto multiply = [](const Quat& a, const Quat& b) {
        return Quat{
            a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
            a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
            a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
            a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z
        };
    };
    const auto rotate = [&](const Quat& rotation, const Vec3& vector, Vec3& output) {
        Quat q{};
        if (!normalize(rotation, q)) return false;
        const Vec3 qv{q.x, q.y, q.z};
        const Vec3 cross1{
            qv.y*vector.z - qv.z*vector.y,
            qv.z*vector.x - qv.x*vector.z,
            qv.x*vector.y - qv.y*vector.x
        };
        const Vec3 cross2{
            qv.y*cross1.z - qv.z*cross1.y,
            qv.z*cross1.x - qv.x*cross1.z,
            qv.x*cross1.y - qv.y*cross1.x
        };
        output = {
            vector.x + 2.0f*(q.w*cross1.x + cross2.x),
            vector.y + 2.0f*(q.w*cross1.y + cross2.y),
            vector.z + 2.0f*(q.w*cross1.z + cross2.z)
        };
        return IsFinite(output);
    };

    Transform pedWorld{};
    if (worldSpace) {
        const CMatrix* pedMatrix = ped->GetMatrix();
        if (!pedMatrix) return false;
        RwMatrix rw{};
        rw.right = {pedMatrix->right.x,pedMatrix->right.y,pedMatrix->right.z};
        rw.up = {pedMatrix->up.x,pedMatrix->up.y,pedMatrix->up.z};
        rw.at = {pedMatrix->at.x,pedMatrix->at.y,pedMatrix->at.z};
        rw.pos = {pedMatrix->pos.x,pedMatrix->pos.y,pedMatrix->pos.z};
        SkeletonProbeFailure failure = SkeletonProbeFailure::None;
        if (!MatrixToTransform(rw,pedWorld,failure)) return false;
    }

    const auto localToWorld = [&](const Transform& local, Transform& world) {
        Quat rootRotation{}, localRotation{};
        if (!normalize(pedWorld.rotation,rootRotation) ||
            !normalize(local.rotation,localRotation)) return false;
        Vec3 offset{};
        if (!rotate(rootRotation,local.position,offset)) return false;
        world.position = {
            pedWorld.position.x+offset.x,
            pedWorld.position.y+offset.y,
            pedWorld.position.z+offset.z
        };
        world.rotation = multiply(rootRotation,localRotation);
        return IsFinite(world.position) &&
            std::isfinite(world.rotation.x) && std::isfinite(world.rotation.y) &&
            std::isfinite(world.rotation.z) && std::isfinite(world.rotation.w);
    };

    const auto toMatrix = [&](const Transform& transform, RwMatrix& matrix) {
        if (!IsFinite(transform.position)) return false;
        Quat q{};
        if (!normalize(transform.rotation,q)) return false;
        const float xx=q.x*q.x, yy=q.y*q.y, zz=q.z*q.z;
        const float xy=q.x*q.y, xz=q.x*q.z, yz=q.y*q.z;
        const float wx=q.w*q.x, wy=q.w*q.y, wz=q.w*q.z;
        matrix.right = {1.0f-2.0f*(yy+zz),2.0f*(xy+wz),2.0f*(xz-wy)};
        matrix.up = {2.0f*(xy-wz),1.0f-2.0f*(xx+zz),2.0f*(yz+wx)};
        matrix.at = {2.0f*(xz+wy),2.0f*(yz-wx),1.0f-2.0f*(xx+yy)};
        matrix.pos = {transform.position.x,transform.position.y,transform.position.z};
        matrix.flags = (matrix.flags & ~0x20003u) | 0x3u;
        return IsFinite(matrix.right) && IsFinite(matrix.up) &&
               IsFinite(matrix.at) && IsFinite(matrix.pos);
    };

    std::array<RwMatrix,kMaxHAnimNodes> staged{};
    for (std::size_t index = 0; index < currentPose.hanimNodeCount; ++index) {
        Transform target = nodeTargets[index];
        if (worldSpace) {
            Transform worldTarget{};
            if (!localToWorld(target,worldTarget)) return false;
            target=worldTarget;
        } else {
            const std::int32_t parent = currentPose.hanimParentIndices[index];
            if (parent >= 0) {
                Transform localTarget{};
                if (static_cast<std::size_t>(parent) >= currentPose.hanimNodeCount ||
                    !WorldToLocalTransform(
                        target, nodeTargets[static_cast<std::size_t>(parent)], localTarget)) {
                    return false;
                }
                target = localTarget;
            }
        }
        RwMatrix candidate=matrices[index];
        if (!toMatrix(target,candidate)) return false;
        staged[index]=candidate;
    }

    // Commit only after every node has a valid transform.
    for (std::size_t index = 0; index < currentPose.hanimNodeCount; ++index) {
        matrices[index]=staged[index];
    }
    return true;
}


bool WriteGtaSaDeliriumPose(
    CPed* ped,
    const SkeletonPose& currentPose,
    const std::int32_t* rigMatrixIndices,
    std::size_t rigNodeCount,
    const Quat* localRotations,
    std::int32_t hipsRigIndex,
    const Vec3& hipsPositionMetres,
    float metresPerGameUnit) {
    if (!ped || !currentPose.valid || !rigMatrixIndices || !localRotations ||
        rigNodeCount == 0 || rigNodeCount != currentPose.hanimNodeCount ||
        rigNodeCount > kMaxHAnimNodes || hipsRigIndex < 0 ||
        static_cast<std::size_t>(hipsRigIndex) >= rigNodeCount ||
        !IsFinite(hipsPositionMetres) || !std::isfinite(metresPerGameUnit) ||
        metresPerGameUnit <= 0.0f || !ped->m_pRwClump) return false;

    HierarchySearch search{};
    RpClumpForAllAtomics(ped->m_pRwClump, FindSkinHierarchy, &search);
    RpHAnimHierarchy* hierarchy = search.hierarchy;
    if (!hierarchy || hierarchy->numNodes <= 0 ||
        static_cast<std::size_t>(hierarchy->numNodes) != rigNodeCount ||
        !hierarchy->pNodeInfo || !hierarchy->pMatrixArray) return false;

    RwMatrix* matrices = RpHAnimHierarchyGetMatrixArray(hierarchy);
    if (!matrices) return false;

    constexpr std::uint32_t kLocalSpaceMatrices = 0x4000u;
    const bool worldSpace =
        (static_cast<std::uint32_t>(hierarchy->flags) & kLocalSpaceMatrices) == 0u;
    if (worldSpace != currentPose.hanimMatricesWorldSpace) return false;

    const auto normalize = [](const Quat& input, Quat& output) {
        const float norm = std::sqrt(
            input.x*input.x + input.y*input.y +
            input.z*input.z + input.w*input.w);
        if (!std::isfinite(norm) || norm <= 1.0e-6f) return false;
        output = {input.x/norm, input.y/norm, input.z/norm, input.w/norm};
        return true;
    };
    const auto multiply = [](const Quat& a, const Quat& b) {
        return Quat{
            a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
            a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
            a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
            a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z
        };
    };
    const auto rotate = [&](const Quat& rotation, const Vec3& vector, Vec3& output) {
        Quat q{};
        if (!normalize(rotation, q)) return false;
        const Vec3 qv{q.x, q.y, q.z};
        const Vec3 cross1{
            qv.y*vector.z - qv.z*vector.y,
            qv.z*vector.x - qv.x*vector.z,
            qv.x*vector.y - qv.y*vector.x
        };
        const Vec3 cross2{
            qv.y*cross1.z - qv.z*cross1.y,
            qv.z*cross1.x - qv.x*cross1.z,
            qv.x*cross1.y - qv.y*cross1.x
        };
        output = {
            vector.x + 2.0f*(q.w*cross1.x + cross2.x),
            vector.y + 2.0f*(q.w*cross1.y + cross2.y),
            vector.z + 2.0f*(q.w*cross1.z + cross2.z)
        };
        return IsFinite(output);
    };
    const auto compose = [&](const Transform& parent, const Transform& local, Transform& world) {
        Quat parentRotation{}, localRotation{};
        if (!normalize(parent.rotation, parentRotation) ||
            !normalize(local.rotation, localRotation)) return false;
        Vec3 offset{};
        if (!rotate(parentRotation, local.position, offset)) return false;
        world.position = {
            parent.position.x + offset.x,
            parent.position.y + offset.y,
            parent.position.z + offset.z
        };
        world.rotation = multiply(parentRotation, localRotation);
        return IsFinite(world.position) &&
            std::isfinite(world.rotation.x) && std::isfinite(world.rotation.y) &&
            std::isfinite(world.rotation.z) && std::isfinite(world.rotation.w);
    };

    std::array<Transform, kMaxHAnimNodes> localTargets{};
    std::array<Transform, kMaxHAnimNodes> worldTargets{};
    std::array<bool, kMaxHAnimNodes> seen{};
    for (std::size_t rigIndex = 0; rigIndex < rigNodeCount; ++rigIndex) {
        const std::int32_t matrixIndex = rigMatrixIndices[rigIndex];
        if (matrixIndex < 0 || static_cast<std::size_t>(matrixIndex) >= rigNodeCount ||
            seen[static_cast<std::size_t>(matrixIndex)]) return false;
        const std::size_t node = static_cast<std::size_t>(matrixIndex);
        const std::int32_t parent = currentPose.hanimParentIndices[node];
        if (parent < -1 || (parent >= 0 &&
            (static_cast<std::size_t>(parent) >= rigNodeCount || !seen[static_cast<std::size_t>(parent)]))) {
            return false;
        }

        Transform local = currentPose.hanimLocalTransforms[node];
        if (!IsFinite(local.position) ||
            !std::isfinite(local.rotation.x) || !std::isfinite(local.rotation.y) ||
            !std::isfinite(local.rotation.z) || !std::isfinite(local.rotation.w) ||
            !normalize(localRotations[rigIndex], local.rotation)) return false;
        localTargets[node] = local;
        if (parent < 0) {
            worldTargets[node] = local;
        } else if (!compose(worldTargets[static_cast<std::size_t>(parent)], local, worldTargets[node])) {
            return false;
        }
        seen[node] = true;
    }

    const std::size_t hipsNode = static_cast<std::size_t>(rigMatrixIndices[hipsRigIndex]);
    const Vec3 hipsPositionGameUnits{
        hipsPositionMetres.x / metresPerGameUnit,
        hipsPositionMetres.y / metresPerGameUnit,
        hipsPositionMetres.z / metresPerGameUnit
    };
    if (!IsFinite(hipsPositionGameUnits)) return false;
    const std::int32_t hipsParent = currentPose.hanimParentIndices[hipsNode];
    if (hipsParent < 0) {
        localTargets[hipsNode].position = hipsPositionGameUnits;
    } else {
        const Transform& parentWorld = worldTargets[static_cast<std::size_t>(hipsParent)];
        Quat parentRotation{};
        if (!normalize(parentWorld.rotation, parentRotation)) return false;
        const Quat inverseParent{-parentRotation.x,-parentRotation.y,-parentRotation.z,parentRotation.w};
        const Vec3 delta{
            hipsPositionGameUnits.x-parentWorld.position.x,
            hipsPositionGameUnits.y-parentWorld.position.y,
            hipsPositionGameUnits.z-parentWorld.position.z
        };
        if (!rotate(inverseParent, delta, localTargets[hipsNode].position)) return false;
    }

    // Rebuild the complete hierarchy after moving the physics root. All
    // unmapped helper nodes keep their original local translation, while each
    // node's local rotation comes from nm_rig_pose.
    for (std::size_t rigIndex = 0; rigIndex < rigNodeCount; ++rigIndex) {
        const std::size_t node = static_cast<std::size_t>(rigMatrixIndices[rigIndex]);
        const std::int32_t parent = currentPose.hanimParentIndices[node];
        if (parent < 0) worldTargets[node] = localTargets[node];
        else if (!compose(worldTargets[static_cast<std::size_t>(parent)], localTargets[node], worldTargets[node])) {
            return false;
        }
    }

    Transform pedWorld{};
    if (worldSpace) {
        const CMatrix* pedMatrix = ped->GetMatrix();
        if (!pedMatrix) return false;
        RwMatrix rw{};
        rw.right = {pedMatrix->right.x,pedMatrix->right.y,pedMatrix->right.z};
        rw.up = {pedMatrix->up.x,pedMatrix->up.y,pedMatrix->up.z};
        rw.at = {pedMatrix->at.x,pedMatrix->at.y,pedMatrix->at.z};
        rw.pos = {pedMatrix->pos.x,pedMatrix->pos.y,pedMatrix->pos.z};
        SkeletonProbeFailure failure = SkeletonProbeFailure::None;
        if (!MatrixToTransform(rw, pedWorld, failure)) return false;
    }

    const auto toMatrix = [&](const Transform& transform, RwMatrix& matrix) {
        if (!IsFinite(transform.position)) return false;
        Quat q{};
        if (!normalize(transform.rotation, q)) return false;
        const float xx=q.x*q.x, yy=q.y*q.y, zz=q.z*q.z;
        const float xy=q.x*q.y, xz=q.x*q.z, yz=q.y*q.z;
        const float wx=q.w*q.x, wy=q.w*q.y, wz=q.w*q.z;
        matrix.right = {1.0f-2.0f*(yy+zz),2.0f*(xy+wz),2.0f*(xz-wy)};
        matrix.up = {2.0f*(xy-wz),1.0f-2.0f*(xx+zz),2.0f*(yz+wx)};
        matrix.at = {2.0f*(xz+wy),2.0f*(yz-wx),1.0f-2.0f*(xx+yy)};
        matrix.pos = {transform.position.x,transform.position.y,transform.position.z};
        matrix.flags = (matrix.flags & ~0x20003u) | 0x3u;
        return IsFinite(matrix.right) && IsFinite(matrix.up) &&
               IsFinite(matrix.at) && IsFinite(matrix.pos);
    };

    std::array<RwMatrix,kMaxHAnimNodes> staged{};
    for (std::size_t rigIndex = 0; rigIndex < rigNodeCount; ++rigIndex) {
        const std::size_t node = static_cast<std::size_t>(rigMatrixIndices[rigIndex]);
        Transform target = worldSpace ? worldTargets[node] : localTargets[node];
        if (worldSpace) {
            Transform worldTarget{};
            if (!compose(pedWorld, target, worldTarget)) return false;
            target = worldTarget;
        }
        RwMatrix candidate = matrices[node];
        if (!toMatrix(target, candidate)) return false;
        staged[node] = candidate;
    }

    // Commit only after every node has passed hierarchy and matrix validation.
    for (std::size_t node = 0; node < rigNodeCount; ++node) {
        matrices[node] = staged[node];
    }
    return true;
}

} // namespace newdoll
