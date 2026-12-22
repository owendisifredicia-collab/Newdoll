#include "skeleton_bridge.hpp"

#include <aml-psdk/game_sa/entity/Ped.h>
#include <aml-psdk/renderware/RpAtomic.h>
#include <aml-psdk/renderware/RpClump.h>
#include <aml-psdk/renderware/RpHAnim.h>
#include <aml-psdk/renderware/RpSkin.h>
#include <aml-psdk/renderware/RwMatrix.h>

#include <cmath>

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

float NormalizedBasisDot(const RwV3d& a, const RwV3d& b) {
    const float denominatorSquared = Dot(a, a) * Dot(b, b);
    if (!IsFinite(denominatorSquared) || denominatorSquared <= 1.0e-8f) return 0.0f;
    return Dot(a, b) / std::sqrt(denominatorSquared);
}

// The pinned PSDK CMatrix vector transform treats right/up/at as the matrix
// columns. A host test validates quaternion extraction; the live pelvis/ped
// basis-dot diagnostic checks the same axes during gameplay before write-back.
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

} // namespace

const char* SkeletonProbeFailureName(SkeletonProbeFailure failure) {
    switch (failure) {
        case SkeletonProbeFailure::None: return "none";
        case SkeletonProbeFailure::NullPed: return "null-ped";
        case SkeletonProbeFailure::MissingClump: return "missing-renderware-clump";
        case SkeletonProbeFailure::MissingSkinHierarchy: return "missing-skin-hanim-hierarchy";
        case SkeletonProbeFailure::InvalidHierarchy: return "invalid-hanim-hierarchy";
        case SkeletonProbeFailure::MissingMatrixArray: return "missing-hanim-matrix-array";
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

    std::array<Transform, kGtaSaBoneCount> source{};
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

        // Compare the world-space pelvis axes against the ped CMatrix axes before
        // converting to local space. RenderWare/CMatrix basis columns are
        // right (+X), up/forward (+Y), and at/world-up (+Z).
        if (hierarchyIsWorldSpace && i == 0) {
            const RwMatrix& pelvisMatrix = matrices[index];
            report.hasPelvisBasisAlignment = true;
            // Relative rotation R = transpose(pedWorldBasis) * pelvisWorldBasis.
            // Each entry is the dot product of one ped axis (row) and one
            // pelvis axis (column), expressed in the ped's local basis.
            report.pelvisRelativeBasis = {{
                NormalizedBasisDot(pedRwMatrix.right, pelvisMatrix.right),
                NormalizedBasisDot(pedRwMatrix.right, pelvisMatrix.up),
                NormalizedBasisDot(pedRwMatrix.right, pelvisMatrix.at),
                NormalizedBasisDot(pedRwMatrix.up, pelvisMatrix.right),
                NormalizedBasisDot(pedRwMatrix.up, pelvisMatrix.up),
                NormalizedBasisDot(pedRwMatrix.up, pelvisMatrix.at),
                NormalizedBasisDot(pedRwMatrix.at, pelvisMatrix.right),
                NormalizedBasisDot(pedRwMatrix.at, pelvisMatrix.up),
                NormalizedBasisDot(pedRwMatrix.at, pelvisMatrix.at)
            }};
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

    // Object-space pose only. No entity matrix, physics state, animation flags,
    // ped fields, frame matrices, or HAnim matrices are modified here.
    if (!BuildSkeletonPose(source, output)) {
        RecordFailure(report, SkeletonProbeFailure::SkeletonBridgeRejected);
        return false;
    }
    return true;
}

} // namespace newdoll
