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
        topologyIndices[i] = node.nodeIndex;
        topologyFlags[i] = node.flags;
        if (node.nodeIndex < 0 ||
            static_cast<std::size_t>(node.nodeIndex) >= hierarchyNodeCount) {
            topologyIndicesValid = false;
            continue;
        }
        nodeTagByMatrixIndex[static_cast<std::size_t>(node.nodeIndex)] = node.nodeID;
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

            // The node stack map includes every HAnim node, not only the 19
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

    // Object-space pose only. No entity matrix, physics state, animation flags,
    // ped fields, frame matrices, or HAnim matrices are modified here.
    if (!BuildSkeletonPose(source, output)) {
        RecordFailure(report, SkeletonProbeFailure::SkeletonBridgeRejected);
        return false;
    }
    return true;
}


bool WriteGtaSaRagdollPose(
    CPed* ped,
    const ActiveRagdollController& controller) {
    if (!ped || !controller.IsFinite() || !ped->m_pRwClump) return false;

    HierarchySearch search{};
    RpClumpForAllAtomics(ped->m_pRwClump, FindSkinHierarchy, &search);
    RpHAnimHierarchy* hierarchy = search.hierarchy;
    if (!hierarchy || hierarchy->numNodes <= 0 ||
        !hierarchy->pNodeInfo || !hierarchy->pMatrixArray) {
        return false;
    }

    RwMatrix* matrices = RpHAnimHierarchyGetMatrixArray(hierarchy);
    if (!matrices) return false;

    const auto rotate = [](const Quat& rotation, const Vec3& vector, Vec3& output) {
        const float norm = std::sqrt(
            rotation.x*rotation.x + rotation.y*rotation.y +
            rotation.z*rotation.z + rotation.w*rotation.w);
        if (!std::isfinite(norm) || norm <= 1.0e-6f) return false;
        const Quat q{
            rotation.x / norm, rotation.y / norm,
            rotation.z / norm, rotation.w / norm
        };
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

    const auto normalize = [](const Quat& input, Quat& output) {
        const float norm = std::sqrt(
            input.x*input.x + input.y*input.y +
            input.z*input.z + input.w*input.w);
        if (!std::isfinite(norm) || norm <= 1.0e-6f) return false;
        output = {
            input.x / norm, input.y / norm,
            input.z / norm, input.w / norm
        };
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

    const auto jointCentre = [&](std::size_t jointIndex, Vec3& centre) {
        if (jointIndex >= kJointCount) return false;
        const JointDefinition& joint = controller.Joint(jointIndex);
        if (joint.parent >= kPartCount || joint.child >= kPartCount) return false;
        const Transform& parent = controller.Part(joint.parent).transform;
        const Transform& child = controller.Part(joint.child).transform;
        Vec3 parentOffset{};
        Vec3 childOffset{};
        if (!rotate(parent.rotation, joint.parentAnchor, parentOffset) ||
            !rotate(child.rotation, joint.childAnchor, childOffset)) {
            return false;
        }
        const Vec3 parentPoint{
            parent.position.x + parentOffset.x,
            parent.position.y + parentOffset.y,
            parent.position.z + parentOffset.z
        };
        const Vec3 childPoint{
            child.position.x + childOffset.x,
            child.position.y + childOffset.y,
            child.position.z + childOffset.z
        };
        centre = {
            0.5f*(parentPoint.x + childPoint.x),
            0.5f*(parentPoint.y + childPoint.y),
            0.5f*(parentPoint.z + childPoint.z)
        };
        return IsFinite(centre);
    };

    std::array<Transform, kGtaSaBoneCount> boneTargets{};
    boneTargets[0] = controller.Part(0).transform;
    const auto setJointBone = [&](std::size_t boneIndex,
                                  std::size_t jointIndex,
                                  std::size_t orientationPart) {
        if (boneIndex >= boneTargets.size() || orientationPart >= kPartCount) return false;
        Vec3 centre{};
        if (!jointCentre(jointIndex, centre)) return false;
        boneTargets[boneIndex].position = centre;
        boneTargets[boneIndex].rotation =
            controller.Part(orientationPart).transform.rotation;
        return true;
    };

    // Bone target order matches kGtaSaBoneTags in skeleton_bridge.hpp:
    // pelvis, torso/neck/head, right arm, left arm, left leg, right leg.
    if (!setJointBone(1, 6, 7)  ||
        !setJointBone(2, 8, 8)  ||
        !setJointBone(3, 10, 10) ||
        !setJointBone(4, 11, 12) ||
        !setJointBone(5, 16, 17) ||
        !setJointBone(6, 17, 18) ||
        !setJointBone(7, 18, 19) ||
        !setJointBone(8, 19, 20) ||
        !setJointBone(9, 12, 13) ||
        !setJointBone(10, 13, 14) ||
        !setJointBone(11, 14, 15) ||
        !setJointBone(12, 15, 16) ||
        !setJointBone(13, 0, 1) ||
        !setJointBone(14, 1, 2) ||
        !setJointBone(15, 2, 3) ||
        !setJointBone(16, 3, 4) ||
        !setJointBone(17, 4, 5) ||
        !setJointBone(18, 5, 6)) {
        return false;
    }

    constexpr std::uint32_t kLocalSpaceMatrices = 0x4000u;
    const bool hierarchyUsesLocalSpace =
        (static_cast<std::uint32_t>(hierarchy->flags) & kLocalSpaceMatrices) != 0u;

    Transform pedWorldTransform{};
    if (!hierarchyUsesLocalSpace) {
        const CMatrix* pedMatrix = ped->GetMatrix();
        if (!pedMatrix) return false;
        RwMatrix pedRwMatrix{};
        pedRwMatrix.right = {pedMatrix->right.x, pedMatrix->right.y, pedMatrix->right.z};
        pedRwMatrix.up = {pedMatrix->up.x, pedMatrix->up.y, pedMatrix->up.z};
        pedRwMatrix.at = {pedMatrix->at.x, pedMatrix->at.y, pedMatrix->at.z};
        pedRwMatrix.pos = {pedMatrix->pos.x, pedMatrix->pos.y, pedMatrix->pos.z};
        SkeletonProbeFailure matrixFailure = SkeletonProbeFailure::None;
        if (!MatrixToTransform(pedRwMatrix, pedWorldTransform, matrixFailure)) return false;
    }

    const auto localToWorld = [&](const Transform& local, Transform& world) {
        Quat parentRotation{};
        Quat localRotation{};
        if (!normalize(pedWorldTransform.rotation, parentRotation) ||
            !normalize(local.rotation, localRotation)) {
            return false;
        }
        Vec3 worldOffset{};
        if (!rotate(parentRotation, local.position, worldOffset)) return false;
        world.position = {
            pedWorldTransform.position.x + worldOffset.x,
            pedWorldTransform.position.y + worldOffset.y,
            pedWorldTransform.position.z + worldOffset.z
        };
        world.rotation = multiply(parentRotation, localRotation);
        return IsFinite(world.position) &&
               std::isfinite(world.rotation.x) &&
               std::isfinite(world.rotation.y) &&
               std::isfinite(world.rotation.z) &&
               std::isfinite(world.rotation.w);
    };

    const auto transformToMatrix = [&](const Transform& transform, RwMatrix& matrix) {
        if (!IsFinite(transform.position)) return false;
        Quat q{};
        if (!normalize(transform.rotation, q)) return false;

        const float xx = q.x*q.x, yy = q.y*q.y, zz = q.z*q.z;
        const float xy = q.x*q.y, xz = q.x*q.z, yz = q.y*q.z;
        const float wx = q.w*q.x, wy = q.w*q.y, wz = q.w*q.z;

        matrix.right = {
            1.0f - 2.0f*(yy + zz),
            2.0f*(xy + wz),
            2.0f*(xz - wy)
        };
        matrix.up = {
            2.0f*(xy - wz),
            1.0f - 2.0f*(xx + zz),
            2.0f*(yz + wx)
        };
        matrix.at = {
            2.0f*(xz + wy),
            2.0f*(yz - wx),
            1.0f - 2.0f*(xx + yy)
        };
        matrix.pos = {
            transform.position.x,
            transform.position.y,
            transform.position.z
        };
        matrix.flags = (matrix.flags & ~0x20003u) | 0x3u;
        return IsFinite(matrix.right) && IsFinite(matrix.up) &&
               IsFinite(matrix.at) && IsFinite(matrix.pos);
    };

    std::array<RwInt32, kGtaSaBoneCount> matrixIndices{};
    std::array<RwMatrix, kGtaSaBoneCount> stagedMatrices{};
    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        const RwInt32 index = RpHAnimIDGetIndex(
            hierarchy, static_cast<RwInt32>(kGtaSaBoneTags[i]));
        if (index < 0 || index >= hierarchy->numNodes) return false;
        for (std::size_t prior = 0; prior < i; ++prior) {
            if (matrixIndices[prior] == index) return false;
        }

        matrixIndices[i] = index;
        Transform target = boneTargets[i];
        if (!hierarchyUsesLocalSpace) {
            Transform worldTarget{};
            if (!localToWorld(target, worldTarget)) return false;
            target = worldTarget;
        }

        RwMatrix candidate = matrices[index];
        if (!transformToMatrix(target, candidate)) return false;
        stagedMatrices[i] = candidate;
    }

    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        matrices[matrixIndices[i]] = stagedMatrices[i];
    }
    return true;
}

} // namespace newdoll
