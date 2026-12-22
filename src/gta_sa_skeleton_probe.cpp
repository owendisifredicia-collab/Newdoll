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

Quat Normalize(const Quat& q) {
    const float norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (norm <= 1.0e-6f || !IsFinite(norm)) return {};
    const float inv = 1.0f / norm;
    return {q.x*inv, q.y*inv, q.z*inv, q.w*inv};
}

// RenderWare stores orthogonal basis vectors as right/up/at. They are treated
// as the columns of the rotation matrix here; validate this convention in-game
// before any skeleton write-back is implemented.
bool MatrixToTransform(const RwMatrix& matrix, Transform& out) {
    const RwV3d& right = matrix.right;
    const RwV3d& up = matrix.up;
    const RwV3d& at = matrix.at;
    const RwV3d& pos = matrix.pos;

    if (!IsFinite(right) || !IsFinite(up) || !IsFinite(at) || !IsFinite(pos)) {
        return false;
    }

    const float rightLen = Dot(right, right);
    const float upLen = Dot(up, up);
    const float atLen = Dot(at, at);
    const float handedness = Dot(Cross(right, up), at);
    if (rightLen < 0.70f || rightLen > 1.30f ||
        upLen < 0.70f || upLen > 1.30f ||
        atLen < 0.70f || atLen > 1.30f ||
        std::fabs(Dot(right, up)) > 0.25f ||
        std::fabs(Dot(right, at)) > 0.25f ||
        std::fabs(Dot(up, at)) > 0.25f ||
        handedness < 0.50f ||
        std::fabs(pos.x) > 1000.0f ||
        std::fabs(pos.y) > 1000.0f ||
        std::fabs(pos.z) > 1000.0f) {
        return false;
    }

    // Matrix columns: right, up, at.
    const float m00 = right.x, m01 = up.x,   m02 = at.x;
    const float m10 = right.y, m11 = up.y,   m12 = at.y;
    const float m20 = right.z, m21 = up.z,   m22 = at.z;
    Quat q{};
    const float trace = m00 + m11 + m22;

    if (trace > 0.0f) {
        const float s = std::sqrt(trace + 1.0f) * 2.0f;
        if (s <= 1.0e-6f) return false;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        const float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
        if (s <= 1.0e-6f) return false;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        const float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
        if (s <= 1.0e-6f) return false;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        const float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
        if (s <= 1.0e-6f) return false;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }

    out.position = {pos.x, pos.y, pos.z};
    out.rotation = Normalize(q);
    const float qNorm = out.rotation.x*out.rotation.x +
                        out.rotation.y*out.rotation.y +
                        out.rotation.z*out.rotation.z +
                        out.rotation.w*out.rotation.w;
    return IsFinite(qNorm) && qNorm > 0.90f && qNorm < 1.10f;
}

} // namespace

bool CaptureGtaSaSkeletonPose(CPed* ped, SkeletonPose& output) {
    output = {};
    if (!ped || !ped->m_pRwClump) return false;

    HierarchySearch search{};
    RpClumpForAllAtomics(ped->m_pRwClump, FindSkinHierarchy, &search);
    RpHAnimHierarchy* hierarchy = search.hierarchy;
    if (!hierarchy || hierarchy->numNodes <= 0 || !hierarchy->pMatrixArray) {
        return false;
    }

    std::array<Transform, kGtaSaBoneCount> source{};
    RwMatrix* matrices = RpHAnimHierarchyGetMatrixArray(hierarchy);
    if (!matrices) return false;

    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        const RwInt32 index = RpHAnimIDGetIndex(
            hierarchy, static_cast<RwInt32>(kGtaSaBoneTags[i]));
        if (index < 0 || index >= hierarchy->numNodes) return false;
        if (!MatrixToTransform(matrices[index], source[i])) return false;
    }

    // Object-space pose only. No entity matrix, physics state, animation flags,
    // ped fields, frame matrices, or HAnim matrices are modified here.
    return BuildSkeletonPose(source, output);
}

} // namespace newdoll
