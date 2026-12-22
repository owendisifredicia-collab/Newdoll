#include "skeleton_bridge.hpp"

#include <cmath>

namespace newdoll {
namespace {

bool IsFinite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool IsFinite(const Quat& q) {
    return std::isfinite(q.x) && std::isfinite(q.y) &&
           std::isfinite(q.z) && std::isfinite(q.w);
}

bool IsValidTransform(const Transform& t) {
    if (!IsFinite(t.position) || !IsFinite(t.rotation)) return false;
    const float normSq = t.rotation.x * t.rotation.x +
                         t.rotation.y * t.rotation.y +
                         t.rotation.z * t.rotation.z +
                         t.rotation.w * t.rotation.w;
    return normSq > 0.80f && normSq < 1.20f;
}

Quat Normalize(const Quat& q) {
    const float norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (norm <= 1.0e-6f || !std::isfinite(norm)) return {};
    const float inv = 1.0f / norm;
    return {q.x*inv, q.y*inv, q.z*inv, q.w*inv};
}

Quat Nlerp(Quat a, Quat b, float t) {
    const float dot = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
    if (dot < 0.0f) b = {-b.x, -b.y, -b.z, -b.w};
    return Normalize({
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t,
        a.w + (b.w - a.w) * t
    });
}

Transform Midpoint(const Transform& a, const Transform& b) {
    Transform result{};
    result.position = {
        (a.position.x + b.position.x) * 0.5f,
        (a.position.y + b.position.y) * 0.5f,
        (a.position.z + b.position.z) * 0.5f
    };
    result.rotation = Nlerp(a.rotation, b.rotation, 0.5f);
    return result;
}

} // namespace

bool BuildSkeletonPose(
    const std::array<Transform, kGtaSaBoneCount>& source,
    SkeletonPose& output) {
    output = {};
    for (const Transform& transform : source) {
        if (!IsValidTransform(transform)) return false;
    }

    // Source index lookup follows kGtaSaBoneTags.
    constexpr std::size_t pelvis = 0;
    constexpr std::size_t spine = 1;
    constexpr std::size_t spine1 = 2;
    constexpr std::size_t neck = 3;
    constexpr std::size_t head = 4;
    constexpr std::size_t rightClavicle = 5;
    constexpr std::size_t rightUpperArm = 6;
    constexpr std::size_t rightForeArm = 7;
    constexpr std::size_t rightHand = 8;
    constexpr std::size_t leftClavicle = 9;
    constexpr std::size_t leftUpperArm = 10;
    constexpr std::size_t leftForeArm = 11;
    constexpr std::size_t leftHand = 12;
    constexpr std::size_t leftThigh = 13;
    constexpr std::size_t leftCalf = 14;
    constexpr std::size_t leftFoot = 15;
    constexpr std::size_t rightThigh = 16;
    constexpr std::size_t rightCalf = 17;
    constexpr std::size_t rightFoot = 18;

    auto& p = output.parts;
    p[0] = source[pelvis];
    p[1] = source[leftThigh];
    p[2] = source[leftCalf];
    p[3] = source[leftFoot];
    p[4] = source[rightThigh];
    p[5] = source[rightCalf];
    p[6] = source[rightFoot];
    p[7] = source[spine];
    p[8] = source[spine1];
    p[9] = Midpoint(source[spine1], source[neck]);
    p[10] = Midpoint(source[rightClavicle], source[leftClavicle]);
    p[11] = source[neck];
    p[12] = source[head];
    p[13] = source[leftClavicle];
    p[14] = source[leftUpperArm];
    p[15] = source[leftForeArm];
    p[16] = source[leftHand];
    p[17] = source[rightClavicle];
    p[18] = source[rightUpperArm];
    p[19] = source[rightForeArm];
    p[20] = source[rightHand];

    output.valid = true;
    return true;
}

namespace {

Quat Conjugate(const Quat& q) {
    return {-q.x, -q.y, -q.z, q.w};
}

Quat Multiply(const Quat& a, const Quat& b) {
    return {
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z
    };
}

Vec3 RotateVector(const Quat& rotation, const Vec3& vector) {
    const Vec3 qv{rotation.x, rotation.y, rotation.z};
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
    return {
        vector.x + 2.0f*(rotation.w*cross1.x + cross2.x),
        vector.y + 2.0f*(rotation.w*cross1.y + cross2.y),
        vector.z + 2.0f*(rotation.w*cross1.z + cross2.z)
    };
}

} // namespace

bool WorldToLocalTransform(
    const Transform& world,
    const Transform& parentWorld,
    Transform& local) {
    if (!IsValidTransform(world) || !IsValidTransform(parentWorld)) {
        local = {};
        return false;
    }

    const Quat inverseParent = Conjugate(Normalize(parentWorld.rotation));
    const Vec3 offset{
        world.position.x - parentWorld.position.x,
        world.position.y - parentWorld.position.y,
        world.position.z - parentWorld.position.z
    };
    local.position = RotateVector(inverseParent, offset);
    local.rotation = Normalize(Multiply(inverseParent, Normalize(world.rotation)));
    return IsValidTransform(local);
}

} // namespace newdoll
