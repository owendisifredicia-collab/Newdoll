#include "skeleton_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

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

float Distance(const Vec3& a, const Vec3& b) {
    const float x = a.x - b.x;
    const float y = a.y - b.y;
    const float z = a.z - b.z;
    return std::sqrt(x*x + y*y + z*z);
}

Transform Interpolate(const Transform& a, const Transform& b, float t) {
    Transform result{};
    result.position = {
        a.position.x + (b.position.x - a.position.x) * t,
        a.position.y + (b.position.y - a.position.y) * t,
        a.position.z + (b.position.z - a.position.z) * t
    };
    result.rotation = Nlerp(a.rotation, b.rotation, t);
    return result;
}

// Sample the torso centreline by arc length. The source skeleton has only two
// non-zero intervals between pelvis, Spine1 and Neck; the controller has four
// torso segments.
bool SampleTorsoCurve(
    const Transform& pelvis,
    const Transform& spine1,
    const Transform& neck,
    float fraction,
    Transform& result) {
    const float firstLength = Distance(pelvis.position, spine1.position);
    const float secondLength = Distance(spine1.position, neck.position);
    const float totalLength = firstLength + secondLength;
    if (!std::isfinite(totalLength) || totalLength <= 1.0e-4f) return false;

    const float clampedFraction = std::max(0.0f, std::min(1.0f, fraction));
    const float distanceAlong = totalLength * clampedFraction;
    if (firstLength > 1.0e-5f && distanceAlong <= firstLength) {
        result = Interpolate(pelvis, spine1, distanceAlong / firstLength);
        return true;
    }
    if (secondLength <= 1.0e-5f) {
        result = spine1;
        return true;
    }
    const float secondDistance = std::max(0.0f, distanceAlong - firstLength);
    result = Interpolate(
        spine1, neck, std::min(1.0f, secondDistance / secondLength));
    return true;
}

bool PointToLocal(const Vec3& point, const Transform& frame, Vec3& local) {
    if (!IsFinite(point) || !IsValidTransform(frame)) return false;
    const Quat normalized = Normalize(frame.rotation);
    const Quat inverse{-normalized.x, -normalized.y, -normalized.z, normalized.w};
    const Vec3 offset{
        point.x - frame.position.x,
        point.y - frame.position.y,
        point.z - frame.position.z
    };
    const Vec3 qv{inverse.x, inverse.y, inverse.z};
    const Vec3 cross1{
        qv.y*offset.z - qv.z*offset.y,
        qv.z*offset.x - qv.x*offset.z,
        qv.x*offset.y - qv.y*offset.x
    };
    const Vec3 cross2{
        qv.y*cross1.z - qv.z*cross1.y,
        qv.z*cross1.x - qv.x*cross1.z,
        qv.x*cross1.y - qv.y*cross1.x
    };
    local = {
        offset.x + 2.0f*(inverse.w*cross1.x + cross2.x),
        offset.y + 2.0f*(inverse.w*cross1.y + cross2.y),
        offset.z + 2.0f*(inverse.w*cross1.z + cross2.z)
    };
    return IsFinite(local);
}

} // namespace

bool RelativeBasis(
    const std::array<Vec3, 3>& referenceAxes,
    const std::array<Vec3, 3>& targetAxes,
    std::array<float, 9>& relativeBasis) {
    relativeBasis = {};
    for (std::size_t row = 0; row < 3; ++row) {
        if (!IsFinite(referenceAxes[row])) return false;
        const float referenceLengthSq =
            referenceAxes[row].x * referenceAxes[row].x +
            referenceAxes[row].y * referenceAxes[row].y +
            referenceAxes[row].z * referenceAxes[row].z;
        if (!std::isfinite(referenceLengthSq) || referenceLengthSq <= 1.0e-8f) {
            return false;
        }

        for (std::size_t column = 0; column < 3; ++column) {
            if (!IsFinite(targetAxes[column])) return false;
            const float targetLengthSq =
                targetAxes[column].x * targetAxes[column].x +
                targetAxes[column].y * targetAxes[column].y +
                targetAxes[column].z * targetAxes[column].z;
            if (!std::isfinite(targetLengthSq) || targetLengthSq <= 1.0e-8f) {
                return false;
            }

            const float dot =
                referenceAxes[row].x * targetAxes[column].x +
                referenceAxes[row].y * targetAxes[column].y +
                referenceAxes[row].z * targetAxes[column].z;
            const float denominator = std::sqrt(referenceLengthSq) * std::sqrt(targetLengthSq);
            if (!std::isfinite(denominator) || denominator <= 1.0e-6f) return false;
            const float value = dot / denominator;
            if (!std::isfinite(value)) return false;
            relativeBasis[row * 3 + column] = value;
        }
    }
    return true;
}

bool BuildHAnimParentMap(
    const std::int32_t* nodeIndices,
    const std::int32_t* nodeFlags,
    std::size_t nodeCount,
    std::int32_t* parentByMatrixIndex,
    std::size_t matrixCount) {
    constexpr std::int32_t kUnassigned = -2;
    if (!nodeIndices || !nodeFlags || !parentByMatrixIndex ||
        nodeCount == 0 || nodeCount != matrixCount) {
        return false;
    }

    for (std::size_t i = 0; i < matrixCount; ++i) {
        parentByMatrixIndex[i] = kUnassigned;
    }

    // RenderWare starts with the transform parent of the hierarchy root on
    // the stack. PUSH saves the current parent; POP restores it after a leaf.
    std::vector<std::int32_t> parentStack;
    parentStack.reserve(nodeCount + 1);
    parentStack.push_back(-1);
    std::int32_t currentParent = -1;

    for (std::size_t i = 0; i < nodeCount; ++i) {
        const std::int32_t matrixIndex = nodeIndices[i];
        if (matrixIndex < 0 ||
            static_cast<std::size_t>(matrixIndex) >= matrixCount ||
            parentByMatrixIndex[matrixIndex] != kUnassigned) {
            return false;
        }

        parentByMatrixIndex[matrixIndex] = currentParent;

        if ((nodeFlags[i] & HANIM_PUSH_PARENT_MATRIX) != 0) {
            parentStack.push_back(currentParent);
        }

        currentParent = matrixIndex;
        if ((nodeFlags[i] & HANIM_POP_PARENT_MATRIX) != 0) {
            if (parentStack.empty()) return false;
            currentParent = parentStack.back();
            parentStack.pop_back();
        }
    }

    if (!parentStack.empty()) return false;
    for (std::size_t i = 0; i < matrixCount; ++i) {
        if (parentByMatrixIndex[i] == kUnassigned) return false;
    }
    return true;
}

bool QuaternionFromBasis(
    const Vec3& right,
    const Vec3& up,
    const Vec3& at,
    Quat& rotation) {
    rotation = {};
    if (!IsFinite(right) || !IsFinite(up) || !IsFinite(at)) return false;

    // These vectors are the transformed local +X/+Y/+Z axes respectively.
    const float rightLen = right.x*right.x + right.y*right.y + right.z*right.z;
    const float upLen = up.x*up.x + up.y*up.y + up.z*up.z;
    const float atLen = at.x*at.x + at.y*at.y + at.z*at.z;
    if (rightLen < 0.70f || rightLen > 1.30f ||
        upLen < 0.70f || upLen > 1.30f ||
        atLen < 0.70f || atLen > 1.30f) return false;

    const float dotRU = right.x*up.x + right.y*up.y + right.z*up.z;
    const float dotRA = right.x*at.x + right.y*at.y + right.z*at.z;
    const float dotUA = up.x*at.x + up.y*at.y + up.z*at.z;
    if (std::fabs(dotRU) > 0.25f ||
        std::fabs(dotRA) > 0.25f ||
        std::fabs(dotUA) > 0.25f) return false;

    const float crossX = right.y*up.z - right.z*up.y;
    const float crossY = right.z*up.x - right.x*up.z;
    const float crossZ = right.x*up.y - right.y*up.x;
    if (crossX*at.x + crossY*at.y + crossZ*at.z < 0.50f) return false;

    // Matrix columns: right, up, at.
    const float m00 = right.x, m01 = up.x,   m02 = at.x;
    const float m10 = right.y, m11 = up.y,   m12 = at.y;
    const float m20 = right.z, m21 = up.z,   m22 = at.z;
    Quat q{};
    const float trace = m00 + m11 + m22;

    if (trace > 0.0f) {
        const float s = std::sqrt(trace + 1.0f) * 2.0f;
        if (!std::isfinite(s) || s <= 1.0e-6f) return false;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        const float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
        if (!std::isfinite(s) || s <= 1.0e-6f) return false;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        const float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
        if (!std::isfinite(s) || s <= 1.0e-6f) return false;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        const float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
        if (!std::isfinite(s) || s <= 1.0e-6f) return false;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }

    const float norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (!std::isfinite(norm) || norm <= 1.0e-6f) return false;
    const float inverseNorm = 1.0f / norm;
    rotation = {q.x*inverseNorm, q.y*inverseNorm, q.z*inverseNorm, q.w*inverseNorm};
    return IsFinite(rotation);
}

bool BuildSkeletonPose(
    const std::array<Transform, kGtaSaBoneCount>& source,
    SkeletonPose& output) {
    output = {};
    for (const Transform& transform : source) {
        if (!IsValidTransform(transform)) return false;
    }
    output.sourceBones = source;

    // Source order follows the actual ePedBones tags:
    // torso, right arm (including hand), left arm, then both legs (including feet).
    constexpr std::size_t pelvis1 = 0, pelvis = 1, spine1 = 2;
    constexpr std::size_t upperTorso = 3, neck = 4, head = 5;
    constexpr std::size_t rightClavicle = 6, rightUpperArm = 7;
    constexpr std::size_t rightForeArm = 8, rightWrist = 9, rightHand = 10;
    constexpr std::size_t leftClavicle = 11, leftUpperArm = 12;
    constexpr std::size_t leftForeArm = 13, leftWrist = 14, leftHand = 15;
    constexpr std::size_t leftThigh = 16, leftCalf = 17;
    constexpr std::size_t leftAnkle = 18, leftFoot = 19;
    constexpr std::size_t rightThigh = 20, rightCalf = 21;
    constexpr std::size_t rightAnkle = 22, rightFoot = 23;

    // Preserve the real GTA pelvis and Spine1 pivots. Three synthetic points
    // subdivide the upper torso-to-spine chain for the four physical torso links.
    std::array<Transform, 5> torsoJoints{};
    torsoJoints[0] = Midpoint(source[pelvis1], source[pelvis]);
    torsoJoints[1] = source[spine1];
    torsoJoints[2] = Interpolate(source[spine1], source[upperTorso], 1.0f/3.0f);
    torsoJoints[3] = Interpolate(source[spine1], source[upperTorso], 2.0f/3.0f);
    torsoJoints[4] = source[upperTorso];

    auto& p = output.parts;
    p[0] = source[pelvis1];
    p[1] = Midpoint(source[leftThigh], source[leftCalf]);
    p[2] = Midpoint(source[leftCalf], source[leftAnkle]);
    p[3] = source[leftFoot];
    p[4] = Midpoint(source[rightThigh], source[rightCalf]);
    p[5] = Midpoint(source[rightCalf], source[rightAnkle]);
    p[6] = source[rightFoot];

    p[7] = Midpoint(torsoJoints[0], torsoJoints[1]);
    p[8] = Midpoint(torsoJoints[1], torsoJoints[2]);
    p[9] = Midpoint(torsoJoints[2], torsoJoints[3]);
    p[10] = Midpoint(torsoJoints[3], torsoJoints[4]);
    p[11] = Midpoint(source[neck], source[head]);
    p[12] = source[head];

    p[13] = Midpoint(source[leftClavicle], source[leftUpperArm]);
    p[14] = Midpoint(source[leftUpperArm], source[leftForeArm]);
    p[15] = Midpoint(source[leftForeArm], source[leftWrist]);
    p[16] = source[leftHand];
    p[17] = Midpoint(source[rightClavicle], source[rightUpperArm]);
    p[18] = Midpoint(source[rightUpperArm], source[rightForeArm]);
    p[19] = Midpoint(source[rightForeArm], source[rightWrist]);
    p[20] = source[rightHand];

    std::array<Vec3, kJointCount> jointPositions{};
    jointPositions[0] = source[leftThigh].position;      // left hip
    jointPositions[1] = source[leftCalf].position;       // left knee
    jointPositions[2] = source[leftAnkle].position;      // left ankle
    jointPositions[3] = source[rightThigh].position;     // right hip
    jointPositions[4] = source[rightCalf].position;      // right knee
    jointPositions[5] = source[rightAnkle].position;     // right ankle
    jointPositions[6] = torsoJoints[0].position;         // pelvis / trunk root
    jointPositions[7] = torsoJoints[1].position;         // real Spine1 pivot
    jointPositions[8] = torsoJoints[2].position;
    jointPositions[9] = torsoJoints[3].position;
    jointPositions[10] = source[upperTorso].position;    // upper torso
    jointPositions[11] = source[neck].position;          // neck
    jointPositions[12] = source[leftClavicle].position;
    jointPositions[13] = source[leftUpperArm].position;  // left shoulder
    jointPositions[14] = source[leftForeArm].position;   // left elbow
    jointPositions[15] = source[leftWrist].position;     // left wrist
    jointPositions[16] = source[rightClavicle].position;
    jointPositions[17] = source[rightUpperArm].position; // right shoulder
    jointPositions[18] = source[rightForeArm].position;  // right elbow
    jointPositions[19] = source[rightWrist].position;    // right wrist

    const auto& layout = DefaultJointLayout();
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const JointDefinition& joint = layout[i];
        SkeletonJointAnchor& anchor = output.jointAnchors[i];
        anchor.position = jointPositions[i];
        if (!PointToLocal(anchor.position, p[joint.parent], anchor.parentLocal) ||
            !PointToLocal(anchor.position, p[joint.child], anchor.childLocal)) {
            output = {};
            return false;
        }
        anchor.valid = true;
    }

    output.valid = true;
    return true;
}

namespace {

Vec3 RotatePoint(const Quat& rotation, const Vec3& vector) {
    const Quat q = Normalize(rotation);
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
    return {
        vector.x + 2.0f*(q.w*cross1.x + cross2.x),
        vector.y + 2.0f*(q.w*cross1.y + cross2.y),
        vector.z + 2.0f*(q.w*cross1.z + cross2.z)
    };
}

Vec3 LocalPointToPed(const Vec3& local, const Transform& frame) {
    const Vec3 rotated = RotatePoint(frame.rotation, local);
    return {
        frame.position.x + rotated.x,
        frame.position.y + rotated.y,
        frame.position.z + rotated.z
    };
}

// Keep the geometry profile and joint-anchor lookup in this same private
// namespace; the public controller initializer follows their closing brace.
bool BuildRagdollBoneBaseTransforms(
    const ActiveRagdollController& controller,
    std::array<Transform, kGtaSaBoneCount>& bones) {
    if (!controller.IsFinite()) return false;
    bones = {};
    bones[0] = controller.Part(0).transform;

    const auto jointCentre = [&](std::size_t jointIndex, Vec3& centre) {
        if (jointIndex >= kJointCount) return false;
        const JointDefinition& joint = controller.Joint(jointIndex);
        if (joint.parent >= kPartCount || joint.child >= kPartCount) return false;
        const Vec3 parentPoint = LocalPointToPed(
            joint.parentAnchor, controller.Part(joint.parent).transform);
        const Vec3 childPoint = LocalPointToPed(
            joint.childAnchor, controller.Part(joint.child).transform);
        centre = {
            0.5f*(parentPoint.x + childPoint.x),
            0.5f*(parentPoint.y + childPoint.y),
            0.5f*(parentPoint.z + childPoint.z)
        };
        return IsFinite(centre);
    };
    const auto setJointBone = [&](std::size_t boneIndex,
                                  std::size_t jointIndex,
                                  std::size_t orientationPart) {
        if (boneIndex >= bones.size() || orientationPart >= kPartCount) return false;
        Vec3 centre{};
        if (!jointCentre(jointIndex, centre)) return false;
        bones[boneIndex].position = centre;
        bones[boneIndex].rotation =
            controller.Part(orientationPart).transform.rotation;
        return IsValidTransform(bones[boneIndex]);
    };

    // GTA tag order: pelvis1, pelvis, spine1, upper torso, neck, head;
    // right arm (wrist + hand), left arm (wrist + hand), then both legs
    // (ankle + foot). Terminal hand/foot transforms use the matching sphere.
    if (!setJointBone(1, 6, 7)  ||
        !setJointBone(2, 7, 8)  ||
        !setJointBone(3, 10, 10) ||
        !setJointBone(4, 11, 11)) {
        return false;
    }
    bones[5] = controller.Part(12).transform;

    if (!setJointBone(6, 16, 17) ||
        !setJointBone(7, 17, 18) ||
        !setJointBone(8, 18, 19) ||
        !setJointBone(9, 19, 20)) {
        return false;
    }
    bones[10] = controller.Part(20).transform;

    if (!setJointBone(11, 12, 13) ||
        !setJointBone(12, 13, 14) ||
        !setJointBone(13, 14, 15) ||
        !setJointBone(14, 15, 16)) {
        return false;
    }
    bones[15] = controller.Part(16).transform;

    if (!setJointBone(16, 0, 1) ||
        !setJointBone(17, 1, 2) ||
        !setJointBone(18, 2, 3)) {
        return false;
    }
    bones[19] = controller.Part(3).transform;

    if (!setJointBone(20, 3, 4) ||
        !setJointBone(21, 4, 5) ||
        !setJointBone(22, 5, 6)) {
        return false;
    }
    bones[23] = controller.Part(6).transform;

    for (const Transform& bone : bones) {
        if (!IsValidTransform(bone)) return false;
    }
    return true;
}

struct BodyGeometryProfile {
    float radius;
    float massKg;
    std::int32_t firstJoint;
    std::int32_t secondJoint;
};

// Provisional 67.5 kg human-scale distribution, not measured GTA asset data.
// Two joint IDs define the capsule axis and pivot-to-pivot span in part-local space.
constexpr std::array<BodyGeometryProfile, kPartCount> kBodyGeometryProfiles = {{
    {0.075f, 8.00f,  0,  3},  // pelvis: left hip to right hip
    {0.065f, 7.00f,  0,  1},  // left thigh
    {0.050f, 3.50f,  1,  2},  // left shin
    {0.060f, 1.50f, -1, -1},  // left foot: terminal sphere proxy
    {0.065f, 7.00f,  3,  4},  // right thigh
    {0.050f, 3.50f,  4,  5},  // right shin
    {0.060f, 1.50f, -1, -1},  // right foot: terminal sphere proxy
    {0.050f, 2.50f,  6,  7},  // spine 0
    {0.050f, 2.50f,  7,  8},  // spine 1
    {0.050f, 3.00f,  8,  9},  // spine 2
    {0.075f,12.00f,  9, 10},  // chest
    {0.040f, 1.50f, 10, 11},  // neck
    {0.090f, 5.00f, -1, -1},  // head: terminal sphere proxy
    {0.035f, 0.75f, 12, 13},  // left clavicle segment
    {0.042f, 2.00f, 13, 14},  // left upper arm
    {0.034f, 1.25f, 14, 15},  // left forearm
    {0.040f, 0.50f, -1, -1},  // left hand: terminal sphere proxy
    {0.035f, 0.75f, 16, 17},  // right clavicle segment
    {0.042f, 2.00f, 17, 18},  // right upper arm
    {0.034f, 1.25f, 18, 19},  // right forearm
    {0.040f, 0.50f, -1, -1}   // right hand: terminal sphere proxy
}};

bool GetPartLocalJointAnchor(
    const SkeletonPose& pose,
    const std::array<JointDefinition, kJointCount>& layout,
    std::size_t jointIndex,
    std::size_t partIndex,
    Vec3& output) {
    if (jointIndex >= kJointCount || partIndex >= kPartCount ||
        !pose.jointAnchors[jointIndex].valid) return false;

    const JointDefinition& joint = layout[jointIndex];
    const SkeletonJointAnchor& anchor = pose.jointAnchors[jointIndex];
    if (joint.parent == partIndex) {
        output = anchor.parentLocal;
    } else if (joint.child == partIndex) {
        output = anchor.childLocal;
    } else {
        return false;
    }
    return IsFinite(output);
}

} // namespace

bool InitializeControllerFromSkeletonPose(
    ActiveRagdollController& controller,
    const SkeletonPose& pose,
    SkeletonControllerBindingDiagnostics* diagnostics) {
    SkeletonControllerBindingDiagnostics localDiagnostics{};
    SkeletonControllerBindingDiagnostics& report =
        diagnostics ? *diagnostics : localDiagnostics;
    report = {};

    if (!pose.valid) return false;

    // Build into a temporary controller. A rejected pose must never leave the
    // caller's controller half-initialized.
    ActiveRagdollController candidate;
    candidate.Reset();
    const auto& layout = DefaultJointLayout();

    for (std::size_t i = 0; i < kPartCount; ++i) {
        if (!IsValidTransform(pose.parts[i])) return false;

        const BodyGeometryProfile& profile = kBodyGeometryProfiles[i];
        BodyPart part = candidate.Part(i);
        part.transform = pose.parts[i];
        part.velocity = {};
        part.angularVelocity = {};
        part.mass = profile.massKg;
        part.radius = profile.radius;
        part.halfLength = 0.0f;
        part.capsuleAxisLocal = {1.0f, 0.0f, 0.0f};
        part.enabled = true;

        if (profile.firstJoint >= 0 && profile.secondJoint >= 0) {
            Vec3 firstAnchor{};
            Vec3 secondAnchor{};
            if (!GetPartLocalJointAnchor(
                    pose, layout,
                    static_cast<std::size_t>(profile.firstJoint), i, firstAnchor) ||
                !GetPartLocalJointAnchor(
                    pose, layout,
                    static_cast<std::size_t>(profile.secondJoint), i, secondAnchor)) {
                return false;
            }

            const Vec3 axisDelta{
                secondAnchor.x - firstAnchor.x,
                secondAnchor.y - firstAnchor.y,
                secondAnchor.z - firstAnchor.z
            };
            const float span = Distance(firstAnchor, secondAnchor);
            if (!std::isfinite(span) || span < 0.02f || span > 1.0f) {
                return false;
            }

            part.capsuleAxisLocal = {
                axisDelta.x / span,
                axisDelta.y / span,
                axisDelta.z / span
            };
            part.halfLength = std::max(0.0f, 0.5f * span - part.radius);
            ++report.measuredCapsuleAxisCount;
            if (report.minMeasuredSpan == 0.0f || span < report.minMeasuredSpan) {
                report.minMeasuredSpan = span;
            }
            report.maxMeasuredSpan = std::max(report.maxMeasuredSpan, span);
        } else {
            // No toe/finger/end-of-head joint is sampled yet. Use conservative
            // spheres rather than inventing a terminal capsule direction.
            part.halfLength = 0.0f;
            ++report.terminalSphereProxyCount;
        }

        if (!candidate.SetPart(i, part)) return false;
        ++report.boundPartCount;
        report.totalMassKg += profile.massKg;
    }

    for (std::size_t i = 0; i < kJointCount; ++i) {
        const SkeletonJointAnchor& sourceAnchor = pose.jointAnchors[i];
        if (!sourceAnchor.valid ||
            !IsFinite(sourceAnchor.position) ||
            !IsFinite(sourceAnchor.parentLocal) ||
            !IsFinite(sourceAnchor.childLocal)) {
            return false;
        }

        JointDefinition joint = layout[i];
        joint.parentAnchor = sourceAnchor.parentLocal;
        joint.childAnchor = sourceAnchor.childLocal;
        if (!candidate.SetJoint(i, joint)) return false;
        ++report.boundJointCount;
    }

    candidate.CaptureTargetPose();

    for (std::size_t i = 0; i < kJointCount; ++i) {
        const SkeletonJointAnchor& sourceAnchor = pose.jointAnchors[i];
        const JointDefinition& joint = candidate.Joint(i);
        const Vec3 parentPoint = LocalPointToPed(
            joint.parentAnchor, candidate.Part(joint.parent).transform);
        const Vec3 childPoint = LocalPointToPed(
            joint.childAnchor, candidate.Part(joint.child).transform);

        const float parentError = Distance(parentPoint, sourceAnchor.position);
        const float childError = Distance(childPoint, sourceAnchor.position);
        const float sharedError = Distance(parentPoint, childPoint);
        report.maxAnchorMismatch = std::max(
            report.maxAnchorMismatch,
            std::max(parentError, std::max(childError, sharedError)));
    }

    const bool validCalibration =
        std::isfinite(report.maxAnchorMismatch) &&
        std::fabs(report.totalMassKg - 67.5f) <= 1.0e-3f &&
        report.boundPartCount == kPartCount &&
        report.boundJointCount == kJointCount &&
        report.measuredCapsuleAxisCount == 16 &&
        report.terminalSphereProxyCount == 5 &&
        report.minMeasuredSpan >= 0.02f &&
        report.maxMeasuredSpan <= 1.0f &&
        report.maxAnchorMismatch <= 1.0e-3f &&
        candidate.IsFinite();

    if (!validCalibration) return false;
    controller = candidate;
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

bool CalibrateGtaSaRagdollPose(
    const SkeletonPose& pose,
    const ActiveRagdollController& controller,
    GtaSaRagdollPoseCalibration& calibration) {
    calibration = {};
    if (!pose.valid || !controller.IsFinite()) return false;

    std::array<Transform, kGtaSaBoneCount> baseBones{};
    if (!BuildRagdollBoneBaseTransforms(controller, baseBones)) return false;

    GtaSaRagdollPoseCalibration candidate{};
    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        if (!WorldToLocalTransform(
                pose.sourceBones[i], baseBones[i], candidate.boneLocalOffsets[i])) {
            return false;
        }
    }
    candidate.valid = true;
    calibration = candidate;
    return true;
}

bool BuildGtaSaRagdollPose(
    const ActiveRagdollController& controller,
    const GtaSaRagdollPoseCalibration& calibration,
    std::array<Transform, kGtaSaBoneCount>& output) {
    output = {};
    if (!calibration.valid) return false;

    std::array<Transform, kGtaSaBoneCount> baseBones{};
    if (!BuildRagdollBoneBaseTransforms(controller, baseBones)) return false;

    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        const Transform& base = baseBones[i];
        const Transform& offset = calibration.boneLocalOffsets[i];
        if (!IsValidTransform(base) || !IsValidTransform(offset)) {
            output = {};
            return false;
        }
        const Quat baseRotation = Normalize(base.rotation);
        const Vec3 rotatedOffset = RotatePoint(baseRotation, offset.position);
        output[i].position = {
            base.position.x + rotatedOffset.x,
            base.position.y + rotatedOffset.y,
            base.position.z + rotatedOffset.z
        };
        output[i].rotation = Normalize(
            Multiply(baseRotation, Normalize(offset.rotation)));
        if (!IsValidTransform(output[i])) {
            output = {};
            return false;
        }
    }
    return true;
}

bool BuildHAnimHierarchyPose(
    const SkeletonPose& sourcePose,
    const std::array<Transform, kGtaSaBoneCount>& boneTargets,
    std::array<Transform, kMaxHAnimNodes>& output) {
    output = {};
    if (!sourcePose.valid || sourcePose.hanimNodeCount == 0 ||
        sourcePose.hanimNodeCount > kMaxHAnimNodes) return false;

    std::array<std::int32_t, kMaxHAnimNodes> targetBoneByNode{};
    targetBoneByNode.fill(-1);
    for (std::size_t bone = 0; bone < kGtaSaBoneCount; ++bone) {
        if (!IsValidTransform(boneTargets[bone])) return false;
        std::size_t matches = 0;
        for (std::size_t node = 0; node < sourcePose.hanimNodeCount; ++node) {
            if (sourcePose.hanimNodeTags[node] != kGtaSaBoneTags[bone]) continue;
            targetBoneByNode[node] = static_cast<std::int32_t>(bone);
            ++matches;
        }
        if (matches != 1) return false;
    }

    std::array<std::uint8_t, kMaxHAnimNodes> state{};
    const auto resolve = [&](auto&& self, std::size_t node) -> bool {
        if (node >= sourcePose.hanimNodeCount) return false;
        if (state[node] == 2) return true;
        if (state[node] == 1) return false;

        state[node] = 1;
        const std::int32_t parent = sourcePose.hanimParentIndices[node];
        Transform result{};
        if (parent >= 0) {
            if (static_cast<std::size_t>(parent) >= sourcePose.hanimNodeCount ||
                !self(self, static_cast<std::size_t>(parent))) return false;
            const Transform& parentTransform = output[static_cast<std::size_t>(parent)];
            const Transform& local = sourcePose.hanimLocalTransforms[node];
            if (!IsValidTransform(parentTransform) || !IsValidTransform(local)) return false;
            const Vec3 offset = RotatePoint(
                Normalize(parentTransform.rotation), local.position);
            result.position = {
                parentTransform.position.x + offset.x,
                parentTransform.position.y + offset.y,
                parentTransform.position.z + offset.z
            };
            result.rotation = Normalize(Multiply(
                Normalize(parentTransform.rotation), Normalize(local.rotation)));
        } else if (parent == -1) {
            result = sourcePose.hanimLocalTransforms[node];
        } else {
            return false;
        }

        const std::int32_t targetBone = targetBoneByNode[node];
        if (targetBone >= 0) {
            result = boneTargets[static_cast<std::size_t>(targetBone)];
        }
        if (!IsValidTransform(result)) return false;
        output[node] = result;
        state[node] = 2;
        return true;
    };

    for (std::size_t node = 0; node < sourcePose.hanimNodeCount; ++node) {
        if (!resolve(resolve, node)) {
            output = {};
            return false;
        }
    }
    return true;
}

bool UpdateControllerMuscleTargetsFromSkeletonPose(
    ActiveRagdollController& controller,
    const SkeletonPose& pose,
    float deltaSeconds) {
    if (!pose.valid || !std::isfinite(deltaSeconds) || deltaSeconds < 0.0f) {
        return false;
    }
    for (const Transform& part : pose.parts) {
        if (!IsValidTransform(part)) return false;
    }

    // Validate the complete sample before changing any controller target.
    for (std::size_t i = 0; i < kPartCount; ++i) {
        if (!IsFinite(pose.parts[i].position)) return false;
    }

    const auto& layout = DefaultJointLayout();
    for (std::size_t i = 0; i < kPartCount; ++i) {
        if (!controller.SetPartTargetPosition(
                i, pose.parts[i].position, deltaSeconds)) return false;
    }
    for (std::size_t i = 0; i < kJointCount; ++i) {
        JointDefinition target = controller.Joint(i);
        const Quat parent = Normalize(pose.parts[layout[i].parent].rotation);
        const Quat child = Normalize(pose.parts[layout[i].child].rotation);
        target.targetRelativeRotation =
            Normalize(Multiply(Conjugate(parent), child));
        if (!controller.SetJoint(i, target)) return false;
    }
    return true;
}

const char* GtaSaBoneName(std::int32_t boneTag) {
    switch (boneTag) {
        case BONE_PELVIS1: return "Pelvis1";
        case BONE_PELVIS: return "Pelvis";
        case BONE_SPINE1: return "Spine1";
        case BONE_UPPERTORSO: return "UpperTorso";
        case BONE_NECK: return "Neck";
        case BONE_HEAD: return "Head";
        case BONE_RIGHTUPPERTORSO: return "RightUpperTorso";
        case BONE_RIGHTSHOULDER: return "RightShoulder";
        case BONE_RIGHTELBOW: return "RightElbow";
        case BONE_RIGHTWRIST: return "RightWrist";
        case BONE_RIGHTHAND: return "RightHand";
        case BONE_LEFTUPPERTORSO: return "LeftUpperTorso";
        case BONE_LEFTSHOULDER: return "LeftShoulder";
        case BONE_LEFTELBOW: return "LeftElbow";
        case BONE_LEFTWRIST: return "LeftWrist";
        case BONE_LEFTHAND: return "LeftHand";
        case BONE_LEFTHIP: return "LeftHip";
        case BONE_LEFTKNEE: return "LeftKnee";
        case BONE_LEFTANKLE: return "LeftAnkle";
        case BONE_LEFTFOOT: return "LeftFoot";
        case BONE_RIGHTHIP: return "RightHip";
        case BONE_RIGHTKNEE: return "RightKnee";
        case BONE_RIGHTANKLE: return "RightAnkle";
        case BONE_RIGHTFOOT: return "RightFoot";
        default: return "Unknown";
    }
}

} // namespace newdoll
