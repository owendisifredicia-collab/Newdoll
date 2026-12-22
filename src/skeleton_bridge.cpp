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

    // Source index lookup follows kGtaSaBoneTags.
    constexpr std::size_t pelvis = 0, spine = 1, spine1 = 2, neck = 3, head = 4;
    constexpr std::size_t rightClavicle = 5, rightUpperArm = 6, rightForeArm = 7;
    constexpr std::size_t rightHand = 8, leftClavicle = 9, leftUpperArm = 10;
    constexpr std::size_t leftForeArm = 11, leftHand = 12, leftThigh = 13;
    constexpr std::size_t leftCalf = 14, leftFoot = 15, rightThigh = 16;
    constexpr std::size_t rightCalf = 17, rightFoot = 18;

    // GTA SA HAnim transforms are treated as joint/pivot origins, not body
    // centres. Build the 21 controller segments between those shared pivots.
    const Transform torsoStart = Midpoint(source[pelvis], source[spine]);
    std::array<Transform, 5> torsoJoints{};
    for (std::size_t i = 0; i < torsoJoints.size(); ++i) {
        if (!SampleTorsoCurve(
                torsoStart, source[spine1], source[neck],
                static_cast<float>(i) / 4.0f, torsoJoints[i])) {
            output = {};
            return false;
        }
    }

    auto& p = output.parts;
    p[0] = source[pelvis];
    p[1] = Midpoint(source[leftThigh], source[leftCalf]);
    p[2] = Midpoint(source[leftCalf], source[leftFoot]);
    p[3] = source[leftFoot]; // ankle pivot; toe endpoint is not sampled
    p[4] = Midpoint(source[rightThigh], source[rightCalf]);
    p[5] = Midpoint(source[rightCalf], source[rightFoot]);
    p[6] = source[rightFoot]; // ankle pivot; toe endpoint is not sampled

    // Four arc-length torso segment centres: Spine0, Spine1, Spine2, Chest.
    p[7] = Interpolate(torsoJoints[0], torsoJoints[1], 0.5f);
    p[8] = Interpolate(torsoJoints[1], torsoJoints[2], 0.5f);
    p[9] = Interpolate(torsoJoints[2], torsoJoints[3], 0.5f);
    p[10] = Interpolate(torsoJoints[3], torsoJoints[4], 0.5f);
    p[11] = Midpoint(source[neck], source[head]);
    p[12] = source[head];

    p[13] = Midpoint(source[leftClavicle], source[leftUpperArm]);
    p[14] = Midpoint(source[leftUpperArm], source[leftForeArm]);
    p[15] = Midpoint(source[leftForeArm], source[leftHand]);
    p[16] = source[leftHand]; // wrist pivot; hand end is not sampled
    p[17] = Midpoint(source[rightClavicle], source[rightUpperArm]);
    p[18] = Midpoint(source[rightUpperArm], source[rightForeArm]);
    p[19] = Midpoint(source[rightForeArm], source[rightHand]);
    p[20] = source[rightHand]; // wrist pivot; hand end is not sampled

    // These 20 points follow DefaultJointLayout()'s canonical link order.
    std::array<Vec3, kJointCount> jointPositions{};
    jointPositions[0] = source[leftThigh].position;       // left hip
    jointPositions[1] = source[leftCalf].position;        // left knee
    jointPositions[2] = source[leftFoot].position;        // left ankle
    jointPositions[3] = source[rightThigh].position;      // right hip
    jointPositions[4] = source[rightCalf].position;       // right knee
    jointPositions[5] = source[rightFoot].position;       // right ankle
    jointPositions[6] = torsoJoints[0].position;          // pelvis / trunk root
    jointPositions[7] = torsoJoints[1].position;
    jointPositions[8] = torsoJoints[2].position;
    jointPositions[9] = torsoJoints[3].position;
    jointPositions[10] = torsoJoints[4].position;         // neck / chest root
    jointPositions[11] = source[head].position;           // head pivot
    jointPositions[12] = source[leftClavicle].position;   // left clavicle root
    jointPositions[13] = source[leftUpperArm].position;   // left shoulder
    jointPositions[14] = source[leftForeArm].position;    // left elbow
    jointPositions[15] = source[leftHand].position;       // left wrist
    jointPositions[16] = source[rightClavicle].position;  // right clavicle root
    jointPositions[17] = source[rightUpperArm].position;  // right shoulder
    jointPositions[18] = source[rightForeArm].position;   // right elbow
    jointPositions[19] = source[rightHand].position;      // right wrist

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

    // Reset removes any previous motion/state. Preserve the controller's
    // established physical defaults, replacing only sampled transforms.
    controller.Reset();
    for (std::size_t i = 0; i < kPartCount; ++i) {
        if (!IsValidTransform(pose.parts[i])) return false;

        BodyPart part = controller.Part(i);
        part.transform = pose.parts[i];
        part.velocity = {};
        part.angularVelocity = {};
        part.enabled = true;
        if (!controller.SetPart(i, part)) return false;
        ++report.boundPartCount;
    }

    const auto& layout = DefaultJointLayout();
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
        if (!controller.SetJoint(i, joint)) return false;
        ++report.boundJointCount;
    }

    // Snapshot this sampled animation pose as the controller's initial
    // muscle target. This is calibration state, not a finalized bind pose.
    controller.CaptureTargetPose();

    for (std::size_t i = 0; i < kJointCount; ++i) {
        const SkeletonJointAnchor& sourceAnchor = pose.jointAnchors[i];
        const JointDefinition& joint = controller.Joint(i);
        const Vec3 parentPoint = LocalPointToPed(
            joint.parentAnchor, controller.Part(joint.parent).transform);
        const Vec3 childPoint = LocalPointToPed(
            joint.childAnchor, controller.Part(joint.child).transform);

        const float parentError = Distance(parentPoint, sourceAnchor.position);
        const float childError = Distance(childPoint, sourceAnchor.position);
        const float sharedError = Distance(parentPoint, childPoint);
        report.maxAnchorMismatch = std::max(
            report.maxAnchorMismatch,
            std::max(parentError, std::max(childError, sharedError)));
    }

    return std::isfinite(report.maxAnchorMismatch) &&
           report.boundPartCount == kPartCount &&
           report.boundJointCount == kJointCount &&
           report.maxAnchorMismatch <= 1.0e-3f;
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

const char* GtaSaBoneName(std::int32_t boneTag) {
    switch (boneTag) {
        case BONE_PELVIS: return "Pelvis";
        case BONE_SPINE: return "Spine";
        case BONE_SPINE1: return "Spine1";
        case BONE_NECK: return "Neck";
        case BONE_HEAD: return "Head";
        case BONE_R_CLAVICLE: return "RightClavicle";
        case BONE_R_UPPER_ARM: return "RightUpperArm";
        case BONE_R_FORE_ARM: return "RightForearm";
        case BONE_R_HAND: return "RightHand";
        case BONE_L_CLAVICLE: return "LeftClavicle";
        case BONE_L_UPPER_ARM: return "LeftUpperArm";
        case BONE_L_FORE_ARM: return "LeftForearm";
        case BONE_L_HAND: return "LeftHand";
        case BONE_L_THIGH: return "LeftThigh";
        case BONE_L_CALF: return "LeftCalf";
        case BONE_L_FOOT: return "LeftFoot";
        case BONE_R_THIGH: return "RightThigh";
        case BONE_R_CALF: return "RightCalf";
        case BONE_R_FOOT: return "RightFoot";
        default: return "Unknown";
    }
}

} // namespace newdoll
