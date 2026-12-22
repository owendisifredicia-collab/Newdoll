#include "active_ragdoll.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace newdoll {
namespace {

constexpr float kEpsilon = 1.0e-6f;

Vec3 Add(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
Vec3 Sub(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
Vec3 Mul(const Vec3& v, float s) {
    return {v.x * s, v.y * s, v.z * s};
}
float Dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
Vec3 Cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}
float LengthSquared(const Vec3& v) { return Dot(v, v); }
float Length(const Vec3& v) { return std::sqrt(LengthSquared(v)); }
Vec3 ClampMagnitude(const Vec3& v, float maximum) {
    const float lenSq = LengthSquared(v);
    if (lenSq <= maximum * maximum) return v;
    const float len = std::sqrt(lenSq);
    return len > kEpsilon ? Mul(v, maximum / len) : Vec3{};
}

Quat QuatMul(const Quat& a, const Quat& b) {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}
Quat QuatConjugate(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }
Quat QuatNormalize(const Quat& q) {
    const float n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (n <= kEpsilon || !std::isfinite(n)) return {};
    const float inv = 1.0f / n;
    return {q.x*inv, q.y*inv, q.z*inv, q.w*inv};
}
Vec3 Rotate(const Quat& qIn, const Vec3& v) {
    const Quat q = QuatNormalize(qIn);
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 uv = Cross(u, v);
    const Vec3 uuv = Cross(u, uv);
    return Add(v, Add(Mul(uv, 2.0f*q.w), Mul(uuv, 2.0f)));
}
Vec3 QuatErrorVector(Quat q) {
    q = QuatNormalize(q);
    if (q.w < 0.0f) q = {-q.x, -q.y, -q.z, -q.w};
    const Vec3 imaginary{q.x, q.y, q.z};
    const float sinHalf = Length(imaginary);
    if (sinHalf < kEpsilon) return Mul(imaginary, 2.0f);
    const float angle = 2.0f * std::atan2(sinHalf, std::max(-1.0f, std::min(1.0f, q.w)));
    return Mul(imaginary, angle / sinHalf);
}
float InverseInertiaApprox(const BodyPart& part) {
    const float radius = std::max(0.035f, part.radius);
    const float mass = std::max(0.05f, part.mass);
    const float inertia = 0.4f * mass * radius * radius;
    return 1.0f / std::max(0.0001f, inertia);
}
bool Finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
bool Finite(const Quat& q) {
    return std::isfinite(q.x) && std::isfinite(q.y) &&
           std::isfinite(q.z) && std::isfinite(q.w);
}
bool Finite(const BodyPart& p) {
    return Finite(p.transform.position) && Finite(p.transform.rotation) &&
           Finite(p.velocity) && Finite(p.angularVelocity) &&
           Finite(p.capsuleAxisLocal) &&
           std::isfinite(p.mass) && std::isfinite(p.radius) &&
           std::isfinite(p.halfLength);
}

} // namespace

const char* PartName(std::size_t index) {
    static constexpr const char* names[kPartCount] = {
        "Pelvis",
        "LeftThigh", "LeftShin", "LeftFoot",
        "RightThigh", "RightShin", "RightFoot",
        "Spine0", "Spine1", "Spine2", "Chest",
        "Neck", "Head",
        "LeftClavicle", "LeftUpperArm", "LeftLowerArm", "LeftHand",
        "RightClavicle", "RightUpperArm", "RightLowerArm", "RightHand"
    };
    return index < kPartCount ? names[index] : "Invalid";
}

const std::array<JointDefinition, kJointCount>& DefaultJointLayout() {
    static const std::array<JointDefinition, kJointCount> layout = [] {
        std::array<JointDefinition, kJointCount> result{};
        const std::uint8_t links[kJointCount][2] = {
            {0,1}, {1,2}, {2,3},
            {0,4}, {4,5}, {5,6},
            {0,7}, {7,8}, {8,9}, {9,10},
            {10,11}, {11,12},
            {10,13}, {13,14}, {14,15}, {15,16},
            {10,17}, {17,18}, {18,19}, {19,20}
        };
        for (std::size_t i = 0; i < kJointCount; ++i) {
            result[i].parent = links[i][0];
            result[i].child = links[i][1];
            result[i].stiffness = 90.0f;
            result[i].damping = 9.0f;
            result[i].maxTorque = 180.0f;
            result[i].maxAnchorCorrection = 0.22f;
        }
        return result;
    }();
    return layout;
}

ActiveRagdollController::ActiveRagdollController() {
    Reset();
}

void ActiveRagdollController::Reset() {
    parts_ = {};
    joints_ = DefaultJointLayout();
    capturedTargets_ = {};
    settings_ = {};
    accumulator_ = 0.0f;

    // Safe neutral defaults. The GTA SA adapter must replace these with
    // transforms sampled from the ped's live animation before activation.
    for (std::size_t i = 0; i < kPartCount; ++i) {
        parts_[i].mass = (i == 0) ? 10.0f : 2.0f;
        parts_[i].radius = 0.095f;
        parts_[i].halfLength = 0.12f;
        parts_[i].transform.position = {0.0f, 0.0f, 1.0f};
    }
    CaptureTargetPose();
}

bool ActiveRagdollController::SetPart(std::size_t index, const BodyPart& part) {
    if (index >= kPartCount || !Finite(part) || part.mass <= 0.0f ||
        part.radius <= 0.0f || part.halfLength < 0.0f) return false;
    const float axisLength = Length(part.capsuleAxisLocal);
    if (!std::isfinite(axisLength) || axisLength <= kEpsilon) return false;

    parts_[index] = part;
    parts_[index].transform.rotation = QuatNormalize(part.transform.rotation);
    parts_[index].capsuleAxisLocal =
        Mul(part.capsuleAxisLocal, 1.0f / axisLength);
    return true;
}

bool ActiveRagdollController::SetJoint(std::size_t index, const JointDefinition& joint) {
    if (index >= kJointCount || joint.parent >= kPartCount ||
        joint.child >= kPartCount || joint.parent == joint.child ||
        !Finite(joint.parentAnchor) || !Finite(joint.childAnchor) ||
        !Finite(joint.targetRelativeRotation) ||
        !std::isfinite(joint.stiffness) || !std::isfinite(joint.damping) ||
        !std::isfinite(joint.maxTorque) || joint.stiffness < 0.0f ||
        joint.damping < 0.0f || joint.maxTorque < 0.0f) return false;
    joints_[index] = joint;
    joints_[index].targetRelativeRotation = QuatNormalize(joint.targetRelativeRotation);
    capturedTargets_[index] = joints_[index].targetRelativeRotation;
    return true;
}

void ActiveRagdollController::SetSettings(const ControllerSettings& settings) {
    settings_ = settings;
    settings_.maxFrameDelta = std::max(kFixedStep, std::min(0.25f, settings_.maxFrameDelta));
    settings_.maxSubsteps = std::max<std::uint32_t>(1, std::min<std::uint32_t>(8, settings_.maxSubsteps));
    settings_.groundFriction = std::max(0.0f, std::min(1.0f, settings_.groundFriction));
    settings_.groundRestitution = std::max(0.0f, std::min(1.0f, settings_.groundRestitution));
}

const BodyPart& ActiveRagdollController::Part(std::size_t index) const {
    static const BodyPart invalid{};
    return index < kPartCount ? parts_[index] : invalid;
}

BodyPart& ActiveRagdollController::MutablePart(std::size_t index) {
    static BodyPart invalid{};
    return index < kPartCount ? parts_[index] : invalid;
}

const JointDefinition& ActiveRagdollController::Joint(std::size_t index) const {
    static const JointDefinition invalid{};
    return index < kJointCount ? joints_[index] : invalid;
}

void ActiveRagdollController::CaptureTargetPose() {
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const JointDefinition& joint = joints_[i];
        const Quat parent = QuatNormalize(parts_[joint.parent].transform.rotation);
        const Quat child = QuatNormalize(parts_[joint.child].transform.rotation);
        joints_[i].targetRelativeRotation =
            QuatNormalize(QuatMul(QuatConjugate(parent), child));
        capturedTargets_[i] = joints_[i].targetRelativeRotation;
    }
}

bool ActiveRagdollController::ApplyImpulse(std::size_t partIndex, const Vec3& impulse) {
    if (partIndex >= kPartCount || !Finite(impulse) || !parts_[partIndex].enabled) return false;
    const float mass = std::max(0.05f, parts_[partIndex].mass);
    parts_[partIndex].velocity = Add(parts_[partIndex].velocity, Mul(impulse, 1.0f / mass));
    return Finite(parts_[partIndex]);
}

bool ActiveRagdollController::Step(float frameDelta, StepStats* outputStats) {
    if (!std::isfinite(frameDelta) || frameDelta < 0.0f) return false;

    StepStats local{};
    const float accepted = std::min(frameDelta, settings_.maxFrameDelta);
    accumulator_ += accepted;
    const float maxAccumulated = kFixedStep * static_cast<float>(settings_.maxSubsteps);
    accumulator_ = std::min(accumulator_, maxAccumulated);

    while (accumulator_ + kEpsilon >= kFixedStep &&
           local.substeps < settings_.maxSubsteps) {
        FixedStep(local);
        accumulator_ -= kFixedStep;
        ++local.substeps;
    }

    local.finite = IsFinite();
    if (outputStats) *outputStats = local;
    return local.finite;
}

void ActiveRagdollController::FixedStep(StepStats& stats) {
    if (settings_.muscleMotors) ApplyMuscleMotors();
    IntegrateBodies();
    SolveJointAnchors(stats);
    if (settings_.groundCollision) SolveGroundContacts(stats);
}

void ActiveRagdollController::ApplyMuscleMotors() {
    for (const JointDefinition& joint : joints_) {
        BodyPart& parent = parts_[joint.parent];
        BodyPart& child = parts_[joint.child];
        if (!parent.enabled || !child.enabled) continue;

        const Quat parentRotation = QuatNormalize(parent.transform.rotation);
        const Quat childRotation = QuatNormalize(child.transform.rotation);
        const Quat currentRelative =
            QuatNormalize(QuatMul(QuatConjugate(parentRotation), childRotation));
        Quat error = QuatNormalize(QuatMul(joint.targetRelativeRotation,
                                            QuatConjugate(currentRelative)));
        Vec3 errorLocal = QuatErrorVector(error);
        Vec3 errorWorld = Rotate(parentRotation, errorLocal);
        const Vec3 relativeAngularVelocity = Sub(child.angularVelocity, parent.angularVelocity);

        Vec3 torque = Sub(Mul(errorWorld, joint.stiffness),
                          Mul(relativeAngularVelocity, joint.damping));
        torque = ClampMagnitude(torque, joint.maxTorque);

        const float parentInvI = InverseInertiaApprox(parent);
        const float childInvI = InverseInertiaApprox(child);
        parent.angularVelocity = Sub(parent.angularVelocity, Mul(torque, parentInvI * kFixedStep));
        child.angularVelocity = Add(child.angularVelocity, Mul(torque, childInvI * kFixedStep));
    }
}

void ActiveRagdollController::IntegrateBodies() {
    for (BodyPart& part : parts_) {
        if (!part.enabled) continue;
        const float invMass = 1.0f / std::max(0.05f, part.mass);
        part.velocity = Add(part.velocity, Mul(settings_.gravity, kFixedStep));
        part.velocity = Mul(part.velocity, std::max(0.0f, 1.0f - settings_.linearDamping));
        part.angularVelocity = Mul(part.angularVelocity,
                                   std::max(0.0f, 1.0f - settings_.angularDamping));
        part.transform.position = Add(part.transform.position,
                                      Mul(part.velocity, kFixedStep));

        const Vec3 omega = part.angularVelocity;
        const Quat spin{omega.x, omega.y, omega.z, 0.0f};
        const Quat derivative = QuatMul(spin, part.transform.rotation);
        Quat next{
            part.transform.rotation.x + 0.5f * derivative.x * kFixedStep,
            part.transform.rotation.y + 0.5f * derivative.y * kFixedStep,
            part.transform.rotation.z + 0.5f * derivative.z * kFixedStep,
            part.transform.rotation.w + 0.5f * derivative.w * kFixedStep
        };
        part.transform.rotation = QuatNormalize(next);
        (void)invMass;
    }
}

void ActiveRagdollController::SolveJointAnchors(StepStats& stats) {
    for (const JointDefinition& joint : joints_) {
        BodyPart& parent = parts_[joint.parent];
        BodyPart& child = parts_[joint.child];
        if (!parent.enabled || !child.enabled) continue;

        const Vec3 parentPoint = Add(parent.transform.position,
                                     Rotate(parent.transform.rotation, joint.parentAnchor));
        const Vec3 childPoint = Add(child.transform.position,
                                    Rotate(child.transform.rotation, joint.childAnchor));
        Vec3 error = Sub(childPoint, parentPoint);
        const float errorLength = Length(error);
        if (errorLength > joint.maxAnchorCorrection && joint.maxAnchorCorrection > 0.0f) {
            error = Mul(error, joint.maxAnchorCorrection / errorLength);
            ++stats.clampedAnchors;
        }

        const float invParent = 1.0f / std::max(0.05f, parent.mass);
        const float invChild = 1.0f / std::max(0.05f, child.mass);
        const float invTotal = invParent + invChild;
        if (invTotal <= kEpsilon) continue;

        parent.transform.position = Add(parent.transform.position,
                                         Mul(error, invParent / invTotal));
        child.transform.position = Sub(child.transform.position,
                                        Mul(error, invChild / invTotal));

        const Vec3 relativeVelocity = Sub(child.velocity, parent.velocity);
        const Vec3 correctionVelocity = Mul(relativeVelocity, 0.12f);
        parent.velocity = Add(parent.velocity,
                              Mul(correctionVelocity, invParent / invTotal));
        child.velocity = Sub(child.velocity,
                             Mul(correctionVelocity, invChild / invTotal));
    }
}

void ActiveRagdollController::SolveGroundContacts(StepStats& stats) {
    for (BodyPart& part : parts_) {
        if (!part.enabled) continue;
        const Vec3 capsuleAxis = Rotate(
            part.transform.rotation, part.capsuleAxisLocal);
        const float verticalExtent =
            part.radius + part.halfLength * std::fabs(capsuleAxis.z);
        const float bottom = part.transform.position.z - verticalExtent;
        const float penetration = settings_.groundHeight - bottom;
        if (penetration <= 0.0f) continue;

        part.transform.position.z += penetration;
        if (part.velocity.z < 0.0f) {
            part.velocity.z = -part.velocity.z * settings_.groundRestitution;
        }
        const float frictionScale = 1.0f - settings_.groundFriction * 0.08f;
        part.velocity.x *= frictionScale;
        part.velocity.y *= frictionScale;
        ++stats.groundContacts;
    }
}

bool ActiveRagdollController::IsFinite() const {
    for (const BodyPart& part : parts_) {
        if (!Finite(part)) return false;
    }
    for (const JointDefinition& joint : joints_) {
        if (!Finite(joint.parentAnchor) || !Finite(joint.childAnchor) ||
            !Finite(joint.targetRelativeRotation)) return false;
    }
    return true;
}

bool ActiveRagdollController::SelfTest() {
    ActiveRagdollController controller;
    ControllerSettings settings{};
    settings.groundCollision = true;
    settings.muscleMotors = true;
    controller.SetSettings(settings);

    for (std::size_t i = 0; i < kPartCount; ++i) {
        BodyPart part{};
        part.mass = (i == 0) ? 12.0f : 2.5f;
        part.radius = 0.08f;
        part.halfLength = 0.12f;
        part.transform.position = {0.0f, 0.0f, 1.2f + 0.03f * static_cast<float>(i)};
        part.transform.rotation = {};
        if (!controller.SetPart(i, part)) return false;
    }
    controller.CaptureTargetPose();
    if (!controller.ApplyImpulse(0, {0.0f, 2.0f, 0.0f})) return false;

    StepStats stats{};
    for (int i = 0; i < 240; ++i) {
        if (!controller.Step(kFixedStep, &stats)) return false;
        if (!controller.IsFinite()) return false;
    }
    return stats.finite;
}

} // namespace newdoll
