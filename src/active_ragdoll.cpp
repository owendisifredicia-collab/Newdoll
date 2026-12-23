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
float Clamp01(float value) {
    return std::max(0.0f, std::min(1.0f, value));
}

// Finds the closest points on two finite capsule centre-line segments.
// Degenerate segments naturally cover sphere proxies.
void ClosestPointsOnSegments(
    const Vec3& p1, const Vec3& q1,
    const Vec3& p2, const Vec3& q2,
    Vec3& closest1, Vec3& closest2) {
    const Vec3 d1 = Sub(q1, p1);
    const Vec3 d2 = Sub(q2, p2);
    const Vec3 r = Sub(p1, p2);
    const float a = Dot(d1, d1);
    const float e = Dot(d2, d2);
    const float f = Dot(d2, r);
    float s = 0.0f;
    float t = 0.0f;

    if (a <= kEpsilon && e <= kEpsilon) {
        s = 0.0f;
        t = 0.0f;
    } else if (a <= kEpsilon) {
        s = 0.0f;
        t = Clamp01(f / e);
    } else {
        const float c = Dot(d1, r);
        if (e <= kEpsilon) {
            t = 0.0f;
            s = Clamp01(-c / a);
        } else {
            const float b = Dot(d1, d2);
            const float denominator = a * e - b * b;
            s = denominator > kEpsilon
                ? Clamp01((b * f - c * e) / denominator)
                : 0.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = Clamp01(-c / a);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = Clamp01((b - c) / a);
            }
        }
    }

    closest1 = Add(p1, Mul(d1, s));
    closest2 = Add(p2, Mul(d2, t));
}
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
    const float length = 2.0f * std::max(0.0f, part.halfLength);
    // Isotropic transverse-axis approximation for a capsule/rod. The old
    // sphere-only estimate ignored segment length and exaggerated limb spin.
    const float inertia = mass *
        (length * length / 12.0f + 0.4f * radius * radius);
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

using CollisionIgnoreMatrix =
    std::array<std::array<bool, kPartCount>, kPartCount>;

CollisionIgnoreMatrix BuildCollisionIgnoreMatrix(
    const std::array<BodyPart, kPartCount>& parts,
    const std::array<JointDefinition, kJointCount>& joints) {
    bool connected[kPartCount][kPartCount] = {};
    for (const JointDefinition& joint : joints) {
        connected[joint.parent][joint.child] = true;
        connected[joint.child][joint.parent] = true;
    }

    CollisionIgnoreMatrix ignored{};
    for (std::size_t i = 0; i < kPartCount; ++i) {
        for (std::size_t j = i + 1; j < kPartCount; ++j) {
            // Opposing lower-leg/foot proxies overlap during ordinary gait
            // and push the animation-tracking feet away from their targets.
            // Keep shin-to-shin contact, but ignore distal cross-leg pairs:
            // LeftShin/RightFoot, LeftFoot/RightShin, LeftFoot/RightFoot.
            const bool opposingDistalLegs =
                (i == 2 && j == 6) ||
                (i == 3 && (j == 5 || j == 6));
            ignored[i][j] = connected[i][j] ||
                (i == 9 && j == 12) || opposingDistalLegs;
            if (ignored[i][j]) continue;
            for (std::size_t middle = 0; middle < kPartCount; ++middle) {
                if (parts[middle].enabled &&
                    connected[i][middle] && connected[middle][j]) {
                    ignored[i][j] = true;
                    break;
                }
            }
        }
    }
    return ignored;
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
            result[i].stiffness = 36.0f;
            result[i].damping = 12.0f;
            result[i].maxAngularAcceleration = 70.0f;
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
        targetPositions_[i] = parts_[i].transform.position;
        targetGoalPositions_[i] = parts_[i].transform.position;
        targetVelocities_[i] = {};
        requestedTargetSpeeds_[i] = 0.0f;
        targetInterpolationRemaining_[i] = 0.0f;
        targetSpeedClamped_[i] = false;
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
    targetPositions_[index] = parts_[index].transform.position;
    targetGoalPositions_[index] = parts_[index].transform.position;
    targetVelocities_[index] = {};
    requestedTargetSpeeds_[index] = 0.0f;
    targetInterpolationRemaining_[index] = 0.0f;
    targetSpeedClamped_[index] = false;
    return true;
}

bool ActiveRagdollController::SetPartTargetPosition(
    std::size_t index, const Vec3& position, float deltaSeconds) {
    if (index >= kPartCount || !Finite(position) ||
        !std::isfinite(deltaSeconds) || deltaSeconds < 0.0f) return false;

    Vec3 velocity{};
    if (deltaSeconds > kEpsilon) {
        velocity = Mul(Sub(position, targetPositions_[index]), 1.0f / deltaSeconds);
        const float requestedSpeed = Length(velocity);
        requestedTargetSpeeds_[index] = requestedSpeed;
        targetSpeedClamped_[index] = requestedSpeed > 60.0f;
        velocity = ClampMagnitude(velocity, 60.0f);
        targetGoalPositions_[index] = position;
        targetVelocities_[index] = velocity;
        targetInterpolationRemaining_[index] = deltaSeconds;
    } else {
        // With no elapsed render time there is no interval to interpolate.
        // Move the sample target directly, without injecting an impulse.
        targetPositions_[index] = position;
        targetGoalPositions_[index] = position;
        targetVelocities_[index] = {};
        requestedTargetSpeeds_[index] = 0.0f;
        targetSpeedClamped_[index] = false;
        targetInterpolationRemaining_[index] = 0.0f;
    }
    return true;
}

bool ActiveRagdollController::SetJoint(std::size_t index, const JointDefinition& joint) {
    if (index >= kJointCount || joint.parent >= kPartCount ||
        joint.child >= kPartCount || joint.parent == joint.child ||
        !Finite(joint.parentAnchor) || !Finite(joint.childAnchor) ||
        !Finite(joint.targetRelativeRotation) ||
        !std::isfinite(joint.stiffness) || !std::isfinite(joint.damping) ||
        !std::isfinite(joint.maxAngularAcceleration) || joint.stiffness < 0.0f ||
        joint.damping < 0.0f || joint.maxAngularAcceleration < 0.0f) return false;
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
    settings_.bodyRestitution = std::max(0.0f, std::min(1.0f, settings_.bodyRestitution));
    settings_.bodyFriction = std::max(0.0f, std::min(1.0f, settings_.bodyFriction));
    settings_.positionMuscleStiffness = std::max(0.0f, settings_.positionMuscleStiffness);
    settings_.positionMuscleDamping = std::max(0.0f, settings_.positionMuscleDamping);
    settings_.maxPositionAcceleration = std::max(0.0f, settings_.maxPositionAcceleration);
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
    AdvancePositionTargets(stats);
    if (settings_.muscleMotors) {
        ApplyPositionMuscles(stats);
        ApplyMuscleMotors();
    }
    IntegrateBodies();

    // Joint anchors and self-collision can push against each other. Three
    // coupled passes keep collision correction from leaving a large residual
    // joint error at the end of the same fixed step without a heavy solver.
    constexpr std::uint32_t kConstraintIterations = 3;
    for (std::uint32_t iteration = 0; iteration < kConstraintIterations; ++iteration) {
        SolveJointAnchors(stats);
        if (settings_.bodyCollision) SolveBodyContacts(stats);
    }
    if (settings_.groundCollision) SolveGroundContacts(stats);

    // Report the residual after all constraints, rather than the largest
    // pre-correction error encountered during an earlier solver iteration.
    float finalMaxJointError = 0.0f;
    std::uint32_t finalWorstJoint = static_cast<std::uint32_t>(kJointCount);
    for (std::size_t jointIndex = 0; jointIndex < kJointCount; ++jointIndex) {
        const JointDefinition& joint = joints_[jointIndex];
        const BodyPart& parent = parts_[joint.parent];
        const BodyPart& child = parts_[joint.child];
        if (!parent.enabled || !child.enabled) continue;

        const Vec3 parentPoint = Add(parent.transform.position,
                                     Rotate(parent.transform.rotation, joint.parentAnchor));
        const Vec3 childPoint = Add(child.transform.position,
                                    Rotate(child.transform.rotation, joint.childAnchor));
        const float errorLength = Length(Sub(childPoint, parentPoint));
        if (std::isfinite(errorLength) && errorLength > finalMaxJointError) {
            finalMaxJointError = errorLength;
            finalWorstJoint = static_cast<std::uint32_t>(jointIndex);
        }
    }
    // StepStats aggregates multiple fixed substeps; retain the worst final
    // residual across those substeps instead of overwriting an earlier peak.
    if (finalMaxJointError > stats.maxJointAnchorError) {
        stats.maxJointAnchorError = finalMaxJointError;
        stats.worstJointIndex = finalWorstJoint;
    }
    for (std::size_t i = 0; i < kPartCount; ++i) {
        if (!parts_[i].enabled) continue;
        const float targetError = Length(Sub(targetPositions_[i], parts_[i].transform.position));
        const float interpolationError = Length(
            Sub(targetGoalPositions_[i], targetPositions_[i]));
        if (targetError > stats.maxTargetPositionError) {
            stats.maxTargetPositionError = targetError;
            stats.worstTargetPositionPartIndex = static_cast<std::uint32_t>(i);
        }
        if (interpolationError > stats.maxTargetInterpolationError) {
            stats.maxTargetInterpolationError = interpolationError;
            stats.worstTargetInterpolationPartIndex = static_cast<std::uint32_t>(i);
        }
    }
    if (settings_.bodyCollision) MeasureBodyContactResidual(stats);
}

void ActiveRagdollController::AdvancePositionTargets(StepStats& stats) {
    for (std::size_t i = 0; i < kPartCount; ++i) {
        stats.maxRequestedTargetSpeed = std::max(
            stats.maxRequestedTargetSpeed, requestedTargetSpeeds_[i]);
        if (targetSpeedClamped_[i] && targetInterpolationRemaining_[i] > 0.0f) {
            ++stats.targetSpeedClampEvents;
        }
        const Vec3 remaining = Sub(targetGoalPositions_[i], targetPositions_[i]);
        const float distance = Length(remaining);
        if (distance <= kEpsilon) {
            // Keep feed-forward velocity through the sampled interval; stop it
            // only on a later step after that interval has elapsed.
            if (targetInterpolationRemaining_[i] <= kEpsilon) {
                targetVelocities_[i] = {};
            }
        } else {
            const float speed = Length(targetVelocities_[i]);
            if (speed > kEpsilon) {
                const float stepDistance = speed * kFixedStep;
                if (distance <= stepDistance) {
                    targetPositions_[i] = targetGoalPositions_[i];
                } else {
                    targetPositions_[i] = Add(
                        targetPositions_[i], Mul(targetVelocities_[i], kFixedStep));
                }
            }
        }

        targetInterpolationRemaining_[i] = std::max(
            0.0f, targetInterpolationRemaining_[i] - kFixedStep);
    }
}

void ActiveRagdollController::ApplyPositionMuscles(StepStats& stats) {
    for (std::size_t i = 0; i < kPartCount; ++i) {
        BodyPart& part = parts_[i];
        if (!part.enabled) continue;

        const Vec3 positionError = Sub(targetPositions_[i], part.transform.position);
        const Vec3 velocityError = Sub(targetVelocities_[i], part.velocity);
        Vec3 acceleration = Add(
            Mul(positionError, settings_.positionMuscleStiffness),
            Mul(velocityError, settings_.positionMuscleDamping));
        const float requestedAcceleration = Length(acceleration);
        if (requestedAcceleration > stats.maxRequestedPositionAcceleration) {
            stats.maxRequestedPositionAcceleration = requestedAcceleration;
            stats.worstPositionAccelerationPartIndex = static_cast<std::uint32_t>(i);
        }
        if (requestedAcceleration > settings_.maxPositionAcceleration) {
            ++stats.positionAccelerationClampEvents;
        }
        acceleration = ClampMagnitude(acceleration, settings_.maxPositionAcceleration);
        part.velocity = Add(part.velocity, Mul(acceleration, kFixedStep));
    }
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

        Vec3 relativeAngularAcceleration = Sub(
            Mul(errorWorld, joint.stiffness),
            Mul(relativeAngularVelocity, joint.damping));
        relativeAngularAcceleration = ClampMagnitude(
            relativeAngularAcceleration, joint.maxAngularAcceleration);

        const float parentInvI = InverseInertiaApprox(parent);
        const float childInvI = InverseInertiaApprox(child);
        const float totalInvI = parentInvI + childInvI;
        if (totalInvI <= kEpsilon) continue;

        // Apply the requested relative angular acceleration once, distributed
        // by inverse inertia. Do not multiply a PD acceleration by inverse
        // inertia a second time (the old torque-style path over-spun limbs).
        parent.angularVelocity = Sub(
            parent.angularVelocity,
            Mul(relativeAngularAcceleration, parentInvI / totalInvI * kFixedStep));
        child.angularVelocity = Add(
            child.angularVelocity,
            Mul(relativeAngularAcceleration, childInvI / totalInvI * kFixedStep));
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
    for (std::size_t jointIndex = 0; jointIndex < kJointCount; ++jointIndex) {
        const JointDefinition& joint = joints_[jointIndex];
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

void ActiveRagdollController::SolveBodyContacts(StepStats& stats) {
    constexpr float kContactSlop = 0.001f;
    constexpr float kPositionCorrectionPercent = 0.80f;
    constexpr float kMaxPositionCorrectionPerPass = 0.05f;

    // Exclude direct/two-hop neighbours plus the known Spine2/Head proxy
    // overlap at the short upper-torso chain.
    const CollisionIgnoreMatrix ignorePair =
        BuildCollisionIgnoreMatrix(parts_, joints_);

    for (std::size_t i = 0; i < kPartCount; ++i) {
        BodyPart& a = parts_[i];
        if (!a.enabled) continue;

        for (std::size_t j = i + 1; j < kPartCount; ++j) {
            BodyPart& b = parts_[j];
            if (!b.enabled || ignorePair[i][j]) continue;

            ++stats.bodyPairsTested;

            const float inverseMassA = 1.0f / std::max(0.05f, a.mass);
            const float inverseMassB = 1.0f / std::max(0.05f, b.mass);
            const float inverseMassTotal = inverseMassA + inverseMassB;
            if (inverseMassTotal <= kEpsilon) continue;

            // Two small positional passes reduce residual overlap without
            // applying a large one-frame teleport to deeply intersecting parts.
            for (int pass = 0; pass < 2; ++pass) {
                const Vec3 axisA = Rotate(a.transform.rotation, a.capsuleAxisLocal);
                const Vec3 axisB = Rotate(b.transform.rotation, b.capsuleAxisLocal);
                const Vec3 a0 = Sub(a.transform.position, Mul(axisA, a.halfLength));
                const Vec3 a1 = Add(a.transform.position, Mul(axisA, a.halfLength));
                const Vec3 b0 = Sub(b.transform.position, Mul(axisB, b.halfLength));
                const Vec3 b1 = Add(b.transform.position, Mul(axisB, b.halfLength));

                Vec3 pointA{};
                Vec3 pointB{};
                ClosestPointsOnSegments(a0, a1, b0, b1, pointA, pointB);
                Vec3 separation = Sub(pointB, pointA);
                const float distance = Length(separation);
                const float combinedRadius = a.radius + b.radius;
                const float penetration = combinedRadius - distance;
                if (!std::isfinite(penetration) || penetration <= kContactSlop) {
                    break;
                }

                if (pass == 0) {
                    ++stats.bodyContacts;
                    if (penetration > stats.maxBodyPenetration) {
                        stats.maxBodyPenetration = penetration;
                        stats.worstBodyPartA = static_cast<std::uint32_t>(i);
                        stats.worstBodyPartB = static_cast<std::uint32_t>(j);
                    }
                }

                Vec3 normal{};
                if (distance > kEpsilon) {
                    normal = Mul(separation, 1.0f / distance);
                } else {
                    // Coincident centre-lines have no unique contact normal.
                    // Prefer the body-centre direction, then a stable axis.
                    normal = Sub(b.transform.position, a.transform.position);
                    const float centreDistance = Length(normal);
                    if (centreDistance > kEpsilon) {
                        normal = Mul(normal, 1.0f / centreDistance);
                    } else {
                        const std::size_t axisSelector = (i + j) % 3;
                        normal = axisSelector == 0 ? Vec3{1.0f, 0.0f, 0.0f}
                               : axisSelector == 1 ? Vec3{0.0f, 1.0f, 0.0f}
                                                  : Vec3{0.0f, 0.0f, 1.0f};
                    }
                }

                const float correction = std::min(
                    kMaxPositionCorrectionPerPass,
                    (penetration - kContactSlop) * kPositionCorrectionPercent);
                const Vec3 correctionVector = Mul(normal, correction);
                a.transform.position = Sub(
                    a.transform.position,
                    Mul(correctionVector, inverseMassA / inverseMassTotal));
                b.transform.position = Add(
                    b.transform.position,
                    Mul(correctionVector, inverseMassB / inverseMassTotal));

                if (pass != 0) continue;

                // A bounded linear contact impulse prevents bodies from
                // continuing to move into one another. Angular contact torque
                // is intentionally deferred until rotational inertia is tuned.
                Vec3 relativeVelocity = Sub(b.velocity, a.velocity);
                const float normalSpeed = Dot(relativeVelocity, normal);
                if (normalSpeed >= 0.0f) continue;

                const float normalImpulseMagnitude =
                    -(1.0f + settings_.bodyRestitution) *
                    normalSpeed / inverseMassTotal;
                const Vec3 normalImpulse = Mul(normal, normalImpulseMagnitude);
                a.velocity = Sub(a.velocity, Mul(normalImpulse, inverseMassA));
                b.velocity = Add(b.velocity, Mul(normalImpulse, inverseMassB));

                if (settings_.bodyFriction <= 0.0f) continue;
                relativeVelocity = Sub(b.velocity, a.velocity);
                const Vec3 tangentVelocity = Sub(
                    relativeVelocity, Mul(normal, Dot(relativeVelocity, normal)));
                const float tangentSpeed = Length(tangentVelocity);
                if (tangentSpeed <= kEpsilon) continue;

                const Vec3 tangent = Mul(tangentVelocity, 1.0f / tangentSpeed);
                float frictionImpulseMagnitude =
                    -Dot(relativeVelocity, tangent) / inverseMassTotal;
                const float maximumFrictionImpulse =
                    settings_.bodyFriction * normalImpulseMagnitude;
                frictionImpulseMagnitude = std::max(
                    -maximumFrictionImpulse,
                    std::min(maximumFrictionImpulse, frictionImpulseMagnitude));
                const Vec3 frictionImpulse =
                    Mul(tangent, frictionImpulseMagnitude);
                a.velocity = Sub(a.velocity, Mul(frictionImpulse, inverseMassA));
                b.velocity = Add(b.velocity, Mul(frictionImpulse, inverseMassB));
            }
        }
    }
}

void ActiveRagdollController::MeasureBodyContactResidual(StepStats& stats) const {
    const CollisionIgnoreMatrix ignorePair =
        BuildCollisionIgnoreMatrix(parts_, joints_);
    for (std::size_t i = 0; i < kPartCount; ++i) {
        const BodyPart& a = parts_[i];
        if (!a.enabled) continue;
        const Vec3 axisA = Rotate(a.transform.rotation, a.capsuleAxisLocal);
        const Vec3 a0 = Sub(a.transform.position, Mul(axisA, a.halfLength));
        const Vec3 a1 = Add(a.transform.position, Mul(axisA, a.halfLength));

        for (std::size_t j = i + 1; j < kPartCount; ++j) {
            const BodyPart& b = parts_[j];
            if (!b.enabled || ignorePair[i][j]) continue;

            const Vec3 axisB = Rotate(b.transform.rotation, b.capsuleAxisLocal);
            const Vec3 b0 = Sub(b.transform.position, Mul(axisB, b.halfLength));
            const Vec3 b1 = Add(b.transform.position, Mul(axisB, b.halfLength));
            Vec3 pointA{};
            Vec3 pointB{};
            ClosestPointsOnSegments(a0, a1, b0, b1, pointA, pointB);
            const float penetration =
                a.radius + b.radius - Length(Sub(pointB, pointA));
            if (std::isfinite(penetration) &&
                penetration > stats.maxResidualBodyPenetration) {
                stats.maxResidualBodyPenetration = penetration;
                stats.residualBodyPartA = static_cast<std::uint32_t>(i);
                stats.residualBodyPartB = static_cast<std::uint32_t>(j);
            }
        }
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
