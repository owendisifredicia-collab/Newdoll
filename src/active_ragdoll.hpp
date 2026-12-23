#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace newdoll {

constexpr std::size_t kPartCount = 21;
constexpr std::size_t kJointCount = 20;
constexpr float kFixedStep = 1.0f / 60.0f;

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

struct Transform {
    Vec3 position{};
    Quat rotation{};
};

struct BodyPart {
    Transform transform{};
    Vec3 velocity{};
    Vec3 angularVelocity{};
    float mass = 1.0f;
    float radius = 0.10f;
    float halfLength = 0.10f;
    // Capsule longitudinal axis in this body's local frame.
    // Terminal sphere proxies use zero halfLength, so the axis is inert.
    Vec3 capsuleAxisLocal{1.0f, 0.0f, 0.0f};
    bool enabled = true;
};

struct JointDefinition {
    std::uint8_t parent = 0;
    std::uint8_t child = 0;
    Vec3 parentAnchor{};
    Vec3 childAnchor{};
    Quat targetRelativeRotation{};
    // Relative angular PD gains (s^-2 and s^-1) and acceleration cap (rad/s^2).
    float stiffness = 36.0f;
    float damping = 12.0f;
    float maxAngularAcceleration = 70.0f;
    float maxAnchorCorrection = 0.25f;
};

struct ControllerSettings {
    Vec3 gravity{0.0f, 0.0f, -9.81f};
    float groundHeight = 0.0f;
    float groundFriction = 0.72f;
    float groundRestitution = 0.02f;
    float bodyRestitution = 0.02f;
    float bodyFriction = 0.25f;
    float linearDamping = 0.025f;
    float angularDamping = 0.04f;
    // Animation-pose translation servo, critically damped at the defaults.
    float positionMuscleStiffness = 36.0f;
    float positionMuscleDamping = 12.0f;
    float maxPositionAcceleration = 90.0f;
    float maxFrameDelta = 0.10f;
    std::uint32_t maxSubsteps = 8;
    bool groundCollision = true;
    bool bodyCollision = false;
    bool muscleMotors = true;
};

struct StepStats {
    std::uint32_t substeps = 0;
    std::uint32_t clampedAnchors = 0;
    std::uint32_t groundContacts = 0;
    std::uint32_t bodyPairsTested = 0;
    std::uint32_t bodyContacts = 0;
    std::uint32_t worstJointIndex = static_cast<std::uint32_t>(kJointCount);
    std::uint32_t worstBodyPartA = static_cast<std::uint32_t>(kPartCount);
    std::uint32_t worstBodyPartB = static_cast<std::uint32_t>(kPartCount);
    std::uint32_t residualBodyPartA = static_cast<std::uint32_t>(kPartCount);
    std::uint32_t residualBodyPartB = static_cast<std::uint32_t>(kPartCount);
    float maxJointAnchorError = 0.0f;
    float maxBodyPenetration = 0.0f;
    float maxResidualBodyPenetration = 0.0f;
    float maxTargetPositionError = 0.0f;
    float maxTargetInterpolationError = 0.0f;
    float maxRequestedTargetSpeed = 0.0f;
    float maxRequestedPositionAcceleration = 0.0f;
    std::uint32_t worstTargetPositionPartIndex = static_cast<std::uint32_t>(kPartCount);
    std::uint32_t worstTargetInterpolationPartIndex = static_cast<std::uint32_t>(kPartCount);
    std::uint32_t worstPositionAccelerationPartIndex = static_cast<std::uint32_t>(kPartCount);
    std::uint32_t targetSpeedClampEvents = 0;
    std::uint32_t positionAccelerationClampEvents = 0;
    bool finite = true;
};

class ActiveRagdollController {
public:
    ActiveRagdollController();

    void Reset();
    bool SetPart(std::size_t index, const BodyPart& part);
    bool SetPartTargetPosition(std::size_t index, const Vec3& position,
                               float deltaSeconds = kFixedStep);
    bool SetJoint(std::size_t index, const JointDefinition& joint);
    void SetSettings(const ControllerSettings& settings);
    const ControllerSettings& Settings() const { return settings_; }

    const BodyPart& Part(std::size_t index) const;
    BodyPart& MutablePart(std::size_t index);
    const JointDefinition& Joint(std::size_t index) const;

    // Capture the current animation pose as the muscle rest pose.
    void CaptureTargetPose();

    // Adds a world-space impulse (N*s) at the centre of a body segment.
    bool ApplyImpulse(std::size_t partIndex, const Vec3& impulse);

    // Advances with a fixed 60 Hz accumulator. Returns false for invalid input.
    bool Step(float frameDelta, StepStats* stats = nullptr);

    bool IsFinite() const;
    static bool SelfTest();

private:
    void FixedStep(StepStats& stats);
    void ApplyMuscleMotors();
    void AdvancePositionTargets(StepStats& stats);
    void ApplyPositionMuscles(StepStats& stats);
    void IntegrateBodies();
    void SolveJointAnchors(StepStats& stats);
    void SolveBodyContacts(StepStats& stats);
    void MeasureBodyContactResidual(StepStats& stats) const;
    void SolveGroundContacts(StepStats& stats);

    std::array<BodyPart, kPartCount> parts_{};
    // targetPositions_ advances at fixed-step simulation time; goal positions
    // are the latest sampled animation pose at the end of the render interval.
    std::array<Vec3, kPartCount> targetPositions_{};
    std::array<Vec3, kPartCount> targetGoalPositions_{};
    std::array<Vec3, kPartCount> targetVelocities_{};
    std::array<float, kPartCount> requestedTargetSpeeds_{};
    std::array<float, kPartCount> targetInterpolationRemaining_{};
    std::array<bool, kPartCount> targetSpeedClamped_{};
    std::array<JointDefinition, kJointCount> joints_{};
    std::array<Quat, kJointCount> capturedTargets_{};
    ControllerSettings settings_{};
    float accumulator_ = 0.0f;
};

const char* PartName(std::size_t index);
const std::array<JointDefinition, kJointCount>& DefaultJointLayout();

} // namespace newdoll
