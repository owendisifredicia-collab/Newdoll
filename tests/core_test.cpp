#include "../src/active_ragdoll.hpp"

#include <cassert>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

int main() {
    using namespace newdoll;

    assert(kPartCount == 21);
    assert(kJointCount == 20);
    assert(std::string(PartName(0)) == "Pelvis");
    assert(std::string(PartName(20)) == "RightHand");

    const auto& layout = DefaultJointLayout();
    for (std::size_t i = 0; i < layout.size(); ++i) {
        assert(layout[i].parent < kPartCount);
        assert(layout[i].child < kPartCount);
        assert(layout[i].parent != layout[i].child);
    }

    ActiveRagdollController controller;
    assert(controller.IsFinite());

    BodyPart part = controller.Part(0);
    part.mass = 10.0f;
    assert(controller.SetPart(0, part));
    assert(controller.ApplyImpulse(0, {0.0f, 0.0f, 4.0f}));

    StepStats stats{};
    for (int i = 0; i < 240; ++i) {
        assert(controller.Step(kFixedStep, &stats));
    }
    assert(stats.finite);
    assert(controller.IsFinite());
    assert(ActiveRagdollController::SelfTest());

    // Ground contact must use the body's calibrated local capsule axis.
    ActiveRagdollController axisController;
    ControllerSettings axisSettings{};
    axisSettings.gravity = {0.0f, 0.0f, 0.0f};
    axisSettings.groundHeight = 0.0f;
    axisSettings.groundCollision = true;
    axisSettings.muscleMotors = false;
    axisController.SetSettings(axisSettings);

    for (std::size_t i = 0; i < kPartCount; ++i) {
        BodyPart disabled = axisController.Part(i);
        disabled.enabled = false;
        assert(axisController.SetPart(i, disabled));
    }
    BodyPart verticalCapsule = axisController.Part(0);
    verticalCapsule.enabled = true;
    verticalCapsule.mass = 1.0f;
    verticalCapsule.radius = 0.05f;
    verticalCapsule.halfLength = 0.50f;
    verticalCapsule.capsuleAxisLocal = {1.0f, 0.0f, 0.0f};
    verticalCapsule.transform.position = {0.0f, 0.0f, 0.20f};
    const float halfSqrt = std::sqrt(0.5f);
    verticalCapsule.transform.rotation = {0.0f, halfSqrt, 0.0f, halfSqrt};
    assert(axisController.SetPart(0, verticalCapsule));

    BodyPart invalidAxis = verticalCapsule;
    invalidAxis.capsuleAxisLocal = {0.0f, 0.0f, 0.0f};
    assert(!axisController.SetPart(0, invalidAxis));

    StepStats axisStats{};
    assert(axisController.Step(kFixedStep, &axisStats));
    assert(axisController.Part(0).transform.position.z > 0.50f);
    assert(axisStats.groundContacts == 1);

    // Body contact: two non-adjacent sphere proxies separate, while their
    // direct joint neighbours remain governed by the shared joint anchor.
    ControllerSettings collisionSettings{};
    collisionSettings.gravity = {0.0f, 0.0f, 0.0f};
    collisionSettings.linearDamping = 0.0f;
    collisionSettings.angularDamping = 0.0f;
    collisionSettings.groundCollision = false;
    collisionSettings.bodyCollision = true;
    collisionSettings.muscleMotors = false;

    auto disableAllParts = [](ActiveRagdollController& target) {
        for (std::size_t i = 0; i < kPartCount; ++i) {
            BodyPart disabled = target.Part(i);
            disabled.enabled = false;
            assert(target.SetPart(i, disabled));
        }
    };
    auto centreDistance = [](const Vec3& lhs, const Vec3& rhs) {
        const float x = lhs.x - rhs.x;
        const float y = lhs.y - rhs.y;
        const float z = lhs.z - rhs.z;
        return std::sqrt(x*x + y*y + z*z);
    };

    ActiveRagdollController sphereCollision;
    disableAllParts(sphereCollision);
    sphereCollision.SetSettings(collisionSettings);
    BodyPart sphereA{};
    sphereA.enabled = true;
    sphereA.mass = 1.0f;
    sphereA.radius = 0.10f;
    sphereA.halfLength = 0.0f;
    sphereA.transform.position = {0.0f, 0.0f, 1.0f};
    BodyPart sphereB = sphereA;
    sphereB.mass = 3.0f;
    sphereB.transform.position = {0.15f, 0.0f, 1.0f};
    assert(sphereCollision.SetPart(0, sphereA));
    assert(sphereCollision.SetPart(2, sphereB));
    StepStats sphereContactStats{};
    assert(sphereCollision.Step(kFixedStep, &sphereContactStats));
    assert(sphereContactStats.bodyPairsTested == 3);
    assert(sphereContactStats.bodyContacts >= 1);
    const float separatedSphereDistance = centreDistance(
        sphereCollision.Part(0).transform.position,
        sphereCollision.Part(2).transform.position);
    assert(separatedSphereDistance > 0.19f && separatedSphereDistance < 0.21f);

    // A finite capsule must collide with a sphere beside its centre-line,
    // including when the closest point is away from the capsule centre.
    ActiveRagdollController capsuleCollision;
    disableAllParts(capsuleCollision);
    capsuleCollision.SetSettings(collisionSettings);
    BodyPart capsule = sphereA;
    capsule.radius = 0.05f;
    capsule.halfLength = 0.25f;
    capsule.capsuleAxisLocal = {1.0f, 0.0f, 0.0f};
    BodyPart nearbySphere = sphereA;
    nearbySphere.radius = 0.05f;
    nearbySphere.transform.position = {0.20f, 0.06f, 1.0f};
    assert(capsuleCollision.SetPart(0, capsule));
    assert(capsuleCollision.SetPart(2, nearbySphere));
    StepStats capsuleContactStats{};
    assert(capsuleCollision.Step(kFixedStep, &capsuleContactStats));
    assert(capsuleContactStats.bodyContacts >= 1);

    // The pelvis and left thigh are directly jointed: self-collision must not
    // push apart their shared connection.
    ActiveRagdollController neighbourCollision;
    disableAllParts(neighbourCollision);
    neighbourCollision.SetSettings(collisionSettings);
    BodyPart neighbourA = sphereA;
    BodyPart neighbourB = sphereA;
    neighbourB.transform.position = {0.05f, 0.0f, 1.0f};
    assert(neighbourCollision.SetPart(0, neighbourA));
    assert(neighbourCollision.SetPart(1, neighbourB));
    StepStats neighbourStats{};
    assert(neighbourCollision.Step(kFixedStep, &neighbourStats));
    assert(neighbourStats.bodyPairsTested == 0);
    assert(neighbourStats.bodyContacts == 0);

    // Parts two links apart are excluded when their intermediate proxy is
    // enabled, because adjacent capsules overlap around articulated pivots.
    ActiveRagdollController twoHopCollision;
    disableAllParts(twoHopCollision);
    twoHopCollision.SetSettings(collisionSettings);
    BodyPart twoHopA = sphereA;
    BodyPart twoHopMiddle = sphereA;
    BodyPart twoHopB = sphereA;
    twoHopB.transform.position = {0.05f, 0.0f, 1.0f};
    assert(twoHopCollision.SetPart(0, twoHopA));
    assert(twoHopCollision.SetPart(1, twoHopMiddle));
    assert(twoHopCollision.SetPart(2, twoHopB));
    StepStats twoHopStats{};
    assert(twoHopCollision.Step(kFixedStep, &twoHopStats));
    assert(twoHopStats.bodyPairsTested == 0);
    assert(twoHopStats.bodyContacts == 0);

    // During gait, opposing lower-leg proxies can cross slightly. The three
    // distal cross-leg pairs are ignored, while shin-to-shin remains active.
    ActiveRagdollController distalLegCollision;
    disableAllParts(distalLegCollision);
    distalLegCollision.SetSettings(collisionSettings);
    for (std::size_t index : {2u, 3u, 5u, 6u}) {
        BodyPart legProxy = sphereA;
        legProxy.enabled = true;
        legProxy.radius = 0.10f;
        legProxy.halfLength = 0.0f;
        legProxy.transform.position = {0.0f, 0.0f, 1.0f};
        assert(distalLegCollision.SetPart(index, legProxy));
    }
    StepStats distalLegStats{};
    assert(distalLegCollision.Step(kFixedStep, &distalLegStats));
    // Only LeftShin-RightShin remains eligible, once per three solver passes.
    assert(distalLegStats.bodyPairsTested == 3);
    assert(distalLegStats.bodyContacts >= 1);

    // Pose-position servo should pull a segment back toward its current
    // animation target without directly teleporting the body transform.
    ActiveRagdollController positionMotor;
    disableAllParts(positionMotor);
    ControllerSettings motorSettings{};
    motorSettings.gravity = {0.0f, 0.0f, 0.0f};
    motorSettings.groundCollision = false;
    motorSettings.bodyCollision = false;
    motorSettings.muscleMotors = true;
    motorSettings.linearDamping = 0.0f;
    motorSettings.angularDamping = 0.0f;
    positionMotor.SetSettings(motorSettings);
    BodyPart trackedBody = sphereA;
    trackedBody.transform.position = {0.0f, 0.0f, 1.0f};
    assert(positionMotor.SetPart(0, trackedBody));
    assert(positionMotor.SetPartTargetPosition(
        0, {0.5f, 0.0f, 1.0f}, 0.0f));
    StepStats positionStats{};
    for (int i = 0; i < 60; ++i) {
        assert(positionMotor.Step(kFixedStep, &positionStats));
    }
    assert(positionMotor.Part(0).transform.position.x > 0.30f);
    assert(positionMotor.Part(0).transform.position.x < 0.55f);
    assert(positionStats.maxTargetPositionError > 0.0f);
    assert(positionStats.worstTargetPositionPartIndex == 0);

    // A render-sampled animation target belongs to the end of the render
    // interval. One 60 Hz physics substep must only advance halfway through a
    // 30 Hz sample interval, rather than teleporting the target to its endpoint.
    ActiveRagdollController interpolatedTarget;
    disableAllParts(interpolatedTarget);
    interpolatedTarget.SetSettings(motorSettings);
    assert(interpolatedTarget.SetPart(0, trackedBody));
    assert(interpolatedTarget.SetPartTargetPosition(
        0, {0.5f, 0.0f, 1.0f}, 1.0f / 30.0f));
    StepStats interpolationStats{};
    assert(interpolatedTarget.Step(kFixedStep, &interpolationStats));
    assert(interpolationStats.maxTargetPositionError > 0.10f);
    assert(interpolationStats.maxTargetPositionError < 0.30f);

    // The servo must follow a moderate moving target sampled at 30 Hz
    // while physics advances at 60 Hz, without relying on aggressive gains.
    ActiveRagdollController movingPoseMotor;
    disableAllParts(movingPoseMotor);
    movingPoseMotor.SetSettings(motorSettings);
    assert(movingPoseMotor.SetPart(0, trackedBody));
    StepStats movingStats{};
    for (int callback = 0; callback < 120; ++callback) {
        const float targetX =
            static_cast<float>(callback + 1) * (6.0f / 30.0f);
        assert(movingPoseMotor.SetPartTargetPosition(
            0, {targetX, 0.0f, 1.0f}, 1.0f / 30.0f));
        assert(movingPoseMotor.Step(1.0f / 30.0f, &movingStats));
    }
    const float movingTargetError =
        24.0f - movingPoseMotor.Part(0).transform.position.x;
    assert(std::fabs(movingTargetError) < 0.50f);
    assert(movingPoseMotor.Part(0).velocity.x > 5.0f);
    assert(movingPoseMotor.Part(0).velocity.x < 7.0f);

    // High-frequency animation pose tracking: the servo should keep a
    // sinusoidal 30 Hz sample path bounded while physics runs at 60 Hz.
    ActiveRagdollController oscillatingPoseMotor;
    disableAllParts(oscillatingPoseMotor);
    oscillatingPoseMotor.SetSettings(motorSettings);
    assert(oscillatingPoseMotor.SetPart(0, trackedBody));
    StepStats oscillatingStats{};
    float maximumOscillatingError = 0.0f;
    for (int callback = 0; callback < 120; ++callback) {
        const float time = static_cast<float>(callback + 1) / 30.0f;
        const float targetX = 0.30f * std::sin(2.0f * 3.14159265f * 1.5f * time);
        assert(oscillatingPoseMotor.SetPartTargetPosition(
            0, {targetX, 0.0f, 1.0f}, 1.0f / 30.0f));
        assert(oscillatingPoseMotor.Step(1.0f / 30.0f, &oscillatingStats));
        maximumOscillatingError = std::max(
            maximumOscillatingError, oscillatingStats.maxTargetPositionError);
    }
    assert(maximumOscillatingError < 0.35f);
    assert(oscillatingPoseMotor.IsFinite());

    // Requested animation velocities beyond the hard cap must be visible in
    // diagnostics instead of silently appearing as ordinary tracking lag.
    ActiveRagdollController targetSpeedClamp;
    disableAllParts(targetSpeedClamp);
    targetSpeedClamp.SetSettings(motorSettings);
    assert(targetSpeedClamp.SetPart(0, trackedBody));
    assert(targetSpeedClamp.SetPartTargetPosition(
        0, {2.5f, 0.0f, 1.0f}, 1.0f / 30.0f));
    StepStats speedClampStats{};
    assert(targetSpeedClamp.Step(kFixedStep, &speedClampStats));
    assert(speedClampStats.maxRequestedTargetSpeed > 60.0f);
    assert(speedClampStats.targetSpeedClampEvents > 0);
    assert(speedClampStats.maxTargetInterpolationError > 1.0f);
    assert(speedClampStats.worstTargetInterpolationPartIndex == 0);
    assert(speedClampStats.maxRequestedPositionAcceleration > 90.0f);
    assert(speedClampStats.positionAccelerationClampEvents > 0);
    assert(speedClampStats.worstPositionAccelerationPartIndex == 0);

    // Angular PD output is a bounded relative acceleration. The capsule
    // length participates in inertia, so the shorter/lighter sphere rotates
    // more than the long capsule while their relative speed remains bounded.
    ActiveRagdollController angularMotor;
    disableAllParts(angularMotor);
    angularMotor.SetSettings(motorSettings);
    BodyPart angularParent = sphereA;
    angularParent.mass = 1.0f;
    angularParent.radius = 0.10f;
    angularParent.halfLength = 0.0f;
    BodyPart angularChild = sphereA;
    angularChild.mass = 3.0f;
    angularChild.radius = 0.05f;
    angularChild.halfLength = 0.25f;
    angularChild.transform.position = {0.5f, 0.0f, 1.0f};
    assert(angularMotor.SetPart(0, angularParent));
    assert(angularMotor.SetPart(1, angularChild));
    JointDefinition angularJoint = angularMotor.Joint(0);
    angularJoint.parent = 0;
    angularJoint.child = 1;
    angularJoint.targetRelativeRotation = {
        0.0f, 0.0f, std::sin(0.25f), std::cos(0.25f)};
    angularJoint.stiffness = 36.0f;
    angularJoint.damping = 12.0f;
    angularJoint.maxAngularAcceleration = 70.0f;
    assert(angularMotor.SetJoint(0, angularJoint));
    StepStats angularStats{};
    assert(angularMotor.Step(kFixedStep, &angularStats));
    const float relativeAngularSpeed =
        angularMotor.Part(1).angularVelocity.z -
        angularMotor.Part(0).angularVelocity.z;
    assert(relativeAngularSpeed > 0.29f && relativeAngularSpeed < 0.31f);
    assert(std::fabs(angularMotor.Part(0).angularVelocity.z) >
           std::fabs(angularMotor.Part(1).angularVelocity.z));

    std::cout << "Newdoll core tests passed: 21 parts, joint anchors, capsule axes, body contacts, finite 60 Hz simulation.\n";
    return 0;
}
