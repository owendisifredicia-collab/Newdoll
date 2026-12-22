#include "../src/active_ragdoll.hpp"

#include <cassert>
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

    std::cout << "Newdoll core tests passed: 21 parts, 20 joints, per-body capsule axes, finite 60 Hz simulation.\n";
    return 0;
}
