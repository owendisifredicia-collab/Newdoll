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

    std::cout << "Newdoll core tests passed: 21 parts, 20 joints, finite 60 Hz simulation.\n";
    return 0;
}
