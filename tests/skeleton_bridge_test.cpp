#include "../src/skeleton_bridge.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

int main() {
    using namespace newdoll;

    assert(kGtaSaBoneCount == 19);
    assert(kPartCount == 21);
    assert(kGtaSaBoneTags[0] == BONE_PELVIS);
    assert(kGtaSaBoneTags[5] == BONE_R_CLAVICLE);
    assert(kGtaSaBoneTags[13] == BONE_L_THIGH);
    assert(kGtaSaBoneTags[18] == BONE_R_FOOT);

    std::array<Transform, kGtaSaBoneCount> source{};
    for (std::size_t i = 0; i < source.size(); ++i) {
        source[i].position = {
            static_cast<float>(i),
            static_cast<float>(i * 2),
            static_cast<float>(i * 3)
        };
        source[i].rotation = {};
    }

    SkeletonPose pose{};
    assert(BuildSkeletonPose(source, pose));
    assert(pose.valid);
    assert(pose.parts[0].position.x == 0.0f); // pelvis
    assert(pose.parts[1].position.x == 13.0f); // left thigh
    assert(pose.parts[4].position.x == 16.0f); // right thigh
    assert(pose.parts[7].position.x == 1.0f); // spine
    assert(pose.parts[9].position.x == 2.5f); // virtual mid-spine
    assert(pose.parts[10].position.x == 7.0f); // virtual chest midpoint
    assert(pose.parts[16].position.x == 12.0f); // left hand
    assert(pose.parts[20].position.x == 8.0f); // right hand

    source[0].rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    SkeletonPose rejected{};
    assert(!BuildSkeletonPose(source, rejected));
    assert(!rejected.valid);

    source[0].rotation = {};
    source[2].position.x = std::numeric_limits<float>::quiet_NaN();
    assert(!BuildSkeletonPose(source, rejected));

    // A world-space child 1 unit along a parent's rotated local X axis
    // must return to (1, 0, 0) in parent-local space.
    const float halfSqrt = std::sqrt(0.5f);
    Transform parentWorld{};
    parentWorld.position = {100.0f, -50.0f, 12.0f};
    parentWorld.rotation = {0.0f, 0.0f, halfSqrt, halfSqrt}; // +90 degrees around Z

    Transform childWorld{};
    childWorld.position = {100.0f, -49.0f, 12.0f};
    childWorld.rotation = parentWorld.rotation;

    Transform childLocal{};
    assert(WorldToLocalTransform(childWorld, parentWorld, childLocal));
    assert(std::fabs(childLocal.position.x - 1.0f) < 1.0e-4f);
    assert(std::fabs(childLocal.position.y) < 1.0e-4f);
    assert(std::fabs(childLocal.position.z) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.x) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.y) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.z) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.w - 1.0f) < 1.0e-4f);

    // Also verify a non-identity child rotation survives parent removal.
    const float sin15 = std::sin(15.0f * 3.1415926535f / 180.0f);
    const float cos15 = std::cos(15.0f * 3.1415926535f / 180.0f);
    Transform rotatedChildWorld{};
    rotatedChildWorld.position = {98.0f, -49.0f, 15.0f}; // parent + Rz(90)*(1,2,3)
    rotatedChildWorld.rotation = {
        halfSqrt * sin15,
        halfSqrt * sin15,
        halfSqrt * cos15,
        halfSqrt * cos15
    };
    assert(WorldToLocalTransform(rotatedChildWorld, parentWorld, childLocal));
    assert(std::fabs(childLocal.position.x - 1.0f) < 1.0e-4f);
    assert(std::fabs(childLocal.position.y - 2.0f) < 1.0e-4f);
    assert(std::fabs(childLocal.position.z - 3.0f) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.x - sin15) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.y) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.z) < 1.0e-4f);
    assert(std::fabs(childLocal.rotation.w - cos15) < 1.0e-4f);

    Transform invalidWorld = childWorld;
    invalidWorld.rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    assert(!WorldToLocalTransform(invalidWorld, parentWorld, childLocal));

    std::cout << "Newdoll skeleton bridge tests passed: 19 tags mapped to 21 controller parts.\n";
    return 0;
}
