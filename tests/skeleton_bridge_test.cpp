#include "../src/skeleton_bridge.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

int main() {
    using namespace newdoll;

    assert(kGtaSaBoneCount == 24);
    assert(kPartCount == 21);
    assert(kGtaSaBoneTags[0] == BONE_PELVIS1);
    assert(kGtaSaBoneTags[1] == BONE_PELVIS);
    assert(kGtaSaBoneTags[3] == BONE_UPPERTORSO);
    assert(kGtaSaBoneTags[4] == BONE_NECK);
    assert(kGtaSaBoneTags[5] == BONE_HEAD);
    assert(kGtaSaBoneTags[6] == BONE_RIGHTUPPERTORSO);
    assert(kGtaSaBoneTags[10] == BONE_RIGHTHAND);
    assert(kGtaSaBoneTags[11] == BONE_LEFTUPPERTORSO);
    assert(kGtaSaBoneTags[15] == BONE_LEFTHAND);
    assert(kGtaSaBoneTags[16] == BONE_LEFTHIP);
    assert(kGtaSaBoneTags[19] == BONE_LEFTFOOT);
    assert(kGtaSaBoneTags[23] == BONE_RIGHTFOOT);
    assert(std::string(GtaSaBoneName(BONE_PELVIS)) == "Pelvis");
    assert(std::string(GtaSaBoneName(BONE_LEFTELBOW)) == "LeftElbow");
    assert(std::string(GtaSaBoneName(-1)) == "Unknown");

    // HAnim stores a flattened traversal plus PUSH/POP flags. Reconstruct
    // a small pelvis -> spine with two sibling children -> next root-child tree.
    const std::array<std::int32_t, 5> topologyIndices = {{0, 1, 2, 3, 4}};
    const std::array<std::int32_t, 5> topologyFlags = {{
        0,
        HANIM_PUSH_PARENT_MATRIX,
        HANIM_PUSH_PARENT_MATRIX | HANIM_POP_PARENT_MATRIX,
        HANIM_POP_PARENT_MATRIX,
        HANIM_POP_PARENT_MATRIX
    }};
    std::array<std::int32_t, 5> parentByIndex{};
    assert(BuildHAnimParentMap(
        topologyIndices.data(), topologyFlags.data(),
        topologyIndices.size(), parentByIndex.data(), parentByIndex.size()));
    const std::array<std::int32_t, 5> expectedParents = {{-1, 0, 1, 1, 0}};
    assert(parentByIndex == expectedParents);

    const std::array<std::int32_t, 5> malformedTopologyFlags = {{
        0, 0, 0, HANIM_POP_PARENT_MATRIX, HANIM_POP_PARENT_MATRIX
    }};
    assert(!BuildHAnimParentMap(
        topologyIndices.data(), malformedTopologyFlags.data(),
        malformedTopologyFlags.size(), parentByIndex.data(), parentByIndex.size()));

    std::array<Transform, kGtaSaBoneCount> source{};
    for (Transform& transform : source) {
        transform.position = {0.0f, 0.0f, 0.0f};
        transform.rotation = {};
    }
    auto setSource = [&](std::size_t index, Vec3 position) {
        source[index].position = position;
    };

    // Standing skeleton in the exact 24-tag sample order.
    setSource(0,  {0.0f, 0.0f, 0.0f});     // pelvis1
    setSource(1,  {0.0f, 0.0f, 0.0f});     // pelvis
    setSource(2,  {0.0f, 0.0f, 2.0f});     // spine1
    setSource(3,  {0.0f, 0.0f, 6.0f});     // upper torso
    setSource(4,  {0.0f, 0.0f, 7.0f});     // neck
    setSource(5,  {0.0f, 0.0f, 8.0f});     // head
    setSource(6,  {0.0f, -1.0f, 6.0f});    // right upper torso
    setSource(7,  {2.0f, -1.0f, 6.0f});    // right shoulder
    setSource(8,  {4.0f, -1.0f, 6.0f});    // right elbow
    setSource(9,  {5.0f, -1.0f, 6.0f});    // right wrist
    setSource(10, {6.0f, -1.0f, 6.0f});    // right hand
    setSource(11, {0.0f, 1.0f, 6.0f});    // left upper torso
    setSource(12, {-2.0f, 1.0f, 6.0f});   // left shoulder
    setSource(13, {-4.0f, 1.0f, 6.0f});   // left elbow
    setSource(14, {-5.0f, 1.0f, 6.0f});   // left wrist
    setSource(15, {-6.0f, 1.0f, 6.0f});   // left hand
    setSource(16, {-1.0f, 0.0f, -1.0f});  // left hip
    setSource(17, {-1.0f, 0.0f, -5.0f});  // left knee
    setSource(18, {-1.0f, 1.0f, -6.0f});  // left ankle
    setSource(19, {-1.0f, 1.2f, -6.1f});  // left foot
    setSource(20, {1.0f, 0.0f, -1.0f});   // right hip
    setSource(21, {1.0f, 0.0f, -5.0f});   // right knee
    setSource(22, {1.0f, 1.0f, -6.0f});   // right ankle
    setSource(23, {1.0f, 1.2f, -6.1f});   // right foot

    source[4].rotation = {0.0f, 0.1305262f, 0.0f, 0.9914449f};
    source[7].rotation = {0.0f, 0.0f, 0.2588190f, 0.9659258f};
    source[17].rotation = {0.1305262f, 0.0f, 0.0f, 0.9914449f};

    SkeletonPose pose{};
    assert(BuildSkeletonPose(source, pose));
    assert(pose.valid);

    auto calibrationSource = source;
    for (Transform& transform : calibrationSource) {
        transform.position.x *= 0.1f;
        transform.position.y *= 0.1f;
        transform.position.z *= 0.1f;
    }
    SkeletonPose calibrationPose{};
    assert(BuildSkeletonPose(calibrationSource, calibrationPose));

    ActiveRagdollController boundController;
    SkeletonControllerBindingDiagnostics bindingDiagnostics{};
    assert(InitializeControllerFromSkeletonPose(
        boundController, calibrationPose, &bindingDiagnostics));
    assert(bindingDiagnostics.boundPartCount == kPartCount);
    assert(bindingDiagnostics.boundJointCount == kJointCount);
    assert(bindingDiagnostics.measuredCapsuleAxisCount == 16);
    assert(bindingDiagnostics.terminalSphereProxyCount == 5);
    assert(std::fabs(bindingDiagnostics.totalMassKg - 67.5f) < 1.0e-4f);
    assert(bindingDiagnostics.minMeasuredSpan > 0.09f);
    assert(bindingDiagnostics.maxMeasuredSpan < 0.5f);
    assert(bindingDiagnostics.maxAnchorMismatch < 1.0e-4f);

    GtaSaRagdollPoseCalibration ragdollCalibration{};
    assert(CalibrateGtaSaRagdollPose(
        calibrationPose, boundController, ragdollCalibration));
    std::array<Transform, kGtaSaBoneCount> reconstructedBones{};
    assert(BuildGtaSaRagdollPose(
        boundController, ragdollCalibration, reconstructedBones));
    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        const Transform& original = calibrationPose.sourceBones[i];
        const Transform& reconstructed = reconstructedBones[i];
        const float dx = original.position.x - reconstructed.position.x;
        const float dy = original.position.y - reconstructed.position.y;
        const float dz = original.position.z - reconstructed.position.z;
        assert(std::sqrt(dx*dx + dy*dy + dz*dz) < 1.0e-4f);
        const float rotationDot =
            original.rotation.x*reconstructed.rotation.x +
            original.rotation.y*reconstructed.rotation.y +
            original.rotation.z*reconstructed.rotation.z +
            original.rotation.w*reconstructed.rotation.w;
        assert(std::fabs(std::fabs(rotationDot) - 1.0f) < 1.0e-4f);
    }

    // The controller can drift slightly from the live animation during
    // shadow simulation. Recalibrate at handoff and verify that the very
    // first physics-owned pose still reproduces that current animation pose.
    ActiveRagdollController handoffController = boundController;
    handoffController.MutablePart(10).transform.position.z += 0.025f;
    handoffController.MutablePart(10).transform.rotation = {
        0.0436194f, 0.0f, 0.0f, 0.9990482f
    };
    handoffController.MutablePart(12).transform.position.y += 0.015f;
    handoffController.MutablePart(16).transform.position.x -= 0.012f;
    handoffController.MutablePart(20).transform.position.x += 0.012f;
    handoffController.MutablePart(3).transform.position.y += 0.010f;

    SkeletonPose handoffPose = calibrationPose;
    handoffPose.sourceBones[4].position.y += 0.020f; // neck
    handoffPose.sourceBones[5].position.y += 0.030f; // head
    handoffPose.sourceBones[10].position.x += 0.015f; // right hand
    handoffPose.sourceBones[15].position.x -= 0.015f; // left hand
    GtaSaRagdollPoseCalibration handoffCalibration{};
    assert(CalibrateGtaSaRagdollPose(
        handoffPose, handoffController, handoffCalibration));
    std::array<Transform, kGtaSaBoneCount> handoffReconstruction{};
    assert(BuildGtaSaRagdollPose(
        handoffController, handoffCalibration, handoffReconstruction));
    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        const Transform& original = handoffPose.sourceBones[i];
        const Transform& reconstructed = handoffReconstruction[i];
        assert(std::sqrt(
            (original.position.x-reconstructed.position.x)*(original.position.x-reconstructed.position.x) +
            (original.position.y-reconstructed.position.y)*(original.position.y-reconstructed.position.y) +
            (original.position.z-reconstructed.position.z)*(original.position.z-reconstructed.position.z)
        ) < 1.0e-4f);
        const float dot =
            original.rotation.x*reconstructed.rotation.x +
            original.rotation.y*reconstructed.rotation.y +
            original.rotation.z*reconstructed.rotation.z +
            original.rotation.w*reconstructed.rotation.w;
        assert(std::fabs(std::fabs(dot)-1.0f) < 1.0e-4f);
    }

    // Rebuild a complete hierarchy: the two extra nodes model head and
    // hand children that are not direct physics proxies. They must follow
    // their moved parents using their captured local transforms.
    SkeletonPose hierarchyPose = calibrationPose;
    hierarchyPose.hanimNodeCount = 26;
    const std::array<std::int32_t, kGtaSaBoneCount> mappedParents = {{
        -1, 0, 1, 2, 3, 4, 3, 6, 7, 8, 9, 3,
        11, 12, 13, 14, 0, 16, 17, 18, 0, 20, 21, 22
    }};
    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        hierarchyPose.hanimNodeTags[i] = kGtaSaBoneTags[i];
        hierarchyPose.hanimParentIndices[i] = mappedParents[i];
        if (mappedParents[i] < 0) {
            hierarchyPose.hanimLocalTransforms[i] = calibrationPose.sourceBones[i];
        } else {
            assert(WorldToLocalTransform(
                calibrationPose.sourceBones[i],
                calibrationPose.sourceBones[static_cast<std::size_t>(mappedParents[i])],
                hierarchyPose.hanimLocalTransforms[i]));
        }
    }
    hierarchyPose.hanimNodeTags[24] = 700;
    hierarchyPose.hanimNodeTags[25] = 701;
    hierarchyPose.hanimParentIndices[24] = 5;
    hierarchyPose.hanimParentIndices[25] = 10;
    hierarchyPose.hanimLocalTransforms[24].position = {1.0f, 0.0f, 0.0f};
    hierarchyPose.hanimLocalTransforms[24].rotation = {};
    hierarchyPose.hanimLocalTransforms[25].position = {0.0f, 1.0f, 0.0f};
    hierarchyPose.hanimLocalTransforms[25].rotation = {};

    auto movedBoneTargets = calibrationPose.sourceBones;
    const float sin45 = std::sin(45.0f * 3.1415926535f / 180.0f);
    const float cos45 = std::cos(45.0f * 3.1415926535f / 180.0f);
    movedBoneTargets[5].position.x += 3.0f;
    movedBoneTargets[5].rotation = {0.0f, 0.0f, sin45, cos45};
    std::array<Transform, kMaxHAnimNodes> propagatedPose{};
    assert(BuildHAnimHierarchyPose(
        hierarchyPose, movedBoneTargets, propagatedPose));
    for (std::size_t i = 0; i < kGtaSaBoneCount; ++i) {
        assert(std::fabs(
            propagatedPose[i].position.x - movedBoneTargets[i].position.x) < 1.0e-4f);
        assert(std::fabs(
            propagatedPose[i].position.y - movedBoneTargets[i].position.y) < 1.0e-4f);
        assert(std::fabs(
            propagatedPose[i].position.z - movedBoneTargets[i].position.z) < 1.0e-4f);
    }
    assert(std::fabs(
        propagatedPose[24].position.x - movedBoneTargets[5].position.x) < 1.0e-4f);
    assert(std::fabs(
        propagatedPose[24].position.y - (movedBoneTargets[5].position.y + 1.0f)) < 1.0e-4f);
    assert(std::fabs(
        propagatedPose[25].position.x - calibrationPose.sourceBones[10].position.x) < 1.0e-4f);
    assert(std::fabs(
        propagatedPose[25].position.y - (calibrationPose.sourceBones[10].position.y + 1.0f)) < 1.0e-4f);

    // Refresh animated muscle targets without replacing the persistent
    // controller's body transforms, velocities, or calibrated joint anchors.
    SkeletonPose animatedTargetPose = calibrationPose;
    animatedTargetPose.parts[1].rotation = {0.0f, 0.0f, 0.70710678f, 0.70710678f};
    const Vec3 leftThighPositionBefore =
        boundController.Part(1).transform.position;
    const Vec3 leftHipAnchorBefore =
        boundController.Joint(0).parentAnchor;
    assert(UpdateControllerMuscleTargetsFromSkeletonPose(
        boundController, animatedTargetPose));
    assert(std::fabs(
        boundController.Joint(0).targetRelativeRotation.z - 0.70710678f) < 1.0e-4f);
    assert(std::fabs(
        boundController.Part(1).transform.position.x - leftThighPositionBefore.x) < 1.0e-6f);
    assert(std::fabs(
        boundController.Part(1).transform.position.y - leftThighPositionBefore.y) < 1.0e-6f);
    assert(std::fabs(
        boundController.Part(1).transform.position.z - leftThighPositionBefore.z) < 1.0e-6f);
    assert(boundController.Joint(0).parentAnchor.x == leftHipAnchorBefore.x);
    assert(boundController.Joint(0).parentAnchor.y == leftHipAnchorBefore.y);
    assert(boundController.Joint(0).parentAnchor.z == leftHipAnchorBefore.z);

    SkeletonPose invalidTargetPose = animatedTargetPose;
    invalidTargetPose.valid = false;
    const Quat targetBeforeReject =
        boundController.Joint(0).targetRelativeRotation;
    assert(!UpdateControllerMuscleTargetsFromSkeletonPose(
        boundController, invalidTargetPose));
    assert(boundController.Joint(0).targetRelativeRotation.z ==
           targetBeforeReject.z);

    float verifiedMass = 0.0f;
    for (std::size_t i = 0; i < kPartCount; ++i) {
        const BodyPart& body = boundController.Part(i);
        verifiedMass += body.mass;
        assert(body.radius > 0.0f && body.halfLength >= 0.0f);
        const float axisLength = std::sqrt(
            body.capsuleAxisLocal.x * body.capsuleAxisLocal.x +
            body.capsuleAxisLocal.y * body.capsuleAxisLocal.y +
            body.capsuleAxisLocal.z * body.capsuleAxisLocal.z);
        assert(std::fabs(axisLength - 1.0f) < 1.0e-4f);
    }
    assert(std::fabs(verifiedMass - 67.5f) < 1.0e-4f);

    const Vec3 hipLocal = calibrationPose.jointAnchors[0].childLocal;
    const Vec3 kneeLocal = calibrationPose.jointAnchors[1].parentLocal;
    const Vec3 delta{ kneeLocal.x-hipLocal.x, kneeLocal.y-hipLocal.y, kneeLocal.z-hipLocal.z };
    const float deltaLength = std::sqrt(delta.x*delta.x+delta.y*delta.y+delta.z*delta.z);
    const Vec3 expected{delta.x/deltaLength,delta.y/deltaLength,delta.z/deltaLength};
    const Vec3 actual = boundController.Part(1).capsuleAxisLocal;
    assert(expected.x*actual.x+expected.y*actual.y+expected.z*actual.z > 0.999f);

    for (std::size_t i = 0; i < kJointCount; ++i) {
        assert(boundController.Joint(i).parentAnchor.x ==
               calibrationPose.jointAnchors[i].parentLocal.x);
        assert(boundController.Joint(i).childAnchor.x ==
               calibrationPose.jointAnchors[i].childLocal.x);
    }

    SkeletonPose invalidBindingPose = calibrationPose;
    invalidBindingPose.jointAnchors[4].valid = false;
    ActiveRagdollController rejectedController;
    const Vec3 originalPelvis = rejectedController.Part(0).transform.position;
    SkeletonControllerBindingDiagnostics rejectedBindingDiagnostics{};
    assert(!InitializeControllerFromSkeletonPose(
        rejectedController, invalidBindingPose, &rejectedBindingDiagnostics));
    assert(rejectedController.Part(0).transform.position.x == originalPelvis.x);
    assert(rejectedController.Part(0).transform.position.y == originalPelvis.y);
    assert(rejectedController.Part(0).transform.position.z == originalPelvis.z);

    assert(pose.parts[0].position.x == 0.0f);
    assert(std::fabs(pose.parts[1].position.z + 3.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[2].position.y - 0.5f) < 1.0e-4f);
    assert(std::fabs(pose.parts[4].position.z + 3.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[7].position.z - 1.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[8].position.z - 2.6666667f) < 1.0e-4f);
    assert(std::fabs(pose.parts[9].position.z - 4.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[10].position.z - 5.3333333f) < 1.0e-4f);
    assert(std::fabs(pose.parts[11].position.z - 7.5f) < 1.0e-4f);
    assert(std::fabs(pose.parts[12].position.z - 8.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[13].position.x + 1.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[14].position.x + 3.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[15].position.x + 4.5f) < 1.0e-4f);
    assert(std::fabs(pose.parts[16].position.x + 6.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[17].position.x - 1.0f) < 1.0e-4f);
    assert(std::fabs(pose.parts[20].position.x - 6.0f) < 1.0e-4f);
    assert(pose.jointAnchors[0].valid);
    assert(std::fabs(pose.jointAnchors[0].position.x + 1.0f) < 1.0e-4f);
    assert(std::fabs(pose.jointAnchors[1].position.z + 5.0f) < 1.0e-4f);
    assert(std::fabs(pose.jointAnchors[2].position.z + 6.0f) < 1.0e-4f);
    assert(std::fabs(pose.jointAnchors[7].position.z - 2.0f) < 1.0e-4f);
    assert(std::fabs(pose.jointAnchors[8].position.z - 3.3333333f) < 1.0e-4f);
    assert(std::fabs(pose.jointAnchors[9].position.z - 4.6666667f) < 1.0e-4f);
    assert(std::fabs(pose.jointAnchors[10].position.z - 6.0f) < 1.0e-4f);
    assert(std::fabs(pose.jointAnchors[13].position.x + 2.0f) < 1.0e-4f);

    source[0].rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    SkeletonPose rejected{};
    assert(!BuildSkeletonPose(source, rejected));
    assert(!rejected.valid);

    source[0].rotation = {};
    source[2].position.x = std::numeric_limits<float>::quiet_NaN();
    assert(!BuildSkeletonPose(source, rejected));

    // RenderWare/CMatrix basis columns encode local +X/+Y/+Z as
    // right/up/at. A +90 degree Z rotation must yield these columns.
    const float halfSqrt = std::sqrt(0.5f);
    const Vec3 rwRight{0.0f, 1.0f, 0.0f};
    const Vec3 rwForward{-1.0f, 0.0f, 0.0f};
    const Vec3 rwWorldUp{0.0f, 0.0f, 1.0f};
    Quat basisRotation{};
    assert(QuaternionFromBasis(rwRight, rwForward, rwWorldUp, basisRotation));
    assert(std::fabs(basisRotation.x) < 1.0e-4f);
    assert(std::fabs(basisRotation.y) < 1.0e-4f);
    assert(std::fabs(basisRotation.z - halfSqrt) < 1.0e-4f);
    assert(std::fabs(basisRotation.w - halfSqrt) < 1.0e-4f);

    auto rotateByQuaternion = [](const Quat& q, const Vec3& v) {
        const Vec3 qv{q.x, q.y, q.z};
        const Vec3 cross1{
            qv.y*v.z - qv.z*v.y,
            qv.z*v.x - qv.x*v.z,
            qv.x*v.y - qv.y*v.x
        };
        const Vec3 cross2{
            qv.y*cross1.z - qv.z*cross1.y,
            qv.z*cross1.x - qv.x*cross1.z,
            qv.x*cross1.y - qv.y*cross1.x
        };
        return Vec3{
            v.x + 2.0f*(q.w*cross1.x + cross2.x),
            v.y + 2.0f*(q.w*cross1.y + cross2.y),
            v.z + 2.0f*(q.w*cross1.z + cross2.z)
        };
    };
    auto toWorldPoint = [&](const Transform& frame, const Vec3& local) {
        const Vec3 rotated = rotateByQuaternion(frame.rotation, local);
        return Vec3{
            frame.position.x + rotated.x,
            frame.position.y + rotated.y,
            frame.position.z + rotated.z
        };
    };
    auto distanceBetween = [](const Vec3& a, const Vec3& b) {
        const float x = a.x - b.x;
        const float y = a.y - b.y;
        const float z = a.z - b.z;
        return std::sqrt(x*x + y*y + z*z);
    };
    const auto& defaultJoints = DefaultJointLayout();
    for (std::size_t i = 0; i < kJointCount; ++i) {
        const SkeletonJointAnchor& anchor = pose.jointAnchors[i];
        assert(anchor.valid);
        const JointDefinition& joint = defaultJoints[i];
        const Vec3 fromParent = toWorldPoint(pose.parts[joint.parent], anchor.parentLocal);
        const Vec3 fromChild = toWorldPoint(pose.parts[joint.child], anchor.childLocal);
        assert(distanceBetween(fromParent, anchor.position) < 1.0e-4f);
        assert(distanceBetween(fromChild, anchor.position) < 1.0e-4f);
    }

    const Vec3 rotatedX = rotateByQuaternion(basisRotation, {1.0f, 0.0f, 0.0f});
    const Vec3 rotatedY = rotateByQuaternion(basisRotation, {0.0f, 1.0f, 0.0f});
    const Vec3 rotatedZ = rotateByQuaternion(basisRotation, {0.0f, 0.0f, 1.0f});
    assert(std::fabs(rotatedX.x - rwRight.x) < 1.0e-4f);
    assert(std::fabs(rotatedX.y - rwRight.y) < 1.0e-4f);
    assert(std::fabs(rotatedY.x - rwForward.x) < 1.0e-4f);
    assert(std::fabs(rotatedY.y - rwForward.y) < 1.0e-4f);
    assert(std::fabs(rotatedZ.z - rwWorldUp.z) < 1.0e-4f);
    Quat rejectedBasis{};
    assert(!QuaternionFromBasis(rwRight, rwForward, {0.0f, 0.0f, -1.0f}, rejectedBasis));

    // Relative basis uses R_reference^T * R_target. This +90 degree Z
    // rotation should preserve a clear, right-handed axis mapping.
    const std::array<Vec3, 3> identityAxes = {{
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    }};
    const std::array<Vec3, 3> rotatedAxes = {{
        {0.0f, 1.0f, 0.0f},
        {-1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    }};
    std::array<float, 9> relativeBasis{};
    assert(RelativeBasis(identityAxes, rotatedAxes, relativeBasis));
    const std::array<float, 9> expectedRelative = {{
        0.0f, -1.0f, 0.0f,
        1.0f,  0.0f, 0.0f,
        0.0f,  0.0f, 1.0f
    }};
    for (std::size_t i = 0; i < relativeBasis.size(); ++i) {
        assert(std::fabs(relativeBasis[i] - expectedRelative[i]) < 1.0e-4f);
    }

    auto degenerateAxes = identityAxes;
    degenerateAxes[1] = {0.0f, 0.0f, 0.0f};
    assert(!RelativeBasis(degenerateAxes, rotatedAxes, relativeBasis));

    // A world-space child 1 unit along a parent's rotated local X axis
    // must return to (1, 0, 0) in parent-local space.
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

    // Applying one additional world transform to both bones must not change
    // the recovered parent-local offset or relative orientation.
    auto multiplyQuaternions = [](const Quat& a, const Quat& b) {
        return Quat{
            a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
            a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
            a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
            a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z
        };
    };
    Transform globalTransform{};
    globalTransform.position = {-31.0f, 44.0f, 8.0f};
    globalTransform.rotation = {
        0.0f, 0.0f,
        std::sin(22.5f * 3.1415926535f / 180.0f),
        std::cos(22.5f * 3.1415926535f / 180.0f)
    };
    auto applyGlobalTransform = [&](const Transform& localTransform) {
        Transform worldTransform{};
        const Vec3 rotated = rotateByQuaternion(
            globalTransform.rotation, localTransform.position);
        worldTransform.position = {
            rotated.x + globalTransform.position.x,
            rotated.y + globalTransform.position.y,
            rotated.z + globalTransform.position.z
        };
        worldTransform.rotation =
            multiplyQuaternions(globalTransform.rotation, localTransform.rotation);
        return worldTransform;
    };
    const Transform globallyMovedParent = applyGlobalTransform(parentWorld);
    const Transform globallyMovedChild = applyGlobalTransform(childWorld);
    Transform invariantLocal{};
    assert(WorldToLocalTransform(
        globallyMovedChild, globallyMovedParent, invariantLocal));
    assert(std::fabs(invariantLocal.position.x - 1.0f) < 1.0e-4f);
    assert(std::fabs(invariantLocal.position.y) < 1.0e-4f);
    assert(std::fabs(invariantLocal.position.z) < 1.0e-4f);
    assert(std::fabs(invariantLocal.rotation.z) < 1.0e-4f);
    assert(std::fabs(invariantLocal.rotation.w - 1.0f) < 1.0e-4f);

    // Invalid or degenerate parent/child transforms must be rejected.
    Transform invalidWorld = childWorld;
    invalidWorld.rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    assert(!WorldToLocalTransform(invalidWorld, parentWorld, childLocal));
    Transform invalidParent = parentWorld;
    invalidParent.rotation = {0.0f, 0.0f, 0.0f, 0.0f};
    assert(!WorldToLocalTransform(childWorld, invalidParent, childLocal));
    invalidParent = parentWorld;
    invalidParent.position.x = std::numeric_limits<float>::quiet_NaN();
    assert(!WorldToLocalTransform(childWorld, invalidParent, childLocal));

    ActiveRagdollController contactDiagnosticController = boundController;
    ControllerSettings contactDiagnosticSettings{};
    contactDiagnosticSettings.gravity = {0.0f, 0.0f, 0.0f};
    contactDiagnosticSettings.groundCollision = false;
    contactDiagnosticSettings.bodyCollision = true;
    contactDiagnosticSettings.muscleMotors = false;
    contactDiagnosticController.SetSettings(contactDiagnosticSettings);
    StepStats contactStats{};
    assert(contactDiagnosticController.Step(kFixedStep, &contactStats));
    assert(contactStats.finite);
    // The 163 non-local pairs exclude the intentional Spine2/Head proxy
    // overlap and three opposing distal-leg pairs; each is checked in three
    // coupled constraint passes.
    assert(contactStats.bodyPairsTested == 489);
    assert(std::isfinite(contactStats.maxJointAnchorError));
    assert(std::isfinite(contactStats.maxBodyPenetration));
    assert(std::isfinite(contactStats.maxResidualBodyPenetration));
    assert(std::isfinite(contactStats.maxTargetPositionError));
    assert(contactStats.worstJointIndex <= kJointCount);
    assert(contactStats.worstBodyPartA <= kPartCount);
    assert(contactStats.worstBodyPartB <= kPartCount);

    std::cout << "Newdoll skeleton bridge tests passed: 24 tags mapped to 21 controller parts.\n";
    return 0;
}
