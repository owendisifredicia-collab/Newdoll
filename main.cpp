#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>

#include <aml-psdk/game_sa/Events.h>
#include <aml-psdk/game_sa/entity/Ped.h>

#include "src/active_ragdoll.hpp"
#include "src/skeleton_bridge.hpp"
#include "src/delirium_bridge.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <ctime>
#include <string>

MYMODCFG(net.owendisifredicia.newdoll, Newdoll, 0.1, Owen)

namespace {
FILE* gLogFile = nullptr;
bool gLogBoneOrientations = true;
bool gLogJointAnchors = true;
bool gLogControllerBinding = true;
bool gLogSkeletonDiagnostics = false;
bool gPersistentPhysics = true;
bool gRagdollOnDeath = true;
bool gRagdollTestMode = false;
bool gUseDeliriumEngine = true;
bool gDeliriumRagdollActive = false;
bool gDeliriumFailedForPed = false;
bool gPlayerRagdollActive = false;
bool gRagdollWriteBackLogged = false;

newdoll::GtaSaRagdollPoseCalibration gPlayerRagdollCalibration{};
newdoll::ActiveRagdollController gPlayerPhysicsController;
CPed* gPlayerPhysicsPed = nullptr;
bool gPlayerPhysicsReady = false;
bool gHavePlayerPhysicsTick = false;
std::chrono::steady_clock::time_point gLastPlayerPhysicsTick{};
std::chrono::steady_clock::time_point gLastDeliriumTick{};

std::uint32_t gPhysicsFrameCount = 0;
std::uint32_t gPhysicsSubsteps = 0;
std::uint32_t gPhysicsPairsTested = 0;
std::uint32_t gPhysicsContacts = 0;
std::uint32_t gPhysicsClampedAnchors = 0;
std::uint32_t gPhysicsWorstJoint = static_cast<std::uint32_t>(newdoll::kJointCount);
std::uint32_t gPhysicsWorstPartA = static_cast<std::uint32_t>(newdoll::kPartCount);
std::uint32_t gPhysicsWorstPartB = static_cast<std::uint32_t>(newdoll::kPartCount);
std::uint32_t gPhysicsResidualPartA = static_cast<std::uint32_t>(newdoll::kPartCount);
std::uint32_t gPhysicsResidualPartB = static_cast<std::uint32_t>(newdoll::kPartCount);
float gPhysicsMaxJointError = 0.0f;
float gPhysicsMaxPenetration = 0.0f;
float gPhysicsMaxResidualPenetration = 0.0f;
float gPhysicsMaxTargetPositionError = 0.0f;
float gPhysicsMaxTargetInterpolationError = 0.0f;
float gPhysicsMaxRequestedTargetSpeed = 0.0f;
float gPhysicsMaxRequestedPositionAcceleration = 0.0f;
std::uint32_t gPhysicsWorstTargetPart = static_cast<std::uint32_t>(newdoll::kPartCount);
std::uint32_t gPhysicsWorstInterpolationPart = static_cast<std::uint32_t>(newdoll::kPartCount);
std::uint32_t gPhysicsWorstAccelerationPart = static_cast<std::uint32_t>(newdoll::kPartCount);
std::uint32_t gPhysicsTargetSpeedClampEvents = 0;
std::uint32_t gPhysicsPositionAccelerationClampEvents = 0;
float gPhysicsMaxPartShift = 0.0f;
float gPhysicsTotalDelta = 0.0f;

void LogBoth(const char* format, ...);

bool ActivatePlayerRagdoll(
    const newdoll::SkeletonPose& pose,
    bool keepAnimationMuscles)
{
    if (!pose.valid || gPlayerRagdollActive) return false;

    if (gUseDeliriumEngine && !gDeliriumFailedForPed &&
        newdoll::DeliriumEngineAvailable() && gPlayerPhysicsPed) {
        if (newdoll::StartDeliriumRagdoll(gPlayerPhysicsPed, pose, keepAnimationMuscles)) {
            gDeliriumRagdollActive = true;
            gPlayerRagdollActive = true;
            gLastDeliriumTick = std::chrono::steady_clock::now();
            gRagdollWriteBackLogged = false;
            LogBoth("OPEN DELIRIUM++ ACTIVE: native 21-part ragdoll bound to %u GTA SA HAnim nodes; mode=%s.",
                static_cast<unsigned>(pose.hanimNodeCount),
                keepAnimationMuscles ? "living animation follow" : "dead relaxed");
            return true;
        }
        LogBoth("WARNING: Open Delirium++ rejected this HAnim pose; legacy Newdoll controller will be used (native Delirium is NOT active).");
    }

    if (!gPlayerPhysicsReady) return false;

    // The shadow controller follows animation approximately. Recalibrate the
    // reduced physics skeleton against the exact current animation pose at
    // ownership handoff so the first physics-owned frame cannot reshape CJ.
    newdoll::GtaSaRagdollPoseCalibration handoffCalibration{};
    if (!newdoll::CalibrateGtaSaRagdollPose(
            pose, gPlayerPhysicsController, handoffCalibration)) {
        LogBoth("ERROR: Ragdoll handoff calibration failed; animation ownership retained.");
        return false;
    }
    gPlayerRagdollCalibration = handoffCalibration;

    auto settings = gPlayerPhysicsController.Settings();
    settings.gravity = {0.0f, 0.0f, -9.81f};
    settings.groundHeight = std::min(
        pose.parts[3].position.z,
        pose.parts[6].position.z) - 0.08f;
    settings.groundCollision = true;
    settings.bodyCollision = true;
    // A living test ragdoll must keep tracking the current GTA animation pose.
    // Otherwise every limb loses its joint target at handoff and gravity folds
    // the whole upper body into a passive mannequin while CJ keeps walking.
    settings.muscleMotors = keepAnimationMuscles;
    if (keepAnimationMuscles) {
        settings.positionMuscleStiffness = 18.0f;
        settings.positionMuscleDamping = 6.0f;
        settings.maxPositionAcceleration = 45.0f;

        // Softer rotational motors retain gait/pose while allowing physics to
        // deflect each segment. Dead-ped ragdolls remain fully passive.
        for (std::size_t i = 0; i < newdoll::kJointCount; ++i) {
            auto joint = gPlayerPhysicsController.Joint(i);
            joint.stiffness = 18.0f;
            joint.damping = 6.0f;
            joint.maxAngularAcceleration = 32.0f;
            if (!gPlayerPhysicsController.SetJoint(i, joint)) {
                LogBoth("ERROR: Could not configure active-ragdoll muscle joint %u.", static_cast<unsigned>(i));
                return false;
            }
        }
    } else {
        settings.positionMuscleStiffness = 0.0f;
        settings.positionMuscleDamping = 0.0f;
        settings.maxPositionAcceleration = 0.0f;
    }
    gPlayerPhysicsController.SetSettings(settings);

    auto& pelvis = gPlayerPhysicsController.MutablePart(0);
    pelvis.angularVelocity.x += 1.10f;
    pelvis.velocity.y += 0.25f;
    auto& chest = gPlayerPhysicsController.MutablePart(10);
    chest.angularVelocity.x += 0.65f;

    gPlayerRagdollActive = true;
    gRagdollWriteBackLogged = false;
    LogBoth("LEGACY FALLBACK ACTIVE (native Delirium inactive): gravity=%.2f, ground=%.3f, 21 parts, 20 joints, 24 mapped HAnim bones; animation muscles=%s; handoff rest pose calibrated.", settings.gravity.z, settings.groundHeight, keepAnimationMuscles ? "soft-active" : "passive");
    return true;
}

void ResetPhysicsSummary()
{
    gPhysicsFrameCount = 0;
    gPhysicsSubsteps = 0;
    gPhysicsPairsTested = 0;
    gPhysicsContacts = 0;
    gPhysicsClampedAnchors = 0;
    gPhysicsWorstJoint = static_cast<std::uint32_t>(newdoll::kJointCount);
    gPhysicsWorstPartA = static_cast<std::uint32_t>(newdoll::kPartCount);
    gPhysicsWorstPartB = static_cast<std::uint32_t>(newdoll::kPartCount);
    gPhysicsResidualPartA = static_cast<std::uint32_t>(newdoll::kPartCount);
    gPhysicsResidualPartB = static_cast<std::uint32_t>(newdoll::kPartCount);
    gPhysicsMaxJointError = 0.0f;
    gPhysicsMaxPenetration = 0.0f;
    gPhysicsMaxResidualPenetration = 0.0f;
    gPhysicsMaxTargetPositionError = 0.0f;
    gPhysicsMaxTargetInterpolationError = 0.0f;
    gPhysicsMaxRequestedTargetSpeed = 0.0f;
    gPhysicsMaxRequestedPositionAcceleration = 0.0f;
    gPhysicsWorstTargetPart = static_cast<std::uint32_t>(newdoll::kPartCount);
    gPhysicsWorstInterpolationPart = static_cast<std::uint32_t>(newdoll::kPartCount);
    gPhysicsWorstAccelerationPart = static_cast<std::uint32_t>(newdoll::kPartCount);
    gPhysicsTargetSpeedClampEvents = 0;
    gPhysicsPositionAccelerationClampEvents = 0;
    gPhysicsMaxPartShift = 0.0f;
    gPhysicsTotalDelta = 0.0f;
}

bool AdvancePersistentPlayerPhysics(
    CPed* ped,
    const newdoll::SkeletonPose& pose,
    std::chrono::steady_clock::time_point now)
{
    if (!ped || !pose.valid) return false;

    if (gPlayerPhysicsPed != ped) {
        gPlayerPhysicsPed = ped;
        gPlayerPhysicsReady = false;
        gHavePlayerPhysicsTick = false;
        if (gDeliriumRagdollActive) newdoll::StopDeliriumRagdoll();
        gDeliriumRagdollActive = false;
        gDeliriumFailedForPed = false;
        gPlayerRagdollActive = false;
        gRagdollWriteBackLogged = false;
        gPlayerRagdollCalibration = {};
        ResetPhysicsSummary();
    }

    if (!gPlayerPhysicsReady) {
        newdoll::ActiveRagdollController initialController;
        newdoll::SkeletonControllerBindingDiagnostics binding{};
        if (!newdoll::InitializeControllerFromSkeletonPose(
                initialController, pose, &binding)) {
            return false;
        }

        newdoll::ControllerSettings settings{};
        // The sampled pose is ped-local. Keep this shadow simulation free of
        // world gravity/floor contact until a world-space ped transform and
        // safe skeleton write-back are implemented.
        settings.gravity = {0.0f, 0.0f, 0.0f};
        settings.groundCollision = false;
        settings.bodyCollision = true;
        settings.muscleMotors = true;
        initialController.SetSettings(settings);

        newdoll::GtaSaRagdollPoseCalibration initialCalibration{};
        if (!newdoll::CalibrateGtaSaRagdollPose(
                pose, initialController, initialCalibration)) {
            LogBoth("ERROR: Source-bone rest calibration failed; ragdoll handoff blocked to preserve CJ shape.");
            return false;
        }

        gPlayerPhysicsController = initialController;
        gPlayerRagdollCalibration = initialCalibration;
        gPlayerPhysicsPed = ped;
        gPlayerPhysicsReady = true;
        gLastPlayerPhysicsTick = now;
        gHavePlayerPhysicsTick = true;
        ResetPhysicsSummary();

        if (gLogControllerBinding) {
            LogBoth(
                "Persistent player physics initialized: %u parts, %u joints, 16 capsule axes, 5 sphere proxies, mass %.2f kg, anchor mismatch %.6f; body collision=1, 60 Hz, ped-local shadow mode, matrix write-back=0.",
                static_cast<unsigned>(binding.boundPartCount),
                static_cast<unsigned>(binding.boundJointCount),
                binding.totalMassKg,
                binding.maxAnchorMismatch
            );
        } else {
            LogBoth("Persistent player physics initialized: 21 parts, 20 joints, body collision=1, 60 Hz, ped-local shadow mode, matrix write-back=0.");
        }
        return true;
    }

    float frameDelta = newdoll::kFixedStep;
    if (gHavePlayerPhysicsTick) {
        frameDelta = std::chrono::duration<float>(
            now - gLastPlayerPhysicsTick).count();
        if (!std::isfinite(frameDelta) || frameDelta < 0.0f) {
            frameDelta = 0.0f;
        }
    }
    gLastPlayerPhysicsTick = now;
    gHavePlayerPhysicsTick = true;

    // Continue sampling the live animation while an alive/test ragdoll is
    // active. This is what keeps the physics skeleton articulated during gait.
    if (gPlayerPhysicsController.Settings().muscleMotors &&
        !newdoll::UpdateControllerMuscleTargetsFromSkeletonPose(
            gPlayerPhysicsController, pose, frameDelta)) {
        LogBoth("Persistent player physics paused: invalid animation target pose.");
        gHavePlayerPhysicsTick = false;
        return false;
    }

    std::array<newdoll::Vec3, newdoll::kPartCount> before{};
    for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
        before[i] = gPlayerPhysicsController.Part(i).transform.position;
    }

    newdoll::StepStats stats{};
    if (!gPlayerPhysicsController.Step(frameDelta, &stats) ||
        !gPlayerPhysicsController.IsFinite()) {
        LogBoth("ERROR: Persistent player physics became non-finite; shadow simulation reset.");
        gPlayerPhysicsReady = false;
        gHavePlayerPhysicsTick = false;
        ResetPhysicsSummary();
        return false;
    }

    float maxPartShift = 0.0f;
    for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
        const auto& after = gPlayerPhysicsController.Part(i).transform.position;
        const float dx = after.x - before[i].x;
        const float dy = after.y - before[i].y;
        const float dz = after.z - before[i].z;
        const float shift = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (shift > maxPartShift) maxPartShift = shift;
    }

    ++gPhysicsFrameCount;
    gPhysicsSubsteps += stats.substeps;
    gPhysicsPairsTested += stats.bodyPairsTested;
    gPhysicsContacts += stats.bodyContacts;
    gPhysicsClampedAnchors += stats.clampedAnchors;
    if (stats.maxJointAnchorError > gPhysicsMaxJointError) {
        gPhysicsMaxJointError = stats.maxJointAnchorError;
        gPhysicsWorstJoint = stats.worstJointIndex;
    }
    if (stats.maxBodyPenetration > gPhysicsMaxPenetration) {
        gPhysicsMaxPenetration = stats.maxBodyPenetration;
        gPhysicsWorstPartA = stats.worstBodyPartA;
        gPhysicsWorstPartB = stats.worstBodyPartB;
    }
    if (stats.maxResidualBodyPenetration > gPhysicsMaxResidualPenetration) {
        gPhysicsMaxResidualPenetration = stats.maxResidualBodyPenetration;
        gPhysicsResidualPartA = stats.residualBodyPartA;
        gPhysicsResidualPartB = stats.residualBodyPartB;
    }
    if (stats.maxTargetPositionError > gPhysicsMaxTargetPositionError) {
        gPhysicsMaxTargetPositionError = stats.maxTargetPositionError;
        gPhysicsWorstTargetPart = stats.worstTargetPositionPartIndex;
    }
    if (stats.maxTargetInterpolationError > gPhysicsMaxTargetInterpolationError) {
        gPhysicsMaxTargetInterpolationError = stats.maxTargetInterpolationError;
        gPhysicsWorstInterpolationPart = stats.worstTargetInterpolationPartIndex;
    }
    gPhysicsMaxRequestedTargetSpeed = std::max(
        gPhysicsMaxRequestedTargetSpeed, stats.maxRequestedTargetSpeed);
    if (stats.maxRequestedPositionAcceleration > gPhysicsMaxRequestedPositionAcceleration) {
        gPhysicsMaxRequestedPositionAcceleration = stats.maxRequestedPositionAcceleration;
        gPhysicsWorstAccelerationPart = stats.worstPositionAccelerationPartIndex;
    }
    gPhysicsTargetSpeedClampEvents += stats.targetSpeedClampEvents;
    gPhysicsPositionAccelerationClampEvents += stats.positionAccelerationClampEvents;
    gPhysicsMaxPartShift = std::max(gPhysicsMaxPartShift, maxPartShift);
    gPhysicsTotalDelta += frameDelta;

    if (gPhysicsFrameCount >= 120) {
        LogBoth(
            "Persistent physics summary: frames=%u substeps=%u testedPairs=%u contacts=%u clampedAnchors=%u worstJoint=%u maxJointError=%.5f gu worstBodyPair=%u-%u peakPenetration=%.5f gu residualBodyPair=%u-%u residualPenetration=%.5f gu maxTargetPositionError=%.5f gu worstTargetPart=%u:%s maxTargetInterpolationError=%.5f gu worstInterpolationPart=%u:%s maxRequestedTargetSpeed=%.2f gu targetSpeedClampEvents=%u maxRequestedPositionAcceleration=%.2f gu/s2 worstAccelerationPart=%u:%s positionAccelerationClampEvents=%u maxPartShift=%.5f gu avgFrameDelta=%.5f finite=1 controllerRetained=1 matrixWriteBack=0.",
            static_cast<unsigned>(gPhysicsFrameCount),
            static_cast<unsigned>(gPhysicsSubsteps),
            static_cast<unsigned>(gPhysicsPairsTested),
            static_cast<unsigned>(gPhysicsContacts),
            static_cast<unsigned>(gPhysicsClampedAnchors),
            static_cast<unsigned>(gPhysicsWorstJoint),
            gPhysicsMaxJointError,
            static_cast<unsigned>(gPhysicsWorstPartA),
            static_cast<unsigned>(gPhysicsWorstPartB),
            gPhysicsMaxPenetration,
            static_cast<unsigned>(gPhysicsResidualPartA),
            static_cast<unsigned>(gPhysicsResidualPartB),
            gPhysicsMaxResidualPenetration,
            gPhysicsMaxTargetPositionError,
            static_cast<unsigned>(gPhysicsWorstTargetPart),
            gPhysicsWorstTargetPart < newdoll::kPartCount
                ? newdoll::PartName(gPhysicsWorstTargetPart) : "none",
            gPhysicsMaxTargetInterpolationError,
            static_cast<unsigned>(gPhysicsWorstInterpolationPart),
            gPhysicsWorstInterpolationPart < newdoll::kPartCount
                ? newdoll::PartName(gPhysicsWorstInterpolationPart) : "none",
            gPhysicsMaxRequestedTargetSpeed,
            static_cast<unsigned>(gPhysicsTargetSpeedClampEvents),
            gPhysicsMaxRequestedPositionAcceleration,
            static_cast<unsigned>(gPhysicsWorstAccelerationPart),
            gPhysicsWorstAccelerationPart < newdoll::kPartCount
                ? newdoll::PartName(gPhysicsWorstAccelerationPart) : "none",
            static_cast<unsigned>(gPhysicsPositionAccelerationClampEvents),
            gPhysicsMaxPartShift,
            gPhysicsTotalDelta / static_cast<float>(gPhysicsFrameCount)
        );
        ResetPhysicsSummary();
    }

    return true;
}

void OpenFileLog()
{
    const char* configPath = aml ? aml->GetConfigPath() : nullptr;
    if (!configPath || !*configPath) {
        logger->Error("Could not resolve AML config directory; file logging unavailable.");
        return;
    }

    const std::string path = std::string(configPath) + "/Newdoll.log";
    gLogFile = std::fopen(path.c_str(), "a");
    if (!gLogFile) {
        logger->Error("Could not open Newdoll.log in AML config directory.");
        return;
    }

    std::fprintf(gLogFile, "\n===== Newdoll session started =====\n");
    std::fflush(gLogFile);
    logger->Info("File logging enabled: %s", path.c_str());
}

void LogBoth(const char* format, ...)
{
    char message[768];
    va_list args;
    va_start(args, format);
    std::vsnprintf(message, sizeof(message), format, args);
    va_end(args);

    logger->Info("%s", message);
    if (gLogFile) {
        const std::time_t now = std::time(nullptr);
        std::tm local{};
        localtime_r(&now, &local);
        char stamp[32];
        std::strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &local);
        std::fprintf(gLogFile, "[%s] %s\n", stamp, message);
        std::fflush(gLogFile);
    }
}
 
void DeliriumLogForward(const char* message)
{
    LogBoth("[Open Delirium++] %s", message ? message : "(empty log message)");
}
} // namespace

ON_MOD_LOAD()
{
    logger->SetTag("Newdoll");
    OpenFileLog();

    const bool enabled = cfg->GetBool("enabled", true, "General");
    const bool debug = cfg->GetBool("debug", true, "General");
    const bool probePlayerSkeleton =
        cfg->GetBool("probe_player_skeleton", false, "Diagnostics");
    gLogSkeletonDiagnostics = probePlayerSkeleton;
    gLogBoneOrientations =
        cfg->GetBool("log_bone_orientations", true, "Diagnostics");
    gLogJointAnchors =
        cfg->GetBool("log_joint_anchors", true, "Diagnostics");
    gLogControllerBinding =
        cfg->GetBool("log_controller_binding", true, "Diagnostics");
    gPersistentPhysics =
        cfg->GetBool("persistent_physics", true, "Runtime");
    gRagdollOnDeath = cfg->GetBool("ragdoll_on_death", true, "Ragdoll");
    gRagdollTestMode = cfg->GetBool("ragdoll_test_mode", false, "Ragdoll");
    gUseDeliriumEngine = cfg->GetBool("use_delirium_engine", true, "Ragdoll");
    cfg->Save();

    if (!enabled) {
        LogBoth("Newdoll disabled by configuration.");
        return;
    }

    if (!newdoll::ActiveRagdollController::SelfTest()) {
        LogBoth("ERROR: Active-ragdoll core self-test failed; controller not enabled.");
        return;
    }

    LogBoth("Active-ragdoll core initialized (21 parts / 20 joints, 60 Hz).");
    LogBoth("Persistent player physics %s.", gPersistentPhysics ? "enabled" : "disabled");
    if (gUseDeliriumEngine) {
        const char* configPath = aml ? aml->GetConfigPath() : nullptr;
        if (newdoll::InitializeDeliriumEngine(configPath, DeliriumLogForward)) {
            LogBoth("Open Delirium++ runtime ready; legacy physics remains available as a safe fallback.");
        } else {
            LogBoth("Open Delirium++ runtime unavailable; this session will use the legacy Newdoll controller.");
        }
    } else {
        LogBoth("Open Delirium++ integration disabled by configuration.");
    }
    LogBoth("Idle state follows animation; death/test handoff enables physics-owned pose write-back to HAnim.");

    if (probePlayerSkeleton || gPersistentPhysics || (gUseDeliriumEngine && (gRagdollOnDeath || gRagdollTestMode))) {
        Events::pedPreRenderEvent += [](CPed* ped) {
            if (!ped || !ped->IsPlayer()) return;

            // PreRenderAfterTest has updated the ped's HAnim matrices.
            // Physics advances every callback; verbose diagnostics stay throttled.
            static unsigned int playerPreRenderCount = 0;
            const bool logPoseSample = (++playerPreRenderCount % 120u) == 0u;
            const auto now = std::chrono::steady_clock::now();

            if ((gPersistentPhysics || gUseDeliriumEngine) && gPlayerPhysicsPed != ped) {
                if (gDeliriumRagdollActive) newdoll::StopDeliriumRagdoll();
                gDeliriumRagdollActive = false;
                gDeliriumFailedForPed = false;
                gPlayerPhysicsPed = ped;
                gPlayerPhysicsReady = false;
                gHavePlayerPhysicsTick = false;
                gPlayerRagdollActive = false;
                gRagdollWriteBackLogged = false;
                gPlayerRagdollCalibration = {};
                ResetPhysicsSummary();
            }

            newdoll::SkeletonPose pose{};
            newdoll::SkeletonProbeDiagnostics diagnostics{};
            if (!newdoll::CaptureGtaSaSkeletonPose(ped, pose, &diagnostics)) {
                if (gPersistentPhysics) {
                    gLastPlayerPhysicsTick = now;
                    gHavePlayerPhysicsTick = true;
                }
                if (logPoseSample) {
                    LogBoth(
                        "HAnim probe FAILED: %s | valid bones %u/%u | world-to-local %d | tag %d | index %d | nodeID %d | hierarchy flags 0x%X nodes %d | local/raw matrix pos %.2f %.2f %.2f | ped pos %.2f %.2f %.2f",
                        newdoll::SkeletonProbeFailureName(diagnostics.failure),
                        static_cast<unsigned>(diagnostics.validBoneCount),
                        static_cast<unsigned>(newdoll::kGtaSaBoneCount),
                        diagnostics.worldToLocalApplied ? 1 : 0,
                        diagnostics.failedBoneTag,
                        diagnostics.nodeIndex,
                        diagnostics.resolvedNodeTag,
                        static_cast<unsigned>(diagnostics.hierarchyFlags),
                        diagnostics.hierarchyNodeCount,
                        diagnostics.failedMatrixPosition.x,
                        diagnostics.failedMatrixPosition.y,
                        diagnostics.failedMatrixPosition.z,
                        diagnostics.pedWorldPosition.x,
                        diagnostics.pedWorldPosition.y,
                        diagnostics.pedWorldPosition.z
                    );
                }
                return;
            }

            if (logPoseSample && gUseDeliriumEngine) {
                LogBoth(
                    "HAnim neutral bind pose %s: direct nodes=%u, skin atomics=%u, conflicts=%u, skin bones=%u, palette matches=%u, unmatched=%u, inverse failures=%u, matrix rejects=%u.",
                    pose.hanimBindPoseValid ? "READY" : "UNAVAILABLE",
                    static_cast<unsigned>(diagnostics.bindPoseDirectNodeCount),
                    static_cast<unsigned>(diagnostics.bindPoseSkinAtomicCount),
                    static_cast<unsigned>(diagnostics.bindPoseConflictCount),
                    static_cast<unsigned>(diagnostics.bindPoseSkinBoneCount),
                    static_cast<unsigned>(diagnostics.bindPosePaletteMatchCount),
                    static_cast<unsigned>(diagnostics.bindPoseUnmatchedPaletteCount),
                    static_cast<unsigned>(diagnostics.bindPoseInverseFailureCount),
                    static_cast<unsigned>(diagnostics.bindPoseMatrixRejectCount));
            }

            if (gPersistentPhysics || gUseDeliriumEngine) {
                if (gPersistentPhysics && !gDeliriumRagdollActive) {
                    AdvancePersistentPlayerPhysics(ped, pose, now);
                }

                const bool shouldActivateRagdoll =
                    !gPlayerRagdollActive &&
                    (gRagdollTestMode || (gRagdollOnDeath && !ped->IsAlive()));
                bool activatedThisFrame = false;
                if (shouldActivateRagdoll) {
                    activatedThisFrame = ActivatePlayerRagdoll(pose, ped->IsAlive());
                    if (activatedThisFrame) gLastDeliriumTick = now;
                }

                // nm_rig_take has just handed the live animation to physics.
                // Start stepping on the next render callback so its measured
                // frame delta is a real elapsed interval, not a same-frame
                // near-zero or negative duration.
                if (gDeliriumRagdollActive && !activatedThisFrame) {
                    const float frameDelta = std::chrono::duration<float>(
                        now - gLastDeliriumTick).count();
                    gLastDeliriumTick = now;
                    newdoll::DeliriumPoseFrame physicsPose{};
                    if (newdoll::DeliriumRagdollMatchesPose(pose) &&
                        newdoll::UpdateDeliriumRagdollWorld(ped, pose) &&
                        newdoll::UpdateDeliriumRagdollAnimationPose(pose) &&
                        newdoll::AdvanceDeliriumRagdoll(frameDelta, physicsPose) &&
                        newdoll::WriteGtaSaDeliriumPose(
                            ped, pose, physicsPose.matrixIndices.data(), physicsPose.nodeCount,
                            physicsPose.localRotations.data(), physicsPose.hipsRigIndex,
                            physicsPose.hipsPositionMetres, physicsPose.metresPerGameUnit)) {
                        if (!gRagdollWriteBackLogged) {
                            LogBoth("Delirium HAnim write-back active: %u/%u hierarchy nodes driven by native rig; hips and all local joint rotations committed.",
                                static_cast<unsigned>(physicsPose.nodeCount),
                                static_cast<unsigned>(pose.hanimNodeCount));
                            gRagdollWriteBackLogged = true;
                        }
                    } else {
                        LogBoth("ERROR: Delirium pose handoff/write-back failed (topology changed or invalid matrix). Releasing native rig; preserving GTA animation.");
                        newdoll::StopDeliriumRagdoll();
                        gDeliriumRagdollActive = false;
                        gDeliriumFailedForPed = true;
                        gPlayerRagdollActive = false;
                        if (gPersistentPhysics) {
                            if (!gPlayerPhysicsReady) AdvancePersistentPlayerPhysics(ped, pose, now);
                            ActivatePlayerRagdoll(pose, ped->IsAlive());
                        }
                    }
                } else if (!gDeliriumRagdollActive && gPersistentPhysics && gPlayerRagdollActive) {
                    if (newdoll::WriteGtaSaRagdollPose(
                            ped, pose, gPlayerPhysicsController, gPlayerRagdollCalibration)) {
                        if (!gRagdollWriteBackLogged) {
                            LogBoth("Legacy fallback HAnim write-back active: all 24 source bones committed; native Delirium remains inactive.");
                            gRagdollWriteBackLogged = true;
                        }
                    } else {
                        static unsigned int writeBackFailureCount = 0;
                        if ((writeBackFailureCount++ % 120u) == 0u)
                            LogBoth("WARNING: HAnim ragdoll write-back rejected this frame; physics controller retained.");
                    }
                }
            }

            if (!gLogSkeletonDiagnostics || !logPoseSample) return;

            if (!gPersistentPhysics && gLogControllerBinding) {
                static unsigned int bindingSampleCount = 0;
                if ((bindingSampleCount++ % 3u) == 0u) {
                    newdoll::ActiveRagdollController calibrationController;
                    newdoll::SkeletonControllerBindingDiagnostics binding{};
                    if (newdoll::InitializeControllerFromSkeletonPose(
                            calibrationController, pose, &binding)) {
                        LogBoth(
                            "Controller pose binding OK: %u/%u parts, %u/%u joints, %u measured capsule axes, %u terminal sphere proxies, mass %.2f kg, spans %.3f-%.3f gu, max anchor mismatch %.6f.",
                            static_cast<unsigned>(binding.boundPartCount),
                            static_cast<unsigned>(newdoll::kPartCount),
                            static_cast<unsigned>(binding.boundJointCount),
                            static_cast<unsigned>(newdoll::kJointCount),
                            static_cast<unsigned>(binding.measuredCapsuleAxisCount),
                            static_cast<unsigned>(binding.terminalSphereProxyCount),
                            binding.totalMassKg,
                            binding.minMeasuredSpan,
                            binding.maxMeasuredSpan,
                            binding.maxAnchorMismatch
                        );
                    } else {
                        LogBoth("Controller pose binding FAILED.");
                    }
                }
            }

            if (diagnostics.hasPelvisBasisAlignment) {
                const auto& r = diagnostics.pelvisRelativeBasis;
                LogBoth(
                    "HAnim relative basis (rows ped R/F/U; cols pelvis R/F/U): [%.3f %.3f %.3f] [%.3f %.3f %.3f] [%.3f %.3f %.3f]",
                    r[0], r[1], r[2],
                    r[3], r[4], r[5],
                    r[6], r[7], r[8]
                );
            }

            static unsigned int boneOrientationSampleCount = 0;
            const bool logThisBoneSample =
                gLogBoneOrientations &&
                diagnostics.hasBoneOrientationDiagnostics &&
                ((boneOrientationSampleCount++ % 3u) == 0u);
            if (logThisBoneSample) {
                for (std::size_t i = 0; i < newdoll::kGtaSaBoneCount; ++i) {
                    const auto& bone = diagnostics.boneOrientations[i];
                    if (!bone.hasRootRelativeBasis) continue;

                    const auto& root = bone.rootRelativeBasis;
                    const char* boneName = newdoll::GtaSaBoneName(bone.boneTag);
                    const char* parentName = bone.parentBoneTag >= 0
                        ? newdoll::GtaSaBoneName(bone.parentBoneTag)
                        : "none";

                    if (bone.hasParentRelativeBasis) {
                        const auto& parent = bone.parentRelativeBasis;
                        LogBoth(
                            "HAnim bone %s tag=%d sampled-parent=%s tag=%d direct-HAnim-parent-nodeID=%d | ped [% .3f % .3f % .3f] [% .3f % .3f % .3f] [% .3f % .3f % .3f] | parent [% .3f % .3f % .3f] [% .3f % .3f % .3f] [% .3f % .3f % .3f]",
                            boneName, bone.boneTag, parentName, bone.parentBoneTag, bone.hanimParentNodeTag,
                            root[0], root[1], root[2],
                            root[3], root[4], root[5],
                            root[6], root[7], root[8],
                            parent[0], parent[1], parent[2],
                            parent[3], parent[4], parent[5],
                            parent[6], parent[7], parent[8]
                        );
                    } else {
                        LogBoth(
                            "HAnim bone %s tag=%d sampled-parent=%s direct-HAnim-parent-nodeID=%d | ped [% .3f % .3f % .3f] [% .3f % .3f % .3f] [% .3f % .3f % .3f] | parent basis unavailable",
                            boneName, bone.boneTag, parentName, bone.hanimParentNodeTag,
                            root[0], root[1], root[2],
                            root[3], root[4], root[5],
                            root[6], root[7], root[8]
                        );
                    }

                    if (bone.hasPedLocalTransform && bone.hasParentLocalTransform) {
                        const auto& rp = bone.pedLocalPosition;
                        const auto& rq = bone.pedLocalRotation;
                        const auto& pp = bone.parentLocalPosition;
                        const auto& pq = bone.parentLocalRotation;
                        LogBoth(
                            "HAnim transform %s: ped-local p[% .3f % .3f % .3f] q[% .3f % .3f % .3f % .3f] | relative-to %s p[% .3f % .3f % .3f] q[% .3f % .3f % .3f % .3f] len=%.3f",
                            boneName,
                            rp.x, rp.y, rp.z, rq.x, rq.y, rq.z, rq.w,
                            parentName,
                            pp.x, pp.y, pp.z, pq.x, pq.y, pq.z, pq.w,
                            bone.parentSegmentLength
                        );
                    } else if (bone.hasPedLocalTransform) {
                        const auto& rp = bone.pedLocalPosition;
                        const auto& rq = bone.pedLocalRotation;
                        LogBoth(
                            "HAnim transform %s: ped-local p[% .3f % .3f % .3f] q[% .3f % .3f % .3f % .3f] | sampled-parent transform unavailable",
                            boneName, rp.x, rp.y, rp.z, rq.x, rq.y, rq.z, rq.w
                        );
                    } else {
                        LogBoth("HAnim transform %s unavailable.", boneName);
                    }
                }
            } else if (gLogBoneOrientations && !diagnostics.hasBoneOrientationDiagnostics) {
                LogBoth("HAnim per-bone relative orientation unavailable (hierarchy is not world-space or basis validation failed).");
            }

            static unsigned int jointAnchorSampleCount = 0;
            const bool logThisJointSample =
                gLogJointAnchors && ((jointAnchorSampleCount++ % 3u) == 0u);
            if (logThisJointSample) {
                const auto& layout = newdoll::DefaultJointLayout();
                for (std::size_t i = 0; i < newdoll::kJointCount; ++i) {
                    const auto& anchor = pose.jointAnchors[i];
                    if (!anchor.valid) continue;
                    const auto& joint = layout[i];
                    const auto& position = anchor.position;
                    const auto& parent = anchor.parentLocal;
                    const auto& child = anchor.childLocal;
                    LogBoth(
                        "JointAnchor %02u %s->%s center[% .3f % .3f % .3f] parentLocal[% .3f % .3f % .3f] childLocal[% .3f % .3f % .3f]",
                        static_cast<unsigned>(i),
                        newdoll::PartName(joint.parent),
                        newdoll::PartName(joint.child),
                        position.x, position.y, position.z,
                        parent.x, parent.y, parent.z,
                        child.x, child.y, child.z
                    );
                }
            }

            const auto& pelvis = pose.parts[0].position;
            const auto& head = pose.parts[12].position;
            const auto& leftFoot = pose.parts[3].position;
            const auto& rightFoot = pose.parts[6].position;
            LogBoth(
                "HAnim probe OK (ped-local, %u/%u bones, world-to-local %d): pelvis %.2f %.2f %.2f | head %.2f %.2f %.2f | feet Z %.2f / %.2f",
                static_cast<unsigned>(diagnostics.validBoneCount),
                static_cast<unsigned>(newdoll::kGtaSaBoneCount),
                diagnostics.worldToLocalApplied ? 1 : 0,
                pelvis.x, pelvis.y, pelvis.z,
                head.x, head.y, head.z,
                leftFoot.z, rightFoot.z
            );
        };
        LogBoth(
            "Player pre-render callback installed: persistent physics=%s, verbose diagnostics=%s (diagnostics every 120 callbacks).",
            gPersistentPhysics ? "on" : "off",
            probePlayerSkeleton ? "on" : "off"
        );
    }

    if (debug) {
        for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
            LogBoth("Part %02u: %s", static_cast<unsigned>(i), newdoll::PartName(i));
        }
    }
}
