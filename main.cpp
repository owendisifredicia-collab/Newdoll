#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>

#include <aml-psdk/game_sa/Events.h>
#include <aml-psdk/game_sa/entity/Ped.h>

#include "src/active_ragdoll.hpp"
#include "src/skeleton_bridge.hpp"

#include <array>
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
bool gProbeBodyCollision = true;

void LogBoth(const char* format, ...);

void RunBodyCollisionProbe(newdoll::ActiveRagdollController& controller)
{
    newdoll::ControllerSettings settings{};
    settings.gravity = {0.0f, 0.0f, 0.0f};
    settings.groundCollision = false;
    settings.bodyCollision = true;
    settings.muscleMotors = false;
    settings.linearDamping = 0.0f;
    settings.angularDamping = 0.0f;
    controller.SetSettings(settings);

    std::array<newdoll::Vec3, newdoll::kPartCount> before{};
    for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
        before[i] = controller.Part(i).transform.position;
    }

    newdoll::StepStats stats{};
    const bool stepped = controller.Step(newdoll::kFixedStep, &stats);

    float maxPartShift = 0.0f;
    for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
        const auto& after = controller.Part(i).transform.position;
        const float dx = after.x - before[i].x;
        const float dy = after.y - before[i].y;
        const float dz = after.z - before[i].z;
        const float shift = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (shift > maxPartShift) maxPartShift = shift;
    }

    LogBoth(
        "BodyCollision runtime probe: enabled=1 Step=%d substeps=%u testedPairs=%u contacts=%u maxPartShift=%.5f gu finite=%d (temporary pose only; game matrix write-back=0).",
        stepped ? 1 : 0,
        static_cast<unsigned>(stats.substeps),
        static_cast<unsigned>(stats.bodyPairsTested),
        static_cast<unsigned>(stats.bodyContacts),
        maxPartShift,
        stats.finite ? 1 : 0
    );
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
} // namespace

ON_MOD_LOAD()
{
    logger->SetTag("Newdoll");
    OpenFileLog();

    const bool enabled = cfg->GetBool("enabled", true, "General");
    const bool debug = cfg->GetBool("debug", true, "General");
    const bool probePlayerSkeleton =
        cfg->GetBool("probe_player_skeleton", false, "Diagnostics");
    gLogBoneOrientations =
        cfg->GetBool("log_bone_orientations", true, "Diagnostics");
    gLogJointAnchors =
        cfg->GetBool("log_joint_anchors", true, "Diagnostics");
    gLogControllerBinding =
        cfg->GetBool("log_controller_binding", true, "Diagnostics");
    gProbeBodyCollision =
        cfg->GetBool("probe_body_collision", true, "Diagnostics");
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
    LogBoth("Skeleton sampler is read-only; diagnostic physics steps never write matrices back to GTA.");
    LogBoth("Body-collision runtime probe %s.", gProbeBodyCollision ? "enabled" : "disabled");

    if (probePlayerSkeleton) {
        Events::pedPreRenderEvent += [](CPed* ped) {
            if (!ped || !ped->IsPlayer()) return;

            // PreRenderAfterTest has already updated the ped's HAnim matrices.
            // Sample infrequently to keep the diagnostic cheap and readable.
            static unsigned int playerPreRenderCount = 0;
            if (++playerPreRenderCount < 120) return;
            playerPreRenderCount = 0;

            newdoll::SkeletonPose pose{};
            newdoll::SkeletonProbeDiagnostics diagnostics{};
            if (!newdoll::CaptureGtaSaSkeletonPose(ped, pose, &diagnostics)) {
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
                return;
            }

            if (gLogControllerBinding || gProbeBodyCollision) {
                static unsigned int bindingSampleCount = 0;
                const bool logBinding =
                    gLogControllerBinding && ((bindingSampleCount++ % 3u) == 0u);
                if (logBinding || gProbeBodyCollision) {
                    newdoll::ActiveRagdollController calibrationController;
                    newdoll::SkeletonControllerBindingDiagnostics binding{};
                    if (newdoll::InitializeControllerFromSkeletonPose(
                            calibrationController, pose, &binding)) {
                        if (logBinding) {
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
                        }
                        if (gProbeBodyCollision) {
                            RunBodyCollisionProbe(calibrationController);
                        }
                    } else {
                        LogBoth(
                            "Controller pose binding FAILED: %u/%u parts, %u/%u joints, %u axes, %u spheres, mass %.2f kg, spans %.3f-%.3f gu, max anchor mismatch %.6f.",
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
        LogBoth("Player HAnim diagnostic enabled; sampling every 120 player pre-render callbacks.");
    }

    if (debug) {
        for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
            LogBoth("Part %02u: %s", static_cast<unsigned>(i), newdoll::PartName(i));
        }
    }
}
