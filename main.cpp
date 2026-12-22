#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>

#include <aml-psdk/game_sa/Events.h>
#include <aml-psdk/game_sa/entity/Ped.h>

#include "src/active_ragdoll.hpp"
#include "src/skeleton_bridge.hpp"

MYMODCFG(net.owendisifredicia.newdoll, Newdoll, 0.1, Owen)

ON_MOD_LOAD()
{
    logger->SetTag("Newdoll");

    const bool enabled = cfg->GetBool("enabled", true, "General");
    const bool debug = cfg->GetBool("debug", true, "General");
    const bool probePlayerSkeleton =
        cfg->GetBool("probe_player_skeleton", false, "Diagnostics");
    cfg->Save();

    if (!enabled) {
        logger->Info("Newdoll disabled by configuration.");
        return;
    }

    if (!newdoll::ActiveRagdollController::SelfTest()) {
        logger->Error("Active-ragdoll core self-test failed; controller not enabled.");
        return;
    }

    logger->Info("Active-ragdoll core initialized (21 parts / 20 joints, 60 Hz).");
    logger->Info("Skeleton sampler is read-only; no physics or matrix write-back is active.");

    if (probePlayerSkeleton) {
        Events::pedPreRenderEvent += [](CPed* ped) {
            if (!ped || !ped->IsPlayer()) return;

            // PreRenderAfterTest has already updated the ped's HAnim matrices.
            // Sample infrequently to keep the diagnostic cheap and readable.
            static unsigned int playerPreRenderCount = 0;
            if (++playerPreRenderCount < 120) return;
            playerPreRenderCount = 0;

            newdoll::SkeletonPose pose{};
            if (!newdoll::CaptureGtaSaSkeletonPose(ped, pose)) {
                logger->Info("HAnim probe: no valid player skeleton pose (missing tag or invalid matrix).");
                return;
            }

            const auto& pelvis = pose.parts[0].position;
            const auto& head = pose.parts[12].position;
            const auto& leftFoot = pose.parts[3].position;
            const auto& rightFoot = pose.parts[6].position;
            logger->Info(
                "HAnim probe OK (object-space): pelvis %.2f %.2f %.2f | head %.2f %.2f %.2f | feet Z %.2f / %.2f",
                pelvis.x, pelvis.y, pelvis.z,
                head.x, head.y, head.z,
                leftFoot.z, rightFoot.z
            );
        };
        logger->Info("Player HAnim diagnostic enabled; sampling every 120 player pre-render callbacks.");
    }

    if (debug) {
        for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
            logger->Info("Part %02u: %s", static_cast<unsigned>(i), newdoll::PartName(i));
        }
    }
}
