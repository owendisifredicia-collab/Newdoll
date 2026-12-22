#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>

#include "src/active_ragdoll.hpp"

MYMODCFG(net.owendisifredicia.newdoll, Newdoll, 0.1, Owen)

ON_MOD_LOAD()
{
    logger->SetTag("Newdoll");

    const bool enabled = cfg->GetBool("enabled", true, "General");
    const bool debug = cfg->GetBool("debug", true, "General");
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
    logger->Info("Read-only GTA SA HAnim probe compiled; no ped hook or matrix write-back is active.");

    if (debug) {
        for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
            logger->Info("Part %02u: %s", static_cast<unsigned>(i), newdoll::PartName(i));
        }
    }
}
