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
    logger->Info("Skeleton/physics game adapter is not attached yet; no ped is modified in this build.");

    if (debug) {
        for (std::size_t i = 0; i < newdoll::kPartCount; ++i) {
            logger->Info("Part %02u: %s", static_cast<unsigned>(i), newdoll::PartName(i));
        }
    }
}
