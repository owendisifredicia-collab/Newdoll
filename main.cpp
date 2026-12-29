#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>

#include <aml-psdk/game_sa/Events.h>
#include <aml-psdk/game_sa/entity/Ped.h>
#include <aml-psdk/renderware/RpAtomic.h>
#include <aml-psdk/renderware/RpClump.h>
#include <aml-psdk/renderware/RpHAnim.h>
#include <aml-psdk/renderware/RpSkin.h>
#include <aml-psdk/renderware/RwMatrix.h>

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

#include "src/nm_bridge.hpp"
#include "src/nm_data.h"

MYMODCFG(net.owendisifredicia.newdoll, Newdoll, 0.5, Owen)

namespace {
using GroundFn = float (*)(float, float, float, bool*, void*);
using VehicleFn = void* (*)(int, bool);

FILE* gLog = nullptr;
bool gOnDeath = true;
bool gOnDamage = true;
float gLastHealth = 0.0f;
bool gHealthValid = false;
NmBuild* gBase = nullptr;
GroundFn gGround = nullptr;
VehicleFn gVehicle = nullptr;
const unsigned int* gTimeMs = nullptr;

nd::Ragdoll gDoll;
nd::Skeleton gRest, gPrev;
CPed* gPed = nullptr;
unsigned int gLastMs = 0;
bool gFailed = false;

void Log(const char* format, ...) {
    char text[512];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof text, format, args);
    va_end(args);
    logger->Info("%s", text);
    if (gLog) { std::fprintf(gLog, "%s\n", text); std::fflush(gLog); }
}

RpAtomic* FindHierarchy(RpAtomic* atomic, void* data) {
    auto*& out = *static_cast<RpHAnimHierarchy**>(data);
    if (!out) out = RpSkinAtomicGetHAnimHierarchy(atomic);
    return atomic;
}

bool Read(CPed* ped, nd::Skeleton& s, std::vector<RwMatrix*>& matrices) {
    if (!ped->m_pRwClump) return false;
    RpHAnimHierarchy* h = nullptr;
    RpClumpForAllAtomics(ped->m_pRwClump, FindHierarchy, &h);
    if (!h || !h->pNodeInfo || !h->pMatrixArray || h->numNodes <= 0 || h->numNodes > 128) return false;
    if (h->flags & 0x4000) return false;
    RwMatrix* all = RpHAnimHierarchyGetMatrixArray(h);
    std::vector<int> stack;
    int current = -1;
    for (int i = 0; i < h->numNodes; ++i) {
        const RpHAnimNodeInfo& node = h->pNodeInfo[i];
        if (node.nodeIndex < 0 || node.nodeIndex >= h->numNodes) return false;
        RwMatrix& m = all[node.nodeIndex];
        const nd::Bone bone = {{{m.right.x, m.right.y, m.right.z}, {m.up.x, m.up.y, m.up.z}, {m.at.x, m.at.y, m.at.z}},
                               {m.pos.x, m.pos.y, m.pos.z}};
        for (const nd::V3& axis : {bone.R.r, bone.R.u, bone.R.a}) {
            const float l = nd::dot(axis, axis);
            if (!(l > 0.5f && l < 1.7f)) return false;
        }
        if (!std::isfinite(bone.p.x + bone.p.y + bone.p.z)) return false;
        s.tag.push_back(node.nodeID);
        s.parent.push_back(current);
        s.bone.push_back(bone);
        matrices.push_back(&m);
        if (node.flags & 2) stack.push_back(current);
        current = i;
        if (node.flags & 1) {
            current = stack.empty() ? -1 : stack.back();
            if (!stack.empty()) stack.pop_back();
        }
    }
    return true;
}

int Find(const nd::Skeleton& s, int tag) {
    for (size_t i = 0; i < s.tag.size(); ++i) if (s.tag[i] == tag) return static_cast<int>(i);
    return -1;
}

bool IsIdle(const nd::Skeleton& now, const nd::Skeleton& prev) {
    const int hips = Find(now, 1), head = Find(now, 5), foot = Find(now, 43);
    if (hips < 0 || head < 0 || foot < 0 || now.tag != prev.tag) return false;
    if (now.bone[head].p.z - now.bone[foot].p.z < 1.2f) return false;
    for (size_t i = 0; i < now.bone.size(); ++i) {
        const nd::V3 d = now.bone[i].p - prev.bone[i].p;
        if (nd::dot(d, d) > 0.005f * 0.005f) return false;
    }
    return true;
}

void OnPedPreRender(CPed* ped) {
    if (!ped || !ped->IsPlayer()) return;
    nd::Skeleton now;
    std::vector<RwMatrix*> matrices;
    if (!Read(ped, now, matrices)) return;

    const unsigned int ms = *gTimeMs;
    const float dt = gLastMs ? std::min((ms - gLastMs) / 1000.0f, 0.1f) : 0.0f;
    gLastMs = ms;
    if (ped != gPed) {
        gDoll.stop(); gRest = {}; gPrev = {}; gPed = ped; gFailed = false;
        gLastHealth = ped->m_fHealth; gHealthValid = true;
    }

    const bool dead = !ped->IsAlive();
    const bool inCar = gVehicle(-1, false) != nullptr;
    const float health = ped->m_fHealth;
    const bool tookDamage = gHealthValid && health < gLastHealth - 0.01f;
    gLastHealth = health;
    gHealthValid = true;
    const bool want = !inCar && (gDoll.active() || (gOnDeath && dead) || (gOnDamage && tookDamage && !dead));
    if (!want) {
        if (gDoll.active()) Log("Ragdoll off.");
        gDoll.stop();
        gFailed = false;
        if (gRest.tag != now.tag) gRest = {};
        if (gRest.bone.empty() && !dead && !inCar && IsIdle(now, gPrev)) { gRest = now; Log("Idle pose captured."); }
        gPrev = now;
        return;
    }
    if (gFailed) return;
    if (dead && gDoll.active()) gDoll.markDead();

    if (!gDoll.active()) {
        const int hips = Find(now, 1), left = Find(now, 43), right = Find(now, 53);
        if (hips < 0 || left < 0 || right < 0) { gFailed = true; Log("Unknown skeleton."); return; }
        const nd::V3 at = now.bone[hips].p;
        const float feet = std::min(now.bone[left].p.z, now.bone[right].p.z) - 0.08f;
        bool found = false;
        const float queried = gGround(at.x, at.y, at.z, &found, nullptr);
        const float ground = (ped->bIsInTheAir && found && queried < feet - 1.0f) ? queried : feet;
        const nd::Skeleton& rest = gRest.tag == now.tag ? gRest : now;
        const bool moving = gPrev.tag == now.tag && dt > 0.0f;
        nd::Death death;
        death.weapon = ped->m_nLastWeaponDamage;
        death.living = !dead;
        if (CEntity* by = ped->m_pLastEntityDamage; by && by != ped) {
            const CVector p = by->GetPosition();
            death.from = {p.x, p.y, p.z};
            death.hasFrom = std::isfinite(p.x + p.y + p.z);
        }
        if (!gDoll.start(gBase, rest, now, moving ? gPrev : now, moving ? dt : 0.0f, ground, death)) {
            gFailed = true;
            Log("Ragdoll start failed: %s", gDoll.error.c_str());
            return;
        }
        Log("Ragdoll on: weapon %d, attacker %d, hips %.2f, floor %.2f, game query %.2f (found %d), idle pose %d",
            death.weapon, death.hasFrom, at.z, ground, queried, found, !gRest.bone.empty());
    }

    if (!gDoll.step(dt, now)) { gFailed = true; Log("Ragdoll stopped: %s", gDoll.error.c_str()); return; }
    for (size_t i = 0; i < matrices.size(); ++i) {
        RwMatrix& m = *matrices[i];
        const nd::Bone& b = now.bone[i];
        m.right = {b.R.r.x, b.R.r.y, b.R.r.z};
        m.up = {b.R.u.x, b.R.u.y, b.R.u.z};
        m.at = {b.R.a.x, b.R.a.y, b.R.a.z};
        m.pos = {b.p.x, b.p.y, b.p.z};
        m.flags = (m.flags & ~0x20003u) | 0x3u;
    }
    if (gDoll.readyToHandBack()) {
        Log("Active ragdoll recovered; handing pose back to GTA animation.");
        gDoll.stop();
        gFailed = false;
        gRest = {};
        gPrev = {};
    }
}
}

ON_MOD_LOAD() {
    logger->SetTag("Newdoll");
    const char* dir = aml->GetConfigPath();
    if (dir) gLog = std::fopen((std::string(dir) + "/Newdoll.log").c_str(), "a");

    const bool enabled = cfg->GetBool("enabled", true, "General");
    gOnDeath = cfg->GetBool("ragdoll_on_death", true, "Ragdoll");
    gOnDamage = cfg->GetBool("ragdoll_on_damage", true, "Ragdoll");
    cfg->Save();
    Log("===== Newdoll 0.5 (Delirium active recovery): enabled=%d on_death=%d on_damage=%d", enabled, gOnDeath, gOnDamage);
    if (!enabled) return;

    gGround = GetMainLibrarySymbol<GroundFn>("_ZN6CWorld21FindGroundZFor3DCoordEfffPbPP7CEntity");
    gVehicle = GetMainLibrarySymbol<VehicleFn>("_Z17FindPlayerVehicleib");
    gTimeMs = GetMainLibrarySymbol<const unsigned int*>("_ZN6CTimer22m_snTimeInMillisecondsE");
    if (!gGround || !gVehicle || !gTimeMs) { Log("Game symbols missing; not hooking."); return; }

    std::string error;
    gBase = nd::init(kNumbers, kCharacter, error);
    if (!gBase) { Log("Delirium init failed: %s", error.c_str()); return; }
    Events::pedPreRenderEvent += OnPedPreRender;
    Log("Delirium ready.");
}
