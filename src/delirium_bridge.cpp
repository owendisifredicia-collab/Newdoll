#include "delirium_bridge.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <link.h>
#include <string>
#if defined(__ANDROID__)
#include <aml-psdk/game_sa/engine/World.h>
#include <aml-psdk/game_sa/entity/Ped.h>
#endif
#include <utility>
#include <vector>
#include <sys/stat.h>
#include <unistd.h>

#if defined(__ANDROID__)
extern "C" {
extern const unsigned char newdoll_delirium_blob_start[];
extern const unsigned char newdoll_delirium_blob_end[];
}
#endif

namespace newdoll {
namespace {

struct NmWorld;
struct NmBuild;
struct NmAgent;
struct NmRig;

struct DeliriumApi {
    void* handle = nullptr;
    std::int32_t (*version)() = nullptr;
    std::int32_t (*coreVersion)() = nullptr;
    std::int32_t (*numberSchema)() = nullptr;
    std::int32_t (*numbersAreProvisional)() = nullptr;
    std::int32_t (*lastError)(char*, std::int32_t) = nullptr;
    std::int32_t (*unlockOwn)(const char*) = nullptr;
    std::int32_t (*ownCharacter)(char*, std::int32_t) = nullptr;
    std::int32_t (*initCharacter)(const char*) = nullptr;
    NmBuild* (*buildFromCharacter)(const char*) = nullptr;
    void (*buildDestroy)(NmBuild*) = nullptr;
    std::int32_t (*buildPartCount)(const NmBuild*) = nullptr;
    NmBuild* (*buildFit)(const NmBuild*, const float*) = nullptr;
    NmWorld* (*worldCreate)() = nullptr;
    std::int32_t (*worldAddFloor)(NmWorld*, float, float, float, float) = nullptr;
    std::int32_t (*worldSetMesh)(NmWorld*, std::int32_t, const float*, std::int32_t,
        const std::uint32_t*, std::int32_t, const std::uint8_t*) = nullptr;
    void (*worldDestroy)(NmWorld*) = nullptr;
    NmAgent* (*agentCreate)(const NmBuild*, const float*, float, float) = nullptr;
    void (*agentDestroy)(NmAgent*) = nullptr;
    std::int32_t (*agentTaskRelax)(NmAgent*, float, float) = nullptr;
    std::int32_t (*agentFollow)(NmAgent*, const char*, float) = nullptr;
    std::int32_t (*agentPsAnimateConfigure)(NmAgent*, std::int32_t, const float*, std::int32_t) = nullptr;
    std::int32_t (*agentPsAnimatePose)(NmAgent*, const float*, std::int32_t) = nullptr;
    std::int32_t (*agentHasFallen)(const NmAgent*) = nullptr;
    std::int32_t (*agentGetCom)(const NmAgent*, float*, float*) = nullptr;
    std::int32_t (*messageSendText)(NmAgent*, const NmWorld*, const char*) = nullptr;
    std::int32_t (*agentStep)(NmAgent*, const NmWorld*, float) = nullptr;
    std::int32_t (*rigJoints)(std::int32_t, const std::int32_t*, const float*, std::int32_t*, float*) = nullptr;
    std::int32_t (*rigCheck)(std::int32_t, const std::int32_t*, const float*, const std::int32_t*, char*, std::int32_t) = nullptr;
    NmRig* (*rigCreate)(const NmAgent*, std::int32_t, const std::int32_t*, const float*, const std::int32_t*) = nullptr;
    void (*rigDestroy)(NmRig*) = nullptr;
    std::int32_t (*rigTake)(const NmRig*, NmAgent*, const float*, const float*, float) = nullptr;
    std::int32_t (*rigPose)(const NmRig*, const NmAgent*, float*) = nullptr;
    std::int32_t (*rigIncoming)(const NmRig*, NmAgent*, const float*) = nullptr;
};

struct DeliriumSession {
    NmWorld* world = nullptr;
    NmBuild* baseBuild = nullptr;
    NmBuild* fittedBuild = nullptr;
    NmAgent* agent = nullptr;
    NmRig* rig = nullptr;
    std::vector<std::int32_t> matrixIndices;
    std::vector<std::int32_t> parentByRigIndex;
    std::vector<std::int32_t> nodeTags;
    std::vector<std::int32_t> partMap;
    std::vector<float> restFrames;
    std::vector<float> restPositions;
    std::array<float, kMaxHAnimNodes * 4 + 3> poseOutput{};
    std::array<float, kMaxHAnimNodes * 4 + 3> previousPoseOutput{};
    std::int32_t poseHipsRigIndex = -1;
    float metresPerGameUnit = 1.0f;
    std::uint32_t diagnosticFrames = 0;
    std::uint32_t diagnosticPhysicsSteps = 0;
    float diagnosticElapsed = 0.0f;
    float diagnosticMinDelta = 0.0f;
    float diagnosticMaxDelta = 0.0f;
    float fixedStepAccumulator = 0.0f;
    Vec3 lastTerrainPedPosition{};
    Vec3 lastTerrainRight{};
    std::array<Vec3, 81> terrainLastHits{};
    std::array<bool, 81> terrainHasLastHit{};
    bool haveLastTerrainPedPosition = false;
    bool haveLastTerrainRight = false;
    bool haveTerrainLastUpdate = false;
    std::chrono::steady_clock::time_point terrainLastUpdate{};
    bool terrainMeshReady = false;
    bool terrainFrozen = false;
    bool poseHistoryValid = false;
    bool animationFollow = false;
    bool psAnimateEnabled = false;
    bool active = false;
};

DeliriumApi gApi{};
DeliriumSession gSession{};
DeliriumLogFn gLog = nullptr;
std::string gLibraryPath;
std::string gCharacterJson;
std::string gCharacterProfilePath;

void Log(const std::string& message) {
    if (gLog) gLog(message.c_str());
}

std::string LastError(const char* context) {
    char error[512]{};
    if (gApi.lastError) gApi.lastError(error, static_cast<std::int32_t>(sizeof(error)));
    std::string result(context ? context : "Delirium");
    if (error[0]) {
        result += ": ";
        result += error;
    }
    return result;
}

bool LoadCharacterProfile(const char* configPath) {
    constexpr std::size_t kMaxCharacterBytes = 1024 * 1024;
    gCharacterJson.clear();
    gCharacterProfilePath.clear();

    if (configPath && *configPath) {
        gCharacterProfilePath = std::string(configPath) + "/Newdoll.character.json";
    }

    if (!gCharacterProfilePath.empty() && access(gCharacterProfilePath.c_str(), F_OK) == 0) {
        std::ifstream input(gCharacterProfilePath, std::ios::binary);
        if (!input) {
            Log("Could not open Newdoll.character.json; refusing to replace the custom profile.");
            return false;
        }
        gCharacterJson.assign(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
        if (gCharacterJson.empty() || gCharacterJson.size() > kMaxCharacterBytes) {
            Log("Newdoll.character.json is empty or exceeds the 1 MiB safety limit.");
            gCharacterJson.clear();
            return false;
        }
        Log("Loaded custom nm-character-1 profile: " + gCharacterProfilePath);
        return true;
    }

    std::vector<char> generated(65536, '\0');
    const std::int32_t written = gApi.ownCharacter(
        generated.data(), static_cast<std::int32_t>(generated.size()));
    const void* terminator = std::memchr(generated.data(), '\0', generated.size());
    if (written <= 1 || static_cast<std::size_t>(written) > generated.size() ||
        !terminator || generated[0] != '{') {
        Log(LastError("nm_own_character failed or returned invalid character data"));
        return false;
    }

    gCharacterJson.assign(generated.data(),
        static_cast<const char*>(terminator) - generated.data());
    if (gCharacterJson.empty() || gCharacterJson.size() > kMaxCharacterBytes) {
        Log("Generated Delirium character profile is invalid or too large.");
        gCharacterJson.clear();
        return false;
    }

    if (!gCharacterProfilePath.empty()) {
        std::ofstream output(gCharacterProfilePath, std::ios::binary | std::ios::trunc);
        if (output) {
            output.write(gCharacterJson.data(), static_cast<std::streamsize>(gCharacterJson.size()));
            if (output.good()) {
                Log("Created editable nm-character-1 profile: " + gCharacterProfilePath);
            } else {
                Log("Could not finish writing Newdoll.character.json; using the in-memory default.");
            }
        } else {
            Log("Could not create Newdoll.character.json; using the in-memory default.");
        }
    }
    return true;
}

template <typename T>
bool BindSymbol(T& target, const char* name) {
    target = reinterpret_cast<T>(dlsym(gApi.handle, name));
    return target != nullptr;
}

template <typename T>
void BindOptionalSymbol(T& target, const char* name) {
    target = reinterpret_cast<T>(dlsym(gApi.handle, name));
}

bool BindApi() {
#define NM_BIND(field, symbol) if (!BindSymbol(gApi.field, symbol)) { Log(std::string("Delirium SDK missing export: ") + symbol); return false; }
    NM_BIND(version, "nm_version")
    NM_BIND(coreVersion, "nm_core_version")
    NM_BIND(numberSchema, "nm_number_schema")
    NM_BIND(numbersAreProvisional, "nm_numbers_are_provisional")
    NM_BIND(lastError, "nm_last_error")
    NM_BIND(unlockOwn, "nm_unlock_own")
    NM_BIND(ownCharacter, "nm_own_character")
    NM_BIND(initCharacter, "nm_init_character")
    NM_BIND(buildFromCharacter, "nm_build_from_character")
    NM_BIND(buildDestroy, "nm_build_destroy")
    NM_BIND(buildPartCount, "nm_build_part_count")
    NM_BIND(buildFit, "nm_build_fit")
    NM_BIND(worldCreate, "nm_world_create")
    NM_BIND(worldAddFloor, "nm_world_add_floor")
    BindOptionalSymbol(gApi.worldSetMesh, "nm_world_set_mesh");
    NM_BIND(worldDestroy, "nm_world_destroy")
    NM_BIND(agentCreate, "nm_agent_create")
    NM_BIND(agentDestroy, "nm_agent_destroy")
    NM_BIND(agentTaskRelax, "nm_agent_task_relax")
    NM_BIND(agentFollow, "nm_agent_follow")
    BindOptionalSymbol(gApi.agentPsAnimateConfigure, "nm_agent_psanimate_configure");
    BindOptionalSymbol(gApi.agentPsAnimatePose, "nm_agent_psanimate_pose");
    BindOptionalSymbol(gApi.agentHasFallen, "nm_agent_has_fallen");
    BindOptionalSymbol(gApi.agentGetCom, "nm_agent_get_com");
    NM_BIND(messageSendText, "nm_msg_send_text")
    NM_BIND(agentStep, "nm_agent_step")
    NM_BIND(rigJoints, "nm_rig_joints")
    NM_BIND(rigCheck, "nm_rig_check")
    NM_BIND(rigCreate, "nm_rig_create")
    NM_BIND(rigDestroy, "nm_rig_destroy")
    NM_BIND(rigTake, "nm_rig_take")
    NM_BIND(rigPose, "nm_rig_pose")
    NM_BIND(rigIncoming, "nm_rig_incoming")
#undef NM_BIND
    return true;
}

std::string PluginDirectory() {
    Dl_info info{};
    if (!dladdr(reinterpret_cast<void*>(&PluginDirectory), &info) ||
        !info.dli_fname || !*info.dli_fname) return {};
    std::string path(info.dli_fname);
    const std::size_t slash = path.find_last_of('/');
    if (slash == std::string::npos) return {};
    return path.substr(0, slash);
}

#if defined(__ANDROID__)
bool ExtractEmbeddedSdkLibrary(const std::string& directory, std::string& outputPath) {
    const std::size_t byteCount =
        static_cast<std::size_t>(newdoll_delirium_blob_end - newdoll_delirium_blob_start);
    if (byteCount < 4096 || directory.empty()) return false;

    // One-file install: the pinned upstream runtime is embedded in libNewdoll.so
    // and materialized as a private, extensionless cache file only when loaded.
    outputPath = directory + "/.newdoll_delirium_runtime";
    const std::string temporaryPath = outputPath + ".tmp";
    const int fd = open(temporaryPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0700);
    if (fd < 0) return false;

    std::size_t written = 0;
    bool ok = true;
    while (written < byteCount) {
        const ssize_t amount = write(
            fd,
            newdoll_delirium_blob_start + written,
            byteCount - written);
        if (amount <= 0) {
            ok = false;
            break;
        }
        written += static_cast<std::size_t>(amount);
    }
    if (ok && fsync(fd) != 0) ok = false;
    if (fchmod(fd, 0700) != 0) ok = false;
    if (close(fd) != 0) ok = false;
    if (!ok || rename(temporaryPath.c_str(), outputPath.c_str()) != 0) {
        unlink(temporaryPath.c_str());
        return false;
    }
    return true;
}
#endif

bool OpenSdkLibrary(const char* configPath) {
    const std::string pluginDir = PluginDirectory();
#if defined(__ANDROID__)
    // Prefer the runtime compiled into this plugin. This makes the one-file
    // package deterministic even when an older libdelirium_room.so remains
    // from a previous two-file installation.
    std::vector<std::string> extractionDirectories;
    if (configPath && *configPath) extractionDirectories.emplace_back(configPath);
    if (!pluginDir.empty() &&
        (extractionDirectories.empty() || extractionDirectories.front() != pluginDir)) {
        extractionDirectories.emplace_back(pluginDir);
    }
    for (const std::string& directory : extractionDirectories) {
        std::string embeddedPath;
        if (!ExtractEmbeddedSdkLibrary(directory, embeddedPath)) continue;
        gApi.handle = dlopen(embeddedPath.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (gApi.handle) {
            gLibraryPath = embeddedPath + " (embedded in libNewdoll.so)";
            Log("Embedded Open Delirium++ runtime loaded; any external legacy copy is ignored.");
            return true;
        }
        unlink(embeddedPath.c_str());
    }
#endif

    // Backward compatibility for host tools and older development installs.
    std::vector<std::string> candidates;
    if (configPath && *configPath) {
        candidates.emplace_back(std::string(configPath) + "/libdelirium_room.so");
    }
    if (!pluginDir.empty()) candidates.emplace_back(pluginDir + "/libdelirium_room.so");
    candidates.emplace_back("libdelirium_room.so");
    for (const std::string& candidate : candidates) {
        if (candidate.find('/') != std::string::npos && access(candidate.c_str(), R_OK) != 0) continue;
        gApi.handle = dlopen(candidate.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (gApi.handle) {
            gLibraryPath = candidate;
            return true;
        }
    }

    const char* error = dlerror();
    Log(std::string("Delirium SDK could not be extracted/loaded from the embedded runtime or a legacy path.") +
        (error ? std::string(" Loader: ") + error : std::string()));
    return false;
}

void DestroySession() {
    if (gSession.rig && gApi.rigDestroy) gApi.rigDestroy(gSession.rig);
    if (gSession.agent && gApi.agentDestroy) gApi.agentDestroy(gSession.agent);
    if (gSession.fittedBuild && gApi.buildDestroy) gApi.buildDestroy(gSession.fittedBuild);
    if (gSession.baseBuild && gApi.buildDestroy) gApi.buildDestroy(gSession.baseBuild);
    if (gSession.world && gApi.worldDestroy) gApi.worldDestroy(gSession.world);
    gSession = {};
}

bool IsFinite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool IsFinite(const Quat& q) {
    return std::isfinite(q.x) && std::isfinite(q.y) &&
           std::isfinite(q.z) && std::isfinite(q.w);
}

Quat Normalize(const Quat& q) {
    const float n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (!std::isfinite(n) || n < 1.0e-6f) return {};
    return {q.x/n, q.y/n, q.z/n, q.w/n};
}

bool IsUsableQuaternion(const Quat& q) {
    if (!IsFinite(q)) return false;
    const float normSq=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    return std::isfinite(normSq) && normSq>0.80f && normSq<1.20f;
}

Quat NlerpShortest(Quat a, Quat b, float t) {
    const float dot = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
    if (dot < 0.0f) b = {-b.x, -b.y, -b.z, -b.w};
    return Normalize({
        a.x + (b.x-a.x)*t,
        a.y + (b.y-a.y)*t,
        a.z + (b.z-a.z)*t,
        a.w + (b.w-a.w)*t
    });
}

Quat Multiply(const Quat& a, const Quat& b) {
    return {
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w,
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z
    };
}

Vec3 Rotate(const Quat& qInput, const Vec3& v) {
    const Quat q = Normalize(qInput);
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 c1{
        u.y*v.z-u.z*v.y,
        u.z*v.x-u.x*v.z,
        u.x*v.y-u.y*v.x
    };
    const Vec3 c2{
        u.y*c1.z-u.z*c1.y,
        u.z*c1.x-u.x*c1.z,
        u.x*c1.y-u.y*c1.x
    };
    return {
        v.x + 2.0f*(q.w*c1.x+c2.x),
        v.y + 2.0f*(q.w*c1.y+c2.y),
        v.z + 2.0f*(q.w*c1.z+c2.z)
    };
}

Transform Compose(const Transform& parent, const Transform& local) {
    const Quat parentRotation = Normalize(parent.rotation);
    const Vec3 offset = Rotate(parentRotation, local.position);
    return {
        {parent.position.x+offset.x, parent.position.y+offset.y, parent.position.z+offset.z},
        Normalize(Multiply(parentRotation, Normalize(local.rotation)))
    };
}

std::int32_t PartForGtaTag(std::int32_t tag) {
    switch (tag) {
        case BONE_PELVIS1: return 0;
        case BONE_LEFTHIP: return 1;
        case BONE_LEFTKNEE: return 2;
        case BONE_LEFTANKLE: return 3;
        case BONE_RIGHTHIP: return 4;
        case BONE_RIGHTKNEE: return 5;
        case BONE_RIGHTANKLE: return 6;
        // GTA SA chain: Pelvis -> Spine -> Spine1 -> UpperTorso(Neck) -> Neck(Head).
        // Delirium has two extra intermediate spine parts (Spine2/Spine3); leave
        // those unmapped so nm_rig_joints can infer them from the real anchors.
        case BONE_PELVIS: return 7;       // Spine0
        case BONE_SPINE1: return 8;       // Spine1
        // GTA's UpperTorso is the chest anchor. Keep it on Delirium's
        // Spine3 so clavicles remain children of the chest, as required by
        // the 21-part rig. BONE_NECK is the available head anchor; BONE_HEAD
        // is the jaw, not the skull.
        case BONE_UPPERTORSO: return 10;  // Spine3 / Chest
        case BONE_NECK: return 12;       // Head (neck joint used as head anchor)
        case BONE_LEFTUPPERTORSO: return 13;
        case BONE_LEFTSHOULDER: return 14;
        case BONE_LEFTELBOW: return 15;
        case BONE_LEFTWRIST: return 16;
        case BONE_RIGHTUPPERTORSO: return 17;
        case BONE_RIGHTSHOULDER: return 18;
        case BONE_RIGHTELBOW: return 19;
        case BONE_RIGHTWRIST: return 20;
        default: return -1;
    }
}

float Distance(const Vec3& a, const Vec3& b) {
    const float x=a.x-b.x, y=a.y-b.y, z=a.z-b.z;
    return std::sqrt(x*x+y*y+z*z);
}

bool BuildOrderedSkeleton(const SkeletonPose& pose, DeliriumSession& session, std::string& error) {
    const std::size_t count = pose.hanimNodeCount;
    if (!pose.valid || count == 0 || count > kMaxHAnimNodes) {
        error = "invalid HAnim node count";
        return false;
    }
    if (!pose.hanimBindPoseValid) {
        error = "neutral RpSkin bind pose is unavailable or a required physical anchor has no bind matrix";
        return false;
    }

    std::vector<std::uint8_t> added(count, 0);
    session.matrixIndices.clear();
    session.matrixIndices.reserve(count);
    while (session.matrixIndices.size() < count) {
        bool progress = false;
        for (std::size_t node = 0; node < count; ++node) {
            if (added[node]) continue;
            const std::int32_t parent = pose.hanimParentIndices[node];
            if (parent < -1 || (parent >= 0 &&
                (static_cast<std::size_t>(parent) >= count || !added[static_cast<std::size_t>(parent)]))) {
                continue;
            }
            added[node] = 1;
            session.matrixIndices.push_back(static_cast<std::int32_t>(node));
            progress = true;
        }
        if (!progress) {
            error = "HAnim parent graph contains a cycle or invalid parent";
            return false;
        }
    }

    std::vector<std::int32_t> orderedIndex(count, -1);
    for (std::size_t i = 0; i < count; ++i) {
        orderedIndex[static_cast<std::size_t>(session.matrixIndices[i])] = static_cast<std::int32_t>(i);
    }

    session.parentByRigIndex.resize(count);
    session.nodeTags.resize(count);
    session.partMap.resize(count);
    session.restFrames.assign(count * 7, 0.0f);
    session.restPositions.assign(count * 3, 0.0f);
    std::vector<Transform> worldTransforms(count);

    for (std::size_t rigIndex = 0; rigIndex < count; ++rigIndex) {
        const std::int32_t matrixIndex = session.matrixIndices[rigIndex];
        const std::int32_t parentMatrixIndex = pose.hanimParentIndices[static_cast<std::size_t>(matrixIndex)];
        const std::int32_t parentRigIndex = parentMatrixIndex < 0
            ? -1 : orderedIndex[static_cast<std::size_t>(parentMatrixIndex)];
        if (parentMatrixIndex >= 0 && (parentRigIndex < 0 ||
            static_cast<std::size_t>(parentRigIndex) >= rigIndex)) {
            error = "HAnim parent order could not be converted";
            return false;
        }
        session.parentByRigIndex[rigIndex] = parentRigIndex;
        session.nodeTags[rigIndex] = pose.hanimNodeTags[static_cast<std::size_t>(matrixIndex)];
        session.partMap[rigIndex] = PartForGtaTag(session.nodeTags[rigIndex]);

        const Transform& local = pose.hanimBindLocalTransforms[static_cast<std::size_t>(matrixIndex)];
        if (!IsFinite(local.position) || !IsFinite(local.rotation)) {
            error = "non-finite HAnim local transform";
            return false;
        }
        worldTransforms[rigIndex] = parentRigIndex < 0
            ? local
            : Compose(worldTransforms[static_cast<std::size_t>(parentRigIndex)], local);

        const std::size_t base = rigIndex * 7;
        session.restFrames[base+0] = worldTransforms[rigIndex].position.x;
        session.restFrames[base+1] = worldTransforms[rigIndex].position.y;
        session.restFrames[base+2] = worldTransforms[rigIndex].position.z;
        session.restFrames[base+3] = Normalize(worldTransforms[rigIndex].rotation).x;
        session.restFrames[base+4] = Normalize(worldTransforms[rigIndex].rotation).y;
        session.restFrames[base+5] = Normalize(worldTransforms[rigIndex].rotation).z;
        session.restFrames[base+6] = Normalize(worldTransforms[rigIndex].rotation).w;
    }

    // Normalize the host's game-unit scale to a human-sized 1.75 m body using
    // the sum of anatomical segment lengths, not the straight-line height.
    const auto& s = pose.sourceBindBones;
    const float leftLeg = Distance(s[16].position,s[17].position) +
        Distance(s[17].position,s[18].position) + Distance(s[18].position,s[19].position);
    const float rightLeg = Distance(s[20].position,s[21].position) +
        Distance(s[21].position,s[22].position) + Distance(s[22].position,s[23].position);
    const float trunk = Distance(s[0].position,s[1].position) +
        Distance(s[1].position,s[2].position) + Distance(s[2].position,s[3].position) +
        Distance(s[3].position,s[4].position) + Distance(s[4].position,s[5].position);
    const float height = 0.5f*(leftLeg+rightLeg)+trunk;
    if (!std::isfinite(height) || height < 0.5f || height > 5.0f) {
        error = "measured skeleton length is outside safe human range";
        return false;
    }
    session.metresPerGameUnit = 1.75f / height;

    for (std::size_t i = 0; i < session.restFrames.size(); i += 7) {
        session.restFrames[i+0] *= session.metresPerGameUnit;
        session.restFrames[i+1] *= session.metresPerGameUnit;
        session.restFrames[i+2] *= session.metresPerGameUnit;
        const std::size_t positionIndex = (i / 7) * 3;
        session.restPositions[positionIndex+0] = session.restFrames[i+0];
        session.restPositions[positionIndex+1] = session.restFrames[i+1];
        session.restPositions[positionIndex+2] = session.restFrames[i+2];
    }
    return true;
}

bool BuildCurrentRigFrames(
    const SkeletonPose& pose,
    const DeliriumSession& session,
    std::vector<float>& frames,
    std::string& error) {
    const std::size_t count = session.matrixIndices.size();
    if (!pose.valid || count == 0 || count != pose.hanimNodeCount ||
        session.metresPerGameUnit <= 0.0f ||
        !std::isfinite(session.metresPerGameUnit)) {
        error = "invalid current HAnim pose or rig scale";
        return false;
    }

    std::vector<Transform> worldFrames(count);
    frames.assign(count * 7, 0.0f);
    for (std::size_t rigIndex = 0; rigIndex < count; ++rigIndex) {
        const std::int32_t matrixIndex = session.matrixIndices[rigIndex];
        if (matrixIndex < 0 || static_cast<std::size_t>(matrixIndex) >= count) {
            error = "current HAnim matrix index is out of range";
            return false;
        }
        const Transform& local =
            pose.hanimLocalTransforms[static_cast<std::size_t>(matrixIndex)];
        const std::int32_t parentRigIndex = session.parentByRigIndex[rigIndex];
        if (!IsFinite(local.position) || !IsFinite(local.rotation)) {
            error = "current animated HAnim frame is non-finite";
            return false;
        }
        if (parentRigIndex < -1 ||
            (parentRigIndex >= 0 && static_cast<std::size_t>(parentRigIndex) >= rigIndex)) {
            error = "current HAnim parent order is invalid";
            return false;
        }
        worldFrames[rigIndex] = parentRigIndex < 0
            ? local
            : Compose(worldFrames[static_cast<std::size_t>(parentRigIndex)], local);
        const Transform& world = worldFrames[rigIndex];
        if (!IsFinite(world.position) || !IsFinite(world.rotation)) {
            error = "current animated world frame is non-finite";
            return false;
        }

        const std::size_t base = rigIndex * 7;
        const Quat rotation = Normalize(world.rotation);
        frames[base+0] = world.position.x * session.metresPerGameUnit;
        frames[base+1] = world.position.y * session.metresPerGameUnit;
        frames[base+2] = world.position.z * session.metresPerGameUnit;
        frames[base+3] = rotation.x;
        frames[base+4] = rotation.y;
        frames[base+5] = rotation.z;
        frames[base+6] = rotation.w;
    }
    return true;
}

#if defined(__ANDROID__)
float Dot3(const Vec3& a, const Vec3& b) {
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

bool NormalizeAxis(const CVector& input, Vec3& output) {
    const float lengthSq = input.x*input.x + input.y*input.y + input.z*input.z;
    if (!std::isfinite(lengthSq) || lengthSq < 1.0e-6f) return false;
    const float inverseLength = 1.0f / std::sqrt(lengthSq);
    output = {input.x*inverseLength, input.y*inverseLength, input.z*inverseLength};
    return IsFinite(output);
}

bool UpdateTerrainPatch(CPed* ped, bool force) {
    if (!ped || !gSession.world || !gApi.worldSetMesh) return false;
    if (!force && !gSession.active) return false;

    const CMatrix* pedMatrix = ped->GetMatrix();
    if (!pedMatrix) return false;

    Vec3 right{}, forward{}, up{};
    if (!NormalizeAxis(pedMatrix->right, right) ||
        !NormalizeAxis(pedMatrix->up, forward) ||
        !NormalizeAxis(pedMatrix->at, up)) return false;

    const CVector& pedPosition = ped->GetPosition();
    const Vec3 origin{pedPosition.x, pedPosition.y, pedPosition.z};
    if (!IsFinite(origin)) return false;

    const float scale = gSession.metresPerGameUnit;
    if (!std::isfinite(scale) || scale <= 0.0f) return false;

    if (!force) {
        float comPosition[3]{}, comVelocity[3]{};
        const bool haveComVelocity = gApi.agentGetCom &&
            gApi.agentGetCom(gSession.agent, comPosition, comVelocity) >= 0;
        const float speed = haveComVelocity
            ? std::sqrt(comVelocity[0]*comVelocity[0] +
                        comVelocity[1]*comVelocity[1] +
                        comVelocity[2]*comVelocity[2])
            : 0.0f;
        const bool fallen = gApi.agentHasFallen && gApi.agentHasFallen(gSession.agent) > 0;
        if (gSession.terrainFrozen) {
            if (!haveComVelocity || speed < 0.30f) return true;
            gSession.terrainFrozen = false;
        } else if (fallen && (!haveComVelocity || speed < 0.18f)) {
            gSession.terrainFrozen = true;
            Log("Delirium terrain patch frozen: fallen body is nearly still; keeping its support geometry fixed.");
            return true;
        }

        const auto now = std::chrono::steady_clock::now();
        const float elapsed = gSession.haveTerrainLastUpdate
            ? std::chrono::duration<float>(now-gSession.terrainLastUpdate).count() : 1.0f;
        const Vec3 movement{
            origin.x-gSession.lastTerrainPedPosition.x,
            origin.y-gSession.lastTerrainPedPosition.y,
            origin.z-gSession.lastTerrainPedPosition.z
        };
        const float movedSq = Dot3(movement,movement);
        const float facingDot = gSession.haveLastTerrainRight
            ? Dot3(right,gSession.lastTerrainRight) : -1.0f;
        const bool moved = !gSession.haveLastTerrainPedPosition || movedSq >= 0.20f*0.20f;
        const bool turned = !gSession.haveLastTerrainRight || facingDot < 0.9848f;
        if (elapsed < 0.18f) return gSession.terrainMeshReady;
        if (gSession.terrainMeshReady && !moved && !turned) return true;
        if (!gSession.terrainMeshReady && !moved && !turned && elapsed < 0.75f) return false;
    }

    constexpr std::size_t kSide = 9;
    constexpr std::size_t kVertexCount = kSide*kSide;
    constexpr float kSpacingMetres = 0.75f;
    constexpr float kHalfExtentMetres = 3.0f;
    constexpr float kRayHalfHeightMetres = 3.5f;
    constexpr float kMaxCellHeightDifference = 0.55f;
    std::array<float,kVertexCount*3> vertices{};
    std::array<bool,kVertexCount> valid{};
    const float spacingGame = kSpacingMetres/scale;
    const float halfGame = kHalfExtentMetres/scale;
    const float rayHeightGame = kRayHalfHeightMetres/scale;

    for (std::size_t row=0; row<kSide; ++row) {
        for (std::size_t column=0; column<kSide; ++column) {
            const std::size_t index=row*kSide+column;
            const float localX=-halfGame+static_cast<float>(column)*spacingGame;
            const float localY=-halfGame+static_cast<float>(row)*spacingGame;
            const CVector rayStart(
                origin.x+right.x*localX+forward.x*localY,
                origin.y+right.y*localX+forward.y*localY,
                origin.z+rayHeightGame);
            CColPoint collision{};
            CEntity* hitEntity=nullptr;
            const bool found=CWorld::ProcessVerticalLine(
                rayStart, origin.z-rayHeightGame, collision, hitEntity,
                true, true, false, true, false, false, nullptr);
            Vec3 hit{};
            if (found) {
                const CVector& point=collision.GetPosition();
                hit={point.x,point.y,point.z};
                gSession.terrainLastHits[index]=hit;
                gSession.terrainHasLastHit[index]=true;
            } else if (gSession.terrainHasLastHit[index]) {
                hit=gSession.terrainLastHits[index];
                const float dx=hit.x-rayStart.x;
                const float dy=hit.y-rayStart.y;
                const float maxReuse=spacingGame*1.5f;
                if (dx*dx+dy*dy>maxReuse*maxReuse) {
                    gSession.terrainHasLastHit[index]=false;
                    continue;
                }
            } else {
                continue;
            }

            const Vec3 delta{hit.x-origin.x,hit.y-origin.y,hit.z-origin.z};
            const Vec3 local{
                Dot3(delta,right)*scale,
                Dot3(delta,forward)*scale,
                Dot3(delta,up)*scale
            };
            if (!IsFinite(local)) continue;
            vertices[index*3+0]=local.x;
            vertices[index*3+1]=local.y;
            vertices[index*3+2]=local.z;
            valid[index]=true;
        }
    }

    std::array<std::uint32_t,(kSide-1)*(kSide-1)*6> triangles{};
    std::size_t triangleCount=0;
    for (std::size_t row=0; row+1<kSide; ++row) {
        for (std::size_t column=0; column+1<kSide; ++column) {
            const std::size_t a=row*kSide+column;
            const std::size_t b=a+1;
            const std::size_t c=a+kSide;
            const std::size_t d=c+1;
            if (!valid[a] || !valid[b] || !valid[c] || !valid[d]) continue;
            const float minZ=std::min({vertices[a*3+2],vertices[b*3+2],
                                       vertices[c*3+2],vertices[d*3+2]});
            const float maxZ=std::max({vertices[a*3+2],vertices[b*3+2],
                                       vertices[c*3+2],vertices[d*3+2]});
            if (maxZ-minZ>kMaxCellHeightDifference) continue;
            // CCW when seen from above: normals face +Z (the solver's up axis).
            triangles[triangleCount++]=static_cast<std::uint32_t>(a);
            triangles[triangleCount++]=static_cast<std::uint32_t>(b);
            triangles[triangleCount++]=static_cast<std::uint32_t>(c);
            triangles[triangleCount++]=static_cast<std::uint32_t>(b);
            triangles[triangleCount++]=static_cast<std::uint32_t>(d);
            triangles[triangleCount++]=static_cast<std::uint32_t>(c);
        }
    }
    const auto now=std::chrono::steady_clock::now();
    const auto rememberAttempt=[&]() {
        gSession.lastTerrainPedPosition=origin;
        gSession.lastTerrainRight=right;
        gSession.haveLastTerrainPedPosition=true;
        gSession.haveLastTerrainRight=true;
        gSession.terrainLastUpdate=now;
        gSession.haveTerrainLastUpdate=true;
    };
    if (triangleCount==0) {
        rememberAttempt();
        if (!gSession.terrainMeshReady) return false;
        return true; // retain the last valid patch rather than replacing it with a hole
    }
    const std::int32_t result=gApi.worldSetMesh(
        gSession.world,0,vertices.data(),static_cast<std::int32_t>(kVertexCount),
        triangles.data(),static_cast<std::int32_t>(triangleCount/3),nullptr);
    if (result<0) {
        Log(LastError("nm_world_set_mesh failed while refreshing GTA ground patch"));
        rememberAttempt();
        return gSession.terrainMeshReady;
    }

    gSession.terrainMeshReady=true;
    rememberAttempt();
    return true;
}
#else
bool UpdateTerrainPatch(CPed*, bool) {
    return false;
}
#endif

} // namespace

bool InitializeDeliriumEngine(const char* amlConfigPath, DeliriumLogFn log) {
    gLog = log;
    if (gApi.handle) return true;
    if (!OpenSdkLibrary(amlConfigPath)) return false;
    if (!BindApi()) {
        dlclose(gApi.handle);
        gApi = {};
        return false;
    }
    const std::int32_t version = gApi.version();
    const std::int32_t coreVersion = gApi.coreVersion();
    const std::int32_t numberSchema = gApi.numberSchema();
    if (version != 100 || coreVersion != 903 || numberSchema != 1107) {
        Log("Delirium SDK ABI mismatch: expected api=100 core=903 schema=1107, got api=" +
            std::to_string(version) + " core=" + std::to_string(coreVersion) +
            " schema=" + std::to_string(numberSchema));
        dlclose(gApi.handle);
        gApi = {};
        return false;
    }

    const std::int32_t missing = gApi.unlockOwn(nullptr);
    if (missing < 0) {
        Log(LastError("nm_unlock_own failed"));
        dlclose(gApi.handle);
        gApi = {};
        return false;
    }

    if (!LoadCharacterProfile(amlConfigPath)) {
        dlclose(gApi.handle);
        gApi = {};
        return false;
    }
    const std::int32_t initialized = gApi.initCharacter(gCharacterJson.c_str());
    if (initialized < 0) {
        Log(LastError("nm_init_character failed"));
        dlclose(gApi.handle);
        gApi = {};
        return false;
    }

    const std::int32_t provisional = gApi.numbersAreProvisional();
    if (provisional != 1) {
        Log("Delirium no-game initializer did not activate provisional numbers; refusing to create agents.");
        dlclose(gApi.handle);
        gApi = {};
        return false;
    }
    Log("Delirium SDK core 0.9.3 loaded from " + gLibraryPath +
        "; no-game profile initialized; provisional number mode confirmed; missing slots=" + std::to_string(missing) +
        "; character bytes=" + std::to_string(gCharacterJson.size()));
    return true;
}

void ShutdownDeliriumEngine() {
    DestroySession();
    if (gApi.handle) dlclose(gApi.handle);
    gApi = {};
    gLibraryPath.clear();
    gCharacterJson.clear();
    gCharacterProfilePath.clear();
}

bool DeliriumEngineAvailable() {
    return gApi.handle != nullptr;
}

bool StartDeliriumRagdoll(CPed* ped, const SkeletonPose& pose, bool followAnimation) {
    if (!gApi.handle || gSession.active) return false;
    DestroySession();

    std::string error;
    if (!BuildOrderedSkeleton(pose, gSession, error)) {
        Log("Delirium rig rejected: " + error);
        DestroySession();
        return false;
    }

    const std::int32_t nodeCount = static_cast<std::int32_t>(gSession.matrixIndices.size());
    if (std::count(gSession.partMap.begin(), gSession.partMap.end(), 0) != 1) {
        Log("Delirium rig requires exactly one hips bone mapped to part 0.");
        DestroySession();
        return false;
    }

    // Match upstream Unity: inspect the bind pose/map first, report any
    // interpolated parts, then let nm_rig_joints synthesize missing spine,
    // neck, knee or clavicle anchors and clean the part map.
    std::array<char, 2048> rigDiagnostics{};
    const std::int32_t diagnosticCount = gApi.rigCheck(nodeCount,
        gSession.parentByRigIndex.data(), gSession.restPositions.data(),
        gSession.partMap.data(), rigDiagnostics.data(),
        static_cast<std::int32_t>(rigDiagnostics.size()));
    if (diagnosticCount < 0) {
        Log(std::string("Delirium nm_rig_check failed: ") + rigDiagnostics.data());
        DestroySession();
        return false;
    }
    if (diagnosticCount > 0 && rigDiagnostics[0]) {
        Log(std::string("Delirium rig_check notes (nm_rig_joints will fill inferred parts): ") +
            rigDiagnostics.data());
    }

    std::array<float, 63> joints{};
    if (gApi.rigJoints(nodeCount, gSession.parentByRigIndex.data(),
            gSession.restPositions.data(), gSession.partMap.data(), joints.data()) < 0) {
        Log(LastError("nm_rig_joints rejected the validated GTA SA bind pose"));
        DestroySession();
        return false;
    }

    // Build the upstream 21-part articulated body fitted to the actual GTA
    // skeleton joint positions (metres, Z-up), then hand the animation pose in.
    if (gCharacterJson.empty()) {
        Log("No validated Delirium character profile is loaded.");
        DestroySession();
        return false;
    }
    gSession.baseBuild = gApi.buildFromCharacter(gCharacterJson.c_str());
    if (!gSession.baseBuild || gApi.buildPartCount(gSession.baseBuild) != 21) {
        Log(LastError("Delirium base character is not a 21-part rig"));
        DestroySession();
        return false;
    }
    gSession.fittedBuild = gApi.buildFit(gSession.baseBuild, joints.data());
    if (!gSession.fittedBuild) {
        Log(LastError("nm_build_fit failed for GTA SA proportions"));
        DestroySession();
        return false;
    }

    float floorZ = std::min(pose.sourceBones[19].position.z, pose.sourceBones[23].position.z)
        * gSession.metresPerGameUnit - 0.035f;
    gSession.world = gApi.worldCreate();
    if (!gSession.world) {
        Log(LastError("Delirium world creation failed"));
        DestroySession();
        return false;
    }
    const bool initialTerrainReady = UpdateTerrainPatch(ped, true);
    const float fallbackFloorZ = floorZ - (gApi.worldSetMesh ? 2.5f : 0.0f);
    if (gApi.worldAddFloor(gSession.world, 0.0f, 0.0f, fallbackFloorZ, 10.0f) < 0) {
        Log(LastError("Delirium safety floor creation failed"));
        DestroySession();
        return false;
    }
    if (initialTerrainReady) {
        Log("Delirium GTA ground patch active: 9x9 sampled heightfield, 0.75 m spacing, local radius 3 m; fallback floor is 2.5 m below the sampled surface.");
    } else if (gApi.worldSetMesh) {
        Log("WARNING: GTA ground sampling found no usable patch; retaining a lower safety floor until a valid patch is available.");
    } else {
        Log("WARNING: this SDK lacks nm_world_set_mesh; using the legacy flat floor.");
    }
    const float agentPosition[3] = {0.0f, 0.0f, floorZ};
    gSession.agent = gApi.agentCreate(gSession.fittedBuild, agentPosition, 0.0f, 0.5f);
    if (!gSession.agent) {
        Log(LastError("nm_agent_create failed"));
        DestroySession();
        return false;
    }
    gSession.rig = gApi.rigCreate(gSession.agent, nodeCount,
        gSession.parentByRigIndex.data(), gSession.restFrames.data(),
        gSession.partMap.data());
    if (!gSession.rig) {
        Log(LastError("nm_rig_create failed"));
        DestroySession();
        return false;
    }
    // The rig is fitted from the neutral bind pose, but takeover must use
    // the skeleton's ACTUAL current animation frames. Passing restFrames here
    // makes NM start from the neutral pose while GTA is still in a walk/death
    // pose, producing a visible snap and distorted first physics frames.
    std::vector<float> currentFrames;
    if (!BuildCurrentRigFrames(pose, gSession, currentFrames, error)) {
        Log("Delirium current-pose handoff rejected: " + error);
        DestroySession();
        return false;
    }
    if (gApi.rigTake(gSession.rig, gSession.agent, currentFrames.data(), nullptr, 0.0f) < 0) {
        Log(LastError("nm_rig_take failed for current animated HAnim pose"));
        DestroySession();
        return false;
    }
    if (followAnimation) {
        // Living peds must not receive the limp/lying Relax task. Start native
        // balance first, then let PSAnimateStable arbitrate animation against
        // balance and reactions instead of forcing every joint to follow GTA.
        if (gApi.messageSendText(gSession.agent, gSession.world, "bodyBalance start=true") < 0) {
            Log(LastError("bodyBalance start failed for living active ragdoll"));
            DestroySession();
            return false;
        }

        gSession.animationFollow = true;
        gSession.psAnimateEnabled = false;
        if (gApi.agentPsAnimateConfigure && gApi.agentPsAnimatePose &&
            gApi.agentPsAnimateConfigure(gSession.agent, 0, nullptr, 0) >= 0) {
            gSession.psAnimateEnabled = true;
            Log("Delirium living mode: native bodyBalance + PSAnimateStable ADAPTIVE; balance, stepping and reactions own the drives when needed.");
        } else {
            // ABI-compatible fallback for older SDK copies. No full-body hold:
            // the animation is only a soft target, not a hard joint owner.
            if (gApi.agentFollow(gSession.agent, "fb", 0.22f) < 0) {
                Log(LastError("soft nm_agent_follow fallback failed for living active ragdoll"));
                DestroySession();
                return false;
            }
            Log("WARNING: PSAnimateStable unavailable; using soft full-body animation follow at weight 0.22 without a stiffness override.");
        }
    } else {
        // Dead peds intentionally become limp. Relax belongs only to this path.
        if (gApi.agentTaskRelax(gSession.agent, -1.0f, -1.0f) < 0) {
            Log(LastError("nm_agent_task_relax failed for dead ragdoll"));
            DestroySession();
            return false;
        }
        gSession.animationFollow = false;
        gSession.psAnimateEnabled = false;
    }

    const std::int32_t initialHipsIndex =
        gApi.rigPose(gSession.rig, gSession.agent, gSession.poseOutput.data());
    if (initialHipsIndex < 0 ||
        static_cast<std::size_t>(initialHipsIndex) >= gSession.matrixIndices.size()) {
        Log(LastError("initial nm_rig_pose failed after handoff"));
        DestroySession();
        return false;
    }
    const std::size_t initialPoseValueCount=static_cast<std::size_t>(nodeCount)*4u+3u;
    for (std::size_t i=0; i<initialPoseValueCount; ++i) {
        if (!std::isfinite(gSession.poseOutput[i])) {
            Log("Initial Delirium pose contains a non-finite value; refusing ragdoll ownership.");
            DestroySession();
            return false;
        }
    }
    gSession.previousPoseOutput = gSession.poseOutput;
    gSession.poseHipsRigIndex = initialHipsIndex;
    gSession.poseHistoryValid = true;

    gSession.active = true;
    Log("Delirium ragdoll engaged: full HAnim hierarchy=" + std::to_string(nodeCount) +
        ", 21 physics parts, 20 articulated joints, measured scale=" +
        std::to_string(gSession.metresPerGameUnit) + " m/game-unit; fixed 60 Hz solver; " +
        (gSession.terrainMeshReady ? "GTA sampled ground patch" : "safety floor fallback") +
        "; mode=" + std::string(followAnimation
            ? (gSession.psAnimateEnabled ? "living-adaptive-muscle" : "living-soft-follow")
            : "dead-relaxed") + ".");
    return true;
}

bool UpdateDeliriumRagdollAnimationPose(const SkeletonPose& pose) {
    if (!gSession.active || !gSession.agent || !gSession.rig) return false;
    if (!gSession.animationFollow) return true;

    std::vector<float> currentFrames;
    std::string error;
    if (!BuildCurrentRigFrames(pose, gSession, currentFrames, error)) {
        Log("Delirium incoming animation pose rejected: " + error);
        return false;
    }
    if (gApi.rigIncoming(gSession.rig, gSession.agent, currentFrames.data()) < 0) {
        Log(LastError("nm_rig_incoming failed for current GTA animation"));
        return false;
    }

    if (gSession.psAnimateEnabled) {
        std::array<float, kPartCount*7> physicalPose{};
        for (std::size_t part=0; part<kPartCount; ++part) {
            const Transform& transform=pose.parts[part];
            if (!IsFinite(transform.position) || !IsUsableQuaternion(transform.rotation)) {
                Log("PSAnimateStable input rejected: mapped GTA part transform is non-finite or has an invalid rotation.");
                return false;
            }
            const Quat rotation=Normalize(transform.rotation);
            const std::size_t base=part*7;
            physicalPose[base+0]=transform.position.x*gSession.metresPerGameUnit;
            physicalPose[base+1]=transform.position.y*gSession.metresPerGameUnit;
            physicalPose[base+2]=transform.position.z*gSession.metresPerGameUnit;
            physicalPose[base+3]=rotation.x;
            physicalPose[base+4]=rotation.y;
            physicalPose[base+5]=rotation.z;
            physicalPose[base+6]=rotation.w;
        }
        if (!gApi.agentPsAnimatePose ||
            gApi.agentPsAnimatePose(gSession.agent, physicalPose.data(),
                static_cast<std::int32_t>(kPartCount)) < 0) {
            Log(LastError("nm_agent_psanimate_pose failed for current GTA animation"));
            return false;
        }
    }
    return true;
}

bool AdvanceDeliriumRagdoll(float frameDeltaSeconds, DeliriumPoseFrame& output) {
    output = {};
    if (!gSession.active || !gSession.agent || !gSession.rig || !gSession.world ||
        !std::isfinite(frameDeltaSeconds) || frameDeltaSeconds < 0.0f) return false;

    // Advance at Delirium's fixed 60 Hz regardless of the GTA callback rate.
    // The latest device log measured about 30 callbacks/s while the game UI
    // reported 60 FPS, so one step per callback silently halved physics speed.
    constexpr float kFixedStepSeconds = 1.0f / 60.0f;
    constexpr float kMaxAccumulatedTime = 0.20f;
    constexpr std::uint32_t kMaxStepsPerCallback = 12;
    const float acceptedDelta = std::min(frameDeltaSeconds, kMaxAccumulatedTime);
    gSession.fixedStepAccumulator = std::min(
        gSession.fixedStepAccumulator + acceptedDelta, kMaxAccumulatedTime);

    std::uint32_t stepsThisCallback = 0;
    while (gSession.fixedStepAccumulator + 1.0e-6f >= kFixedStepSeconds &&
           stepsThisCallback < kMaxStepsPerCallback) {
        gSession.previousPoseOutput = gSession.poseOutput;
        if (gApi.agentStep(gSession.agent, gSession.world, kFixedStepSeconds) < 0) {
            Log(LastError("Delirium fixed physics step failed"));
            return false;
        }
        const std::int32_t hipsIndex =
            gApi.rigPose(gSession.rig, gSession.agent, gSession.poseOutput.data());
        if (hipsIndex < 0 ||
            static_cast<std::size_t>(hipsIndex) >= gSession.matrixIndices.size()) {
            Log(LastError("nm_rig_pose failed during fixed physics step"));
            return false;
        }
        for (std::size_t i=0; i<gSession.matrixIndices.size()*4+3; ++i) {
            if (!std::isfinite(gSession.poseOutput[i])) {
                Log("Delirium fixed-step output contains a non-finite transform.");
                return false;
            }
        }
        gSession.poseHipsRigIndex=hipsIndex;
        gSession.poseHistoryValid=true;
        gSession.fixedStepAccumulator -= kFixedStepSeconds;
        ++stepsThisCallback;
        ++gSession.diagnosticPhysicsSteps;
    }

    // Measure actual callback and physics rates separately. A 30 Hz callback
    // should produce approximately two 60 Hz physics steps per callback.
    ++gSession.diagnosticFrames;
    gSession.diagnosticElapsed += frameDeltaSeconds;
    if (gSession.diagnosticFrames == 1) {
        gSession.diagnosticMinDelta = frameDeltaSeconds;
        gSession.diagnosticMaxDelta = frameDeltaSeconds;
    } else {
        gSession.diagnosticMinDelta = std::min(gSession.diagnosticMinDelta, frameDeltaSeconds);
        gSession.diagnosticMaxDelta = std::max(gSession.diagnosticMaxDelta, frameDeltaSeconds);
    }
    if (gSession.diagnosticFrames >= 120 && gSession.diagnosticElapsed > 0.0f) {
        const float observedHz =
            static_cast<float>(gSession.diagnosticFrames) / gSession.diagnosticElapsed;
        const float physicsHz =
            static_cast<float>(gSession.diagnosticPhysicsSteps) / gSession.diagnosticElapsed;
        const float stepsPerCallback =
            static_cast<float>(gSession.diagnosticPhysicsSteps) /
            static_cast<float>(gSession.diagnosticFrames);
        Log("Delirium timing: callbacks=" + std::to_string(gSession.diagnosticFrames) +
            ", physics steps=" + std::to_string(gSession.diagnosticPhysicsSteps) +
            ", observed callback rate=" + std::to_string(observedHz) +
            " Hz, physics rate=" + std::to_string(physicsHz) +
            " Hz, steps/callback=" + std::to_string(stepsPerCallback) +
            ", frame delta min/max=" +
            std::to_string(gSession.diagnosticMinDelta * 1000.0f) + "/" +
            std::to_string(gSession.diagnosticMaxDelta * 1000.0f) + " ms.");
        gSession.diagnosticFrames = 0;
        gSession.diagnosticPhysicsSteps = 0;
        gSession.diagnosticElapsed = 0.0f;
        gSession.diagnosticMinDelta = 0.0f;
        gSession.diagnosticMaxDelta = 0.0f;
    }

    if (!gSession.poseHistoryValid) {
        Log("Delirium pose interpolation history is not initialized.");
        return false;
    }

    const float alpha=std::clamp(gSession.fixedStepAccumulator/kFixedStepSeconds,0.0f,1.0f);
    output.nodeCount = gSession.matrixIndices.size();
    output.hipsRigIndex = gSession.poseHipsRigIndex;
    output.metresPerGameUnit = gSession.metresPerGameUnit;
    output.matrixIndices.fill(-1);
    for (std::size_t i = 0; i < output.nodeCount; ++i) {
        output.matrixIndices[i] = gSession.matrixIndices[i];
        const std::size_t base = i * 4;
        const Quat previous{
            gSession.previousPoseOutput[base+0], gSession.previousPoseOutput[base+1],
            gSession.previousPoseOutput[base+2], gSession.previousPoseOutput[base+3]
        };
        const Quat current{
            gSession.poseOutput[base+0], gSession.poseOutput[base+1],
            gSession.poseOutput[base+2], gSession.poseOutput[base+3]
        };
        if (!IsUsableQuaternion(previous) || !IsUsableQuaternion(current)) return false;
        output.localRotations[i] = NlerpShortest(previous,current,alpha);
        if (!IsFinite(output.localRotations[i])) return false;
    }
    const std::size_t rootBase = output.nodeCount * 4;
    const Vec3 previousHips{
        gSession.previousPoseOutput[rootBase+0],
        gSession.previousPoseOutput[rootBase+1],
        gSession.previousPoseOutput[rootBase+2]
    };
    const Vec3 currentHips{
        gSession.poseOutput[rootBase+0],
        gSession.poseOutput[rootBase+1],
        gSession.poseOutput[rootBase+2]
    };
    output.hipsPositionMetres = {
        previousHips.x+(currentHips.x-previousHips.x)*alpha,
        previousHips.y+(currentHips.y-previousHips.y)*alpha,
        previousHips.z+(currentHips.z-previousHips.z)*alpha
    };
    return IsFinite(output.hipsPositionMetres);
}

bool UpdateDeliriumRagdollWorld(CPed* ped, const SkeletonPose& pose) {
    if (!gSession.active || !ped || !pose.valid) return false;
    if (!gApi.worldSetMesh) return true;
#if defined(__ANDROID__)
    // Collision sampling is deliberately best-effort: a missed/invalid sample
    // keeps the previous mesh (or the lower safety floor) and never tears down
    // a functioning native ragdoll.
    (void)UpdateTerrainPatch(ped, false);
#endif
    return true;
}

bool DeliriumRagdollMatchesPose(const SkeletonPose& pose) {
    if (!gSession.active || !pose.valid || pose.hanimNodeCount != gSession.matrixIndices.size()) return false;
    for (std::size_t rigIndex = 0; rigIndex < gSession.matrixIndices.size(); ++rigIndex) {
        const std::size_t matrixIndex = static_cast<std::size_t>(gSession.matrixIndices[rigIndex]);
        if (matrixIndex >= pose.hanimNodeCount ||
            pose.hanimNodeTags[matrixIndex] != gSession.nodeTags[rigIndex]) return false;
        const std::int32_t parentMatrixIndex = pose.hanimParentIndices[matrixIndex];
        const std::int32_t expectedParent = gSession.parentByRigIndex[rigIndex] < 0
            ? -1 : gSession.matrixIndices[static_cast<std::size_t>(gSession.parentByRigIndex[rigIndex])];
        if (parentMatrixIndex != expectedParent) return false;
    }
    return true;
}

void StopDeliriumRagdoll() {
    if (gSession.active || gSession.world || gSession.agent || gSession.rig ||
        gSession.baseBuild || gSession.fittedBuild) {
        DestroySession();
    }
}

} // namespace newdoll
