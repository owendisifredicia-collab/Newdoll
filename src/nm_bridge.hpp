// CJ's HAnim skeleton <-> Delirium rig. No GTA/AML headers here, so it is testable on a PC.
// Space: GTA SA and Delirium are both metres, Z up, right-handed, so no axis conversion.
#pragma once
#include <cmath>
#include <string>
#include <vector>
#include "delirium_physics.h"
extern "C" int32_t nm_unlock_own(const char* profile);

namespace nd {
struct V3 { float x, y, z; };
inline V3 operator+(V3 a, V3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x*s, a.y*s, a.z*s}; }
inline float dot(V3 a, V3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
struct M3 { V3 r, u, a; };
inline V3 mul(const M3& m, V3 v) { return m.r*v.x + m.u*v.y + m.a*v.z; }
inline V3 tmul(const M3& m, V3 v) { return {dot(m.r, v), dot(m.u, v), dot(m.a, v)}; }
inline M3 mul(const M3& a, const M3& b) { return {mul(a, b.r), mul(a, b.u), mul(a, b.a)}; }
inline M3 transpose(const M3& m) { return {{m.r.x, m.u.x, m.a.x}, {m.r.y, m.u.y, m.a.y}, {m.r.z, m.u.z, m.a.z}}; }
struct Bone { M3 R; V3 p; };

inline void toQuat(const M3& m, float* q) {
    const float t = m.r.x + m.u.y + m.a.z;
    float x, y, z, w;
    if (t > 0) { float s = std::sqrt(t+1)*2; w = s/4; x = (m.u.z-m.a.y)/s; y = (m.a.x-m.r.z)/s; z = (m.r.y-m.u.x)/s; }
    else if (m.r.x > m.u.y && m.r.x > m.a.z) { float s = std::sqrt(1+m.r.x-m.u.y-m.a.z)*2; w = (m.u.z-m.a.y)/s; x = s/4; y = (m.u.x+m.r.y)/s; z = (m.a.x+m.r.z)/s; }
    else if (m.u.y > m.a.z) { float s = std::sqrt(1+m.u.y-m.r.x-m.a.z)*2; w = (m.a.x-m.r.z)/s; x = (m.u.x+m.r.y)/s; y = s/4; z = (m.a.y+m.u.z)/s; }
    else { float s = std::sqrt(1+m.a.z-m.r.x-m.u.y)*2; w = (m.r.y-m.u.x)/s; x = (m.a.x+m.r.z)/s; y = (m.a.y+m.u.z)/s; z = s/4; }
    const float n = std::sqrt(x*x+y*y+z*z+w*w);
    q[0] = x/n; q[1] = y/n; q[2] = z/n; q[3] = w/n;
}
inline M3 fromQuat(const float* q) {
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    return {{1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)},
            {2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x)},
            {2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)}};
}
struct Skeleton { std::vector<int> tag, parent; std::vector<Bone> bone; };
inline std::string lastError() { char e[300] = {0}; nm_last_error(e, sizeof e); return e; }
inline const char* partName(int tag) {
    switch (tag) {
        case 2: return "spine"; case 3: return "spine1"; case 4: return "neck"; case 5: return "head";
        case 21: return "r clavicle"; case 22: return "r upperarm"; case 23: return "r forearm"; case 24: return "r hand";
        case 31: return "l clavicle"; case 32: return "l upperarm"; case 33: return "l forearm"; case 34: return "l hand";
        case 41: return "l thigh"; case 42: return "l calf"; case 43: return "l foot";
        case 51: return "r thigh"; case 52: return "r calf"; case 53: return "r foot";
        default: return nullptr;
    }
}
struct Death { int weapon = -1; bool hasFrom = false; bool living = false; V3 from = {0, 0, 0}; };

class Ragdoll {
public:
    std::string error;
    ~Ragdoll() { stop(); }
    bool active() const { return rig_ != nullptr; }
    bool isDead() const { return agent_ && nm_agent_is_dead(agent_) == 1; }
    bool readyToHandBack() const { return rig_ && living_ && balanceStarted_ && nm_agent_is_settled(agent_) == 1; }
    void markDead() {
        if (!rig_ || !living_) return;
        nm_agent_task_stop(agent_);
        nm_msg_send_text(agent_, world_, "stopAllBehaviours");
        nm_agent_set_dead(agent_, 1);
        nm_agent_task_relax(agent_, -1.0f, -1.0f);
        living_ = false;
        balanceStarted_ = false;
        relaxed_ = true;
    }

    bool start(const NmBuild* base, const Skeleton& rest, const Skeleton& now, const Skeleton& before,
               float dt, float groundZ, const Death& death = {}) {
        stop();
        const int n = static_cast<int>(rest.tag.size());
        if (n <= 0 || now.tag != rest.tag || before.tag != rest.tag) return fail("skeleton changed");
        auto find = [&](int t) { for (int i = 0; i < n; ++i) if (rest.tag[i] == t) return i; return -1; };
        auto under = [&](int i, int a) { for (; i >= 0; i = rest.parent[i]) if (i == a) return true; return false; };
        const int spine = find(2), lt = find(41), rt = find(51);
        if (spine < 0 || lt < 0 || rt < 0) return fail("spine or thigh bone missing");
        int hips = rest.parent[lt];
        while (hips >= 0 && !(under(spine, hips) && under(rt, hips))) hips = rest.parent[hips];
        if (hips < 0) return fail("no common hips bone");

        index_.clear(); parent_.clear();
        std::vector<int> map, sub(n, -1);
        for (int i = 0; i < n; ++i) {
            if (!under(i, hips)) continue;
            sub[i] = static_cast<int>(index_.size());
            index_.push_back(i);
            parent_.push_back(i == hips ? -1 : sub[rest.parent[i]]);
            const char* name = partName(rest.tag[i]);
            map.push_back(i == hips ? 0 : name ? nm_rig_part_for_name(name) : -1);
        }
        const int bones = static_cast<int>(index_.size());
        origin_ = {now.bone[hips].p.x, now.bone[hips].p.y, groundZ};
        std::vector<float> at, restFrames = frames(rest, {rest.bone[hips].p.x, rest.bone[hips].p.y, 0});
        for (int b = 0; b < bones; ++b) at.insert(at.end(), &restFrames[b*7], &restFrames[b*7] + 3);

        float joints[63];
        if (nm_rig_joints(bones, parent_.data(), at.data(), map.data(), joints) < 0) return fail(lastError());
        build_ = nm_build_fit_sized(base, joints, NM_SIZE_AUTO);
        if (!build_) return fail(lastError());
        world_ = nm_world_create();
        if (!world_ || nm_world_set_scale(world_, nm_build_get_scale(build_)) < 0 ||
            nm_world_add_floor(world_, 0, 0, 0, 50.0f) < 0) return fail(lastError());
        const float feet[3] = {0, 0, 0};
        agent_ = nm_agent_create(build_, feet, 0.0f, 0.5f);
        if (!agent_) return fail(lastError());
        const float zero[3] = {0, 0, 0};
        for (int i = 0, parts = nm_agent_part_count(agent_); i < parts; ++i) {
            float p[3], q[4];
            if (nm_build_part_frame(build_, i, p, q) < 0 || nm_agent_set_part_state(agent_, i, p, q, zero, zero) < 0)
                return fail(lastError());
        }
        NmRig* rig = nm_rig_create(agent_, bones, parent_.data(), restFrames.data(), map.data());
        if (!rig) return fail(lastError());
        rig_ = rig;
        const std::vector<float> a = frames(now, origin_), b = frames(before, origin_);
        if (nm_rig_take(rig_, agent_, a.data(), dt > 0 ? b.data() : nullptr, dt > 0 ? dt : 0) < 0) return fail(lastError());

        time_ = 0; accumulator_ = 0; relaxed_ = false;
        living_ = death.living;
        balanceStarted_ = false;
        if (!react(death, rest, now)) return fail(lastError());
        return true;
    }

    bool step(float dt, Skeleton& pose) {
        if (!rig_) return false;
        accumulator_ += std::fmin(std::fmax(dt, 0.0f), 0.1f);
        for (; accumulator_ >= 1.0f/60; accumulator_ -= 1.0f/60) {
            time_ += 1.0f/60;
            if (!relaxed_ && time_ > relaxAt_) {
                if (nm_agent_task_stop(agent_) < 0 ||
                    nm_msg_send_text(agent_, world_, "stopAllBehaviours") < 0)
                    return fail(lastError());
                if (living_) {
                    if (nm_agent_task_balance(agent_, world_, "*", nullptr) < 0)
                        return fail(lastError());
                    balanceStarted_ = true;
                } else {
                    if (nm_agent_set_dead(agent_, 1) < 0 ||
                        nm_agent_task_relax(agent_, -1.0f, -1.0f) < 0)
                        return fail(lastError());
                }
                relaxed_ = true;
            }
            if (nm_agent_step(agent_, world_, 1.0f/60) < 0) return fail(lastError());
        }
        const int bones = static_cast<int>(index_.size()), n = static_cast<int>(pose.bone.size());
        std::vector<float> out(bones*4 + 3);
        const int root = nm_rig_pose(rig_, agent_, out.data());
        if (root < 0) return fail(lastError());
        for (float v : out) if (!std::isfinite(v)) return fail("physics went non-finite");

        const std::vector<Bone> cur = pose.bone;
        const int hips = index_[root];
        const Bone hipsNew = {fromQuat(&out[root*4]), V3{out[bones*4], out[bones*4+1], out[bones*4+2]} + origin_};
        for (int b = 0; b < bones; ++b) {
            const int i = index_[b], p = parent_[b] < 0 ? -1 : index_[parent_[b]];
            if (p < 0) { pose.bone[i] = hipsNew; continue; }
            pose.bone[i].R = mul(pose.bone[p].R, fromQuat(&out[b*4]));
            pose.bone[i].p = pose.bone[p].p + mul(pose.bone[p].R, tmul(cur[p].R, cur[i].p - cur[p].p));
        }
        const M3 delta = mul(hipsNew.R, transpose(cur[hips].R));
        std::vector<bool> inRig(n, false);
        for (int i : index_) inRig[i] = true;
        for (int i = 0; i < n; ++i)
            if (!inRig[i]) pose.bone[i] = {mul(delta, cur[i].R), hipsNew.p + mul(delta, cur[i].p - cur[hips].p)};
        return true;
    }

    void stop() {
        if (rig_) nm_rig_destroy(rig_);
        if (agent_) nm_agent_destroy(agent_);
        if (world_) nm_world_destroy(world_);
        if (build_) nm_build_destroy(build_);
        rig_ = nullptr; agent_ = nullptr; world_ = nullptr; build_ = nullptr;
        living_ = false; balanceStarted_ = false; relaxed_ = false;
    }

private:
    bool react(const Death& d, const Skeleton& rest, const Skeleton& now) {
        auto find = [&](int t) { for (size_t i = 0; i < rest.tag.size(); ++i) if (rest.tag[i] == t) return static_cast<int>(i); return -1; };
        const int chest = find(3), head = find(5), foot = find(43), toe = find(44);
        if (chest < 0 || head < 0 || foot < 0 || toe < 0) return false;
        V3 dir = d.hasFrom ? now.bone[chest].p - d.from : now.bone[foot].p - now.bone[toe].p;
        dir.z = 0;
        const float len = std::sqrt(dot(dir, dir));
        dir = len > 1e-3f ? dir * (1 / len) : V3{0, -1, 0};
        const V3 c = now.bone[chest].p - origin_, h = now.bone[head].p - origin_;
        const float chestAt[3] = {c.x, c.y, c.z}, headAt[3] = {h.x, h.y, h.z}, way[3] = {dir.x, dir.y, dir.z};
        auto push = [&](const float* at, float newtonSeconds) {
            const float impulse[3] = {dir.x * newtonSeconds, dir.y * newtonSeconds, 0};
            return nm_agent_apply_push(agent_, at, impulse) >= 0;
        };
        const int w = d.weapon;
        if ((w >= 22 && w <= 34) || w == 38) {
            relaxAt_ = 1.5f;
            return nm_agent_task_shot(agent_, world_, "*", nm_rig_part_for_name("spine1"), chestAt, way, 100.0f) >= 0 &&
                   push(chestAt, (w >= 25 && w <= 27) ? 180.0f : 50.0f);
        }
        if (w == 16 || w == 35 || w == 36 || w == 39 || w == 51) {
            relaxAt_ = 4.0f;
            const float blast[3] = {c.x - dir.x, c.y - dir.y, 0.2f};
            return nm_agent_task_explosion(agent_, world_, blast, 5.0f, 12.0f) >= 0;
        }
        if (w == 49 || w == 50) {
            relaxAt_ = 1.0f;
            const float dv[3] = {dir.x * 5, dir.y * 5, 2.5f};
            return nm_agent_add_velocity(agent_, dv) >= 0 && nm_agent_task_catch_fall(agent_, nullptr) >= 0;
        }
        if (w == 54) {
            relaxAt_ = 1.0f;
            return nm_agent_task_catch_fall(agent_, nullptr) >= 0;
        }
        if (w >= 0 && w <= 15) {
            relaxAt_ = 0.5f;
            return nm_agent_task_balance(agent_, world_, nullptr, nullptr) >= 0 && push(headAt, 70.0f);
        }
        relaxAt_ = 0.8f;
        return nm_agent_task_balance(agent_, world_, nullptr, nullptr) >= 0;
    }

    std::vector<float> frames(const Skeleton& s, V3 origin) const {
        std::vector<float> f;
        for (int i : index_) {
            const V3 p = s.bone[i].p - origin;
            float q[4];
            toQuat(s.bone[i].R, q);
            f.insert(f.end(), {p.x, p.y, p.z, q[0], q[1], q[2], q[3]});
        }
        return f;
    }
    bool fail(const std::string& why) { error = why; stop(); return false; }

    std::vector<int> index_, parent_;
    NmRig* rig_ = nullptr;
    NmAgent* agent_ = nullptr;
    NmWorld* world_ = nullptr;
    NmBuild* build_ = nullptr;
    V3 origin_ = {0, 0, 0};
    float time_ = 0, accumulator_ = 0, relaxAt_ = 0.8f;
    bool relaxed_ = false, living_ = false, balanceStarted_ = false;
};

inline NmBuild* init(const char* numbers, const char* character, std::string& error) {
    if (nm_unlock_own(numbers) < 0 || nm_init_character(character) < 0) { error = lastError(); return nullptr; }
    NmBuild* b = nm_build_from_character(character);
    if (!b) error = lastError();
    return b;
}
}  // namespace nd
