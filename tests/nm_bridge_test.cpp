// Runs the bridge against the real Delirium library with a stand-in CJ skeleton.
#include <cstdio>
#include <cstdlib>
#include "../src/nm_bridge.hpp"
#include "../src/nm_data.h"
using namespace nd;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s (%s)\n", __LINE__, #c, doll.error.c_str()); std::exit(1); } } while (0)
static Skeleton cj(float x, float y) {
    struct N { int tag, parent; V3 p; };
    static const N nodes[] = {
        {0,-1,{0,0,1.0f}},{1,0,{0,0,1.0f}},{2,1,{0,0,1.08f}},{3,2,{0,0,1.28f}},{4,3,{0,0,1.55f}},{5,4,{0,0,1.64f}},{8,5,{0,0.05f,1.66f}},
        {21,4,{0.05f,0,1.52f}},{22,7,{0.19f,0,1.48f}},{23,8,{0.22f,0,1.19f}},{24,9,{0.23f,0.02f,0.93f}},{25,10,{0.23f,0.02f,0.84f}},
        {31,4,{-0.05f,0,1.52f}},{32,12,{-0.19f,0,1.48f}},{33,13,{-0.22f,0,1.19f}},{34,14,{-0.23f,0.02f,0.93f}},{35,15,{-0.23f,0.02f,0.84f}},
        {41,1,{-0.10f,0,0.95f}},{42,17,{-0.11f,0.01f,0.52f}},{43,18,{-0.11f,-0.01f,0.09f}},{44,19,{-0.11f,0.14f,0.03f}},
        {51,1,{0.10f,0,0.95f}},{52,21,{0.11f,0.01f,0.52f}},{53,22,{0.11f,-0.01f,0.09f}},{54,23,{0.11f,0.14f,0.03f}}};
    Skeleton s;
    for (const N& n : nodes) { s.tag.push_back(n.tag); s.parent.push_back(n.parent); s.bone.push_back({{{1,0,0},{0,1,0},{0,0,1}}, n.p + V3{x,y,0}}); }
    return s;
}
static float len(V3 v) { return std::sqrt(dot(v, v)); }
static V3 of(const Skeleton& s, int tag) { for (size_t i = 0; i < s.tag.size(); ++i) if (s.tag[i] == tag) return s.bone[i].p; return {}; }
int main() {
    Ragdoll doll; std::string error;
    NmBuild* base = init(kNumbers, kCharacter, error);
    if (!base) { std::printf("init: %s\n", error.c_str()); return 1; }
    const Skeleton rest = cj(2000, -1500);
    const Skeleton before = cj(2000, -1500.05f);
    CHECK(doll.start(base, rest, rest, before, 1.0f/30, 0.0f));
    Skeleton pose = rest; CHECK(doll.step(0.0f, pose));
    float snap = 0; for (size_t i = 0; i < pose.bone.size(); ++i) snap = std::fmax(snap, len(pose.bone[i].p - rest.bone[i].p));
    std::printf("takeover snap %.3f m\n", snap); CHECK(snap < 0.08f);
    for (int f = 0; f < 150; ++f) CHECK(doll.step(1.0f/30, pose));
    std::printf("dead after 5 s: head z %.2f, hips z %.2f, moved %.2f m forward\n", of(pose, 5).z, of(pose, 1).z, of(pose, 1).y - of(rest, 1).y);
    CHECK(of(pose, 5).z < 0.7f && of(pose, 5).z > -0.1f); CHECK(of(pose, 1).z > -0.1f);
    CHECK(std::fabs(len(of(pose, 42) - of(pose, 41)) - len(of(rest, 42) - of(rest, 41))) < 0.001f);
    for (int weapon : {0, 4, 24, 25, 38, 16, 51, 49, 54, 53, -1}) {
        Death death; death.weapon = weapon; death.hasFrom = true; death.from = of(rest, 3) + V3{0, 4, 0};
        CHECK(doll.start(base, rest, rest, rest, 1.0f/30, 0.0f, death)); pose = rest; float lowest = 10;
        for (int f = 0; f < 240; ++f) { CHECK(doll.step(1.0f/30, pose)); for (const Bone& b : pose.bone) lowest = std::fmin(lowest, b.p.z); }
        std::printf("weapon %2d: head z %.2f, hips moved %+.2f m, lowest bone %.2f\n", weapon, of(pose, 5).z, of(pose, 1).y - of(rest, 1).y, lowest);
        CHECK(lowest > -0.3f && of(pose, 5).z < 0.7f);
    }
    Skeleton turned = rest; const V3 pivot = of(rest, 1); const float yaw = 2.1f;
    const float yq[4] = {0, 0, std::sin(yaw/2), std::cos(yaw/2)};
    for (size_t i = 0; i < turned.bone.size(); ++i) {
        const float a = 0.7f*i; const float bq[4] = {std::sin(a)/std::sqrt(3.f), std::sin(a)/std::sqrt(3.f), std::sin(a)/std::sqrt(3.f), std::cos(a)};
        turned.bone[i].R = mul(fromQuat(yq), fromQuat(bq)); turned.bone[i].p = pivot + mul(fromQuat(yq), rest.bone[i].p - pivot);
    }
    CHECK(doll.start(base, turned, turned, turned, 1.0f/30, 0.0f)); pose = turned; CHECK(doll.step(0.0f, pose));
    float worst = 0, twist = 0;
    for (size_t i = 0; i < pose.bone.size(); ++i) { worst = std::fmax(worst, len(pose.bone[i].p - turned.bone[i].p)); twist = std::fmax(twist, len(pose.bone[i].R.r - turned.bone[i].R.r) + len(pose.bone[i].R.u - turned.bone[i].R.u)); }
    std::printf("turned takeover snap %.3f m, rotation error %.3f\n", worst, twist); CHECK(worst < 0.08f && twist < 0.05f);
    for (int f = 0; f < 150; ++f) CHECK(doll.step(1.0f/30, pose));
    float stretch = 0;
    for (size_t i = 1; i < pose.bone.size(); ++i) { const int par = pose.parent[i]; stretch = std::fmax(stretch, std::fabs(len(pose.bone[i].p - pose.bone[par].p) - len(turned.bone[i].p - turned.bone[par].p))); }
    std::printf("turned dead: head z %.2f, worst bone stretch %.4f m\n", of(pose, 5).z, stretch);
    CHECK(of(pose, 5).z < 0.7f && of(pose, 5).z > -0.1f && stretch < 0.002f);
    Death living; living.living = true; CHECK(doll.start(base, rest, rest, before, 1.0f/30, 0.0f, living)); pose = rest;
    for (int f = 0; f < 240; ++f) CHECK(doll.step(1.0f/60, pose));
    CHECK(!doll.isDead()); std::puts("living recovery path: alive flag preserved");
    doll.stop(); nm_build_destroy(base); std::puts("OK");
}
