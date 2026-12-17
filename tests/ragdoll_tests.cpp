#include "ragdoll_core/bsp_extractor.h"
#include "ragdoll_core/math_utils.h"
#include "ragdoll_core/mdl_slicer.h"
#include "ragdoll_core/physics_backend.h"
#include "ragdoll_core/studio_format.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

std::string GetTestDeliriumLibPath() {
    if (const char* envPath = std::getenv("RAGDOLL_DELIRIUM_LIB")) {
        if (envPath[0] != '\0') return std::string(envPath);
    }
    return {};
}

void Check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "  [FAIL] %s\n", msg);
        g_failures++;
    }
}

float MaxMatrixDiff(const ragdoll::Mat3x4& a, const ragdoll::Mat3x4& b) {
    float mx = 0.0f;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            mx = std::max(mx, std::fabs(a.m[r][c] - b.m[r][c]));
        }
    }
    return mx;
}

void TestStudioAngleMath() {
    std::printf("[Test 1] GoldSrc StudioSetUpTransform angle round-trip...\n");
    std::mt19937 rng(42);
    std::uniform_real_distribution<float> pitchDist(-89.5f, 89.5f);
    std::uniform_real_distribution<float> yawRollDist(-180.0f, 180.0f);

    float worstErr = 0.0f;
    for (int i = 0; i < 500; ++i) {
        float netAng[3] = {pitchDist(rng), yawRollDist(rng), yawRollDist(rng)};
        ragdoll::Mat3x4 m1;
        ragdoll::StudioAnglesToMatrix(netAng, m1);

        ragdoll::Vec3 recovered{};
        ragdoll::MatrixToStudioAngles(m1, nullptr, recovered);

        float recArr[3] = {recovered.x, recovered.y, recovered.z};
        ragdoll::Mat3x4 m2;
        ragdoll::StudioAnglesToMatrix(recArr, m2);

        worstErr = std::max(worstErr, MaxMatrixDiff(m1, m2));
    }

    // Explicit gimbal lock cases (+90 / -90 pitch)
    for (float lockPitch : {-90.0f, 90.0f}) {
        for (float yaw : {-135.0f, 0.0f, 72.0f}) {
            float netAng[3] = {lockPitch, yaw, 25.0f};
            ragdoll::Mat3x4 m1;
            ragdoll::StudioAnglesToMatrix(netAng, m1);

            ragdoll::Vec3 prev{lockPitch, yaw, 25.0f};
            ragdoll::Vec3 recovered{};
            ragdoll::MatrixToStudioAngles(m1, &prev, recovered);

            float recArr[3] = {recovered.x, recovered.y, recovered.z};
            ragdoll::Mat3x4 m2;
            ragdoll::StudioAnglesToMatrix(recArr, m2);
            worstErr = std::max(worstErr, MaxMatrixDiff(m1, m2));
        }
    }

    std::printf("  Worst 3x3 basis round-trip error = %.6f\n", worstErr);
    Check(worstErr < 1e-4f, "MatrixToStudioAngles round-trip error < 1e-4");
}

bool TestRealMdlSlicing(ragdoll::MdlSliceResult& outLeetRes) {
    std::printf("[Test 2] Real CS 1.6 MDL v10 binary slicing & validation...\n");
    const std::vector<std::string> paths = {
        "Z:/steam/steamapps/common/Half-Life/cstrike/models/player/leet/leet.mdl",
        "Z:/steam/steamapps/common/Half-Life/cstrike/models/player/gign/gign.mdl",
        "Z:/steam/steamapps/common/Half-Life/cstrike/models/player/vip/vip.mdl",
        "Z:/steam/steamapps/common/Half-Life/cstrike_hd/models/player/leet/leet.mdl",
        "Z:/steam/steamapps/common/Half-Life/cstrike/models/baloncuaga_outfits/leet.mdl"
    };

    int slicedCount = 0;
    for (const auto& p : paths) {
        if (!std::filesystem::exists(p)) {
            std::printf("  (skip missing optional test file: %s)\n", p.c_str());
            continue;
        }
        auto res = ragdoll::MdlSlicer::SliceFromFile(p);
        std::printf("  Sliced %-72s -> ok=%d size=%zu bytes mask=0x%x\n",
            p.c_str(), res.ok ? 1 : 0, res.outputMdlBytes.size(), res.meta.presentPartsMask);
        if (!res.ok) {
            std::fprintf(stderr, "    error: %s\n", res.error.c_str());
        }
        Check(res.ok, "MdlSlicer::SliceFromFile succeeded");

        std::string valErr;
        const bool valid = ragdoll::MdlSlicer::ValidateGeneratedMdl(
            res.outputMdlBytes.data(), res.outputMdlBytes.size(), &valErr);
        if (!valid) {
            std::fprintf(stderr, "    validate error: %s\n", valErr.c_str());
        }
        Check(valid, "ValidateGeneratedMdl passed Mod_LoadStudioModel invariants");
        Check(res.suggestedFilename.find("_v3_") != std::string::npos, "Sliced filename bumped to _v3_ cache tag");

        // Verify Valve/CS smooth helper bones ("-- L Knee", "-- R Elbow", "-- R Butt", "-- Neck smooth")
        // inherit their true parent bone's partId instead of tearing away into child parts
        int helperChecked = 0;
        bool helpersMatchParent = true;
        for (size_t bi = 0; bi < res.meta.bones.size(); ++bi) {
            const auto& bm = res.meta.bones[bi];
            size_t pos = 0;
            while (pos < bm.name.size() && bm.name[pos] == ' ') ++pos;
            if (pos + 2 <= bm.name.size() && bm.name[pos] == '-' && bm.name[pos + 1] == '-') {
                if (bm.parent >= 0 && static_cast<size_t>(bm.parent) < res.meta.bones.size()) {
                    helperChecked++;
                    if (bm.partId != res.meta.bones[static_cast<size_t>(bm.parent)].partId) {
                        helpersMatchParent = false;
                        std::fprintf(stderr, "    helper bone '%s' part=%d != parent '%s' part=%d\n",
                            bm.name.c_str(), bm.partId,
                            res.meta.bones[static_cast<size_t>(bm.parent)].name.c_str(),
                            res.meta.bones[static_cast<size_t>(bm.parent)].partId);
                    }
                }
            }
        }
        if (helperChecked > 0) {
            Check(helpersMatchParent, "All '--' smooth helper bones inherited their parent bone partId");
        }

        if (slicedCount == 0) {
            outLeetRes = std::move(res);
        }
        slicedCount++;
    }

    if (slicedCount == 0) {
        std::printf("  [INFO] No local Steam CS 1.6 .mdl files found; skipping local-asset tests (CI mode).\n");
        return false;
    }

    Check(outLeetRes.ok, "At least 1 real CS 1.6 .mdl sliced");
    return outLeetRes.ok;
}

ragdoll::BspCollisionMesh MakeTestWorldMesh(ragdoll::Vec3& outSpawnOrigin) {
    ragdoll::BspCollisionMesh mesh;
    const std::string dust2 = "Z:/steam/steamapps/common/Half-Life/cstrike/maps/de_dust2.bsp";
    if (std::filesystem::exists(dust2)) {
        std::string err;
        if (ragdoll::BspExtractor::ExtractFromFile(dust2, mesh, false, &err)) {
            std::printf("  Loaded real de_dust2.bsp: %d verts, %d tris\n", mesh.VertexCount(), mesh.TriangleCount());
            // CT spawn open area on de_dust2 (~x=250, y=2400, floor z ~ -128 -> spawn at z = -60)
            // Even safer: pick a guaranteed flat floor triangle near center of map from the BSP itself!
            for (int32_t ti = 0; ti < mesh.TriangleCount(); ++ti) {
                const uint32_t i0 = mesh.indices[ti * 3 + 0];
                const uint32_t i1 = mesh.indices[ti * 3 + 1];
                const uint32_t i2 = mesh.indices[ti * 3 + 2];
                ragdoll::Vec3 v0{mesh.vertices[i0 * 3], mesh.vertices[i0 * 3 + 1], mesh.vertices[i0 * 3 + 2]};
                ragdoll::Vec3 v1{mesh.vertices[i1 * 3], mesh.vertices[i1 * 3 + 1], mesh.vertices[i1 * 3 + 2]};
                ragdoll::Vec3 v2{mesh.vertices[i2 * 3], mesh.vertices[i2 * 3 + 1], mesh.vertices[i2 * 3 + 2]};
                ragdoll::Vec3 n = ragdoll::Cross(v1 - v0, v2 - v0);
                const float area = 0.5f * ragdoll::Length(n);
                if (area > 4000.0f && ragdoll::Normalize(n).z > 0.99f) {
                    ragdoll::Vec3 c = (v0 + v1 + v2) / 3.0f;
                    outSpawnOrigin = {c.x, c.y, c.z + 40.0f};
                    std::printf("  Picked flat BSP floor patch (area=%.0f) at (%.1f, %.1f, %.1f)\n",
                        area, c.x, c.y, c.z);
                    return mesh;
                }
            }
            outSpawnOrigin = {0.0f, 0.0f, 100.0f};
            return mesh;
        }
    }

    // Fallback: flat 512x512 floor at z=0 with upward normal (+Z)
    mesh.vertices = {
        -512.0f, -512.0f, 0.0f,
         512.0f, -512.0f, 0.0f,
         512.0f,  512.0f, 0.0f,
        -512.0f,  512.0f, 0.0f
    };
    mesh.indices = {0, 1, 2, 0, 2, 3};
    outSpawnOrigin = {0.0f, 0.0f, 40.0f};
    return mesh;
}

void TestBulletBackend(const ragdoll::MdlSliceResult& leet, const ragdoll::BspCollisionMesh& worldMesh, const ragdoll::Vec3& spawnOrigin) {
    std::printf("[Test 3] BulletRagdollBackend simulation on BSP world...\n");
    ragdoll::RagdollManager mgr;
    mgr.SetRequestedMode(ragdoll::PhysicsMode::Bullet);
    Check(mgr.SetWorldMesh(worldMesh), "Bullet SetWorldMesh succeeded");
    const int32_t skelId = mgr.RegisterSkeleton(leet.meta);
    Check(skelId >= 0, "Bullet RegisterSkeleton succeeded");

    std::vector<ragdoll::Mat3x4> nowBones;
    const uint8_t ctrl[4] = {127, 127, 127, 127};
    const uint8_t blend[2] = {0, 0};
    Check(ragdoll::MdlSlicer::EvaluatePose(
        leet.meta.sourceMdlBytes.data(), leet.meta.sourceMdlBytes.size(),
        spawnOrigin, {0.0f, 0.0f, 0.0f}, 0, 0.0f, ctrl, blend, nowBones), "EvaluatePose succeeded");

    ragdoll::RagdollHitInfo hit{};
    hit.hitPos = spawnOrigin + ragdoll::Vec3{0.0f, 0.0f, 12.0f};
    hit.shotDir = {1.0f, 0.2f, 0.05f};
    hit.hitgroup = 2;
    hit.damage = 65.0f;
    hit.impulseScale = 1.0f;

    const int32_t h = mgr.SpawnRagdoll(skelId, nowBones, nowBones, 1.0f / 60.0f, hit);
    Check(h > 0, "Bullet SpawnRagdoll returned valid handle");

    ragdoll::RagdollPoseSnapshot initSnap{}, endSnap{};
    Check(mgr.GetRagdollPose(h, initSnap) && initSnap.valid, "Bullet initial pose valid");

    for (int step = 0; step < 180; ++step) {
        mgr.Step(1.0f / 60.0f);
    }
    Check(mgr.GetRagdollPose(h, endSnap) && endSnap.valid, "Bullet post-simulation pose valid");

    const float pelvisDrop = initSnap.parts[ragdoll::kPartPelvis].origin.z - endSnap.parts[ragdoll::kPartPelvis].origin.z;
    const float pelvisSlide = ragdoll::Length(
        ragdoll::Vec3{endSnap.parts[ragdoll::kPartPelvis].origin.x - initSnap.parts[ragdoll::kPartPelvis].origin.x,
                      endSnap.parts[ragdoll::kPartPelvis].origin.y - initSnap.parts[ragdoll::kPartPelvis].origin.y,
                      0.0f});
    std::printf("  Bullet pelvis: start=(%.1f,%.1f,%.1f) -> end=(%.1f,%.1f,%.1f) drop=%.1f slide=%.1f asleep=%d\n",
        initSnap.parts[0].origin.x, initSnap.parts[0].origin.y, initSnap.parts[0].origin.z,
        endSnap.parts[0].origin.x, endSnap.parts[0].origin.y, endSnap.parts[0].origin.z,
        pelvisDrop, pelvisSlide, endSnap.asleep ? 1 : 0);

    Check(std::isfinite(endSnap.parts[0].origin.z), "Bullet pelvis Z is finite");
    Check(pelvisDrop > 5.0f && pelvisDrop < 200.0f, "Bullet ragdoll fell and stopped on BSP floor (did not tunnel)");

    // Check parent-child limbs stayed connected (no explosion)
    float maxLimbDist = 0.0f;
    for (int32_t p = 1; p < ragdoll::kRagdollPartCount; ++p) {
        const int32_t par = ragdoll::GetRagdollPartParent(p);
        const float d = ragdoll::Length(endSnap.parts[p].origin - endSnap.parts[par].origin);
        maxLimbDist = std::max(maxLimbDist, d);
    }
    std::printf("  Bullet max parent-child limb distance = %.1f units\n", maxLimbDist);
    Check(maxLimbDist < 45.0f, "Bullet joints remained intact (< 45 units)");

    // Test debug info extraction on Bullet backend
    ragdoll::RagdollDebugInfo bulletDbg{};
    Check(mgr.GetRagdollDebugInfo(h, bulletDbg, false) && bulletDbg.valid, "Bullet GetRagdollDebugInfo valid");
    Check(bulletDbg.lines.size() >= 20, "Bullet debug info contains skeleton + capsule lines");

    // Test shooting the corpse on the ground
    const ragdoll::Vec3 rayFrom = endSnap.parts[ragdoll::kPartTorso].origin + ragdoll::Vec3{-50.0f, 0.0f, 15.0f};
    const ragdoll::Vec3 rayTo = endSnap.parts[ragdoll::kPartTorso].origin + ragdoll::Vec3{50.0f, 0.0f, -15.0f};
    ragdoll::Vec3 hitPt{};
    int32_t hitHandle = -1;
    const bool rayHit = mgr.RaycastImpulse(rayFrom, rayTo, 200.0f, &hitPt, &hitHandle);
    std::printf("  Bullet corpse raycast hit=%d handle=%d\n", rayHit ? 1 : 0, hitHandle);
    Check(rayHit && hitHandle == h, "Bullet corpse raycast hit active ragdoll");
}

void TestOpenDeliriumBackend(const ragdoll::MdlSliceResult& leet, const ragdoll::BspCollisionMesh& worldMesh, const ragdoll::Vec3& spawnOrigin) {
    std::printf("[Test 4] Open-Delirium++ Hybrid Euphoria (NO GTAIV.exe!) simulation on BSP world...\n");

    ragdoll::DeliriumConfig cfg;
    cfg.libraryPath = GetTestDeliriumLibPath();
    // Intentionally leave arenaDataDir empty first to prove 100% embedded zero-file standalone mode!
    cfg.arenaDataDir = "";

    ragdoll::RagdollManager mgr;
    const bool initOk = mgr.InitDelirium(cfg);
    std::printf("  %s", mgr.StatusSummary().c_str());
    Check(initOk && mgr.IsDeliriumAvailable(), "Open-Delirium++ standalone hybrid initialized with 0 external files");
    if (!initOk) return;

    mgr.SetRequestedMode(ragdoll::PhysicsMode::Delirium);
    Check(mgr.EffectiveMode() == ragdoll::PhysicsMode::Delirium, "EffectiveMode switched to Delirium");
    Check(mgr.SetWorldMesh(worldMesh), "Delirium SetWorldMesh succeeded");

    const int32_t skelId = mgr.RegisterSkeleton(leet.meta);
    Check(skelId >= 0, "Delirium RegisterSkeleton fitted leet.mdl Bip01 rig");
    if (skelId < 0) return;

    std::vector<ragdoll::Mat3x4> nowBones;
    const uint8_t ctrl[4] = {127, 127, 127, 127};
    const uint8_t blend[2] = {0, 0};
    ragdoll::MdlSlicer::EvaluatePose(
        leet.meta.sourceMdlBytes.data(), leet.meta.sourceMdlBytes.size(),
        spawnOrigin, {0.0f, 0.0f, 0.0f}, 0, 0.0f, ctrl, blend, nowBones);

    ragdoll::RagdollHitInfo hit{};
    hit.hitPos = spawnOrigin + ragdoll::Vec3{0.0f, 0.0f, 16.0f};
    hit.shotDir = {1.0f, 0.1f, 0.0f};
    hit.hitgroup = 2; // chest -> triggers active Euphoria stagger then collapse!
    hit.damage = 55.0f;
    hit.impulseScale = 1.0f;
    hit.euphoriaStaggerSec = 1.2f;

    const int32_t h = mgr.SpawnRagdoll(skelId, nowBones, nowBones, 1.0f / 60.0f, hit);
    Check(h > 0, "Delirium SpawnRagdoll created active Euphoria agent");
    if (h <= 0) return;

    ragdoll::RagdollPoseSnapshot snap0{}, snap1{}, snapQtr{}, snapMid{}, snapEnd{};
    Check(mgr.GetRagdollPose(h, snap0) && snap0.valid, "Delirium initial pose valid");

    float maxPelvisZ = snap0.parts[0].origin.z;
    float minPelvisZ = snap0.parts[0].origin.z;
    float maxObservedPartSpeed = 0.0f;

    for (int step = 1; step <= 180; ++step) {
        mgr.Step(1.0f / 60.0f);
        ragdoll::RagdollPoseSnapshot cur{};
        if (mgr.GetRagdollPose(h, cur) && cur.valid) {
            maxPelvisZ = std::max(maxPelvisZ, cur.parts[0].origin.z);
            minPelvisZ = std::min(minPelvisZ, cur.parts[0].origin.z);
            if (step == 1) snap1 = cur;
            else if (step == 15) snapQtr = cur;
            else if (step == 60) snapMid = cur;
            else if (step == 180) snapEnd = cur;
        }
        if (step == 2 || step == 15 || step == 60 || step == 180) {
            ragdoll::RagdollDebugInfo dbg{};
            if (mgr.GetRagdollDebugInfo(h, dbg, true) && dbg.valid) {
                maxObservedPartSpeed = std::max(maxObservedPartSpeed, dbg.maxPartSpeed);
            }
        }
    }

    Check(snapMid.valid, "Delirium mid-stagger pose valid");
    Check(snapEnd.valid, "Delirium collapsed pose valid");

    const float horizTravel = ragdoll::Length(ragdoll::Vec3{
        snapEnd.parts[0].origin.x - snap0.parts[0].origin.x,
        snapEnd.parts[0].origin.y - snap0.parts[0].origin.y,
        0.0f});

    std::printf("  Delirium pelvis (far BSP): t=0s (%.1f,%.1f,%.1f) -> 1step (%.1f,%.1f,%.1f) -> 0.25s (%.1f,%.1f,%.1f) -> 1s (%.1f,%.1f,%.1f) -> 3s (%.1f,%.1f,%.1f)\n",
        snap0.parts[0].origin.x, snap0.parts[0].origin.y, snap0.parts[0].origin.z,
        snap1.parts[0].origin.x, snap1.parts[0].origin.y, snap1.parts[0].origin.z,
        snapQtr.parts[0].origin.x, snapQtr.parts[0].origin.y, snapQtr.parts[0].origin.z,
        snapMid.parts[0].origin.x, snapMid.parts[0].origin.y, snapMid.parts[0].origin.z,
        snapEnd.parts[0].origin.x, snapEnd.parts[0].origin.y, snapEnd.parts[0].origin.z);
    std::printf("  Delirium telemetry: maxPelvisZ=%.1f (init=%.1f) horizTravel=%.1f u maxPartSpeed=%.1f u/s (%.1f m/s)\n",
        maxPelvisZ, snap0.parts[0].origin.z, horizTravel, maxObservedPartSpeed, maxObservedPartSpeed * ragdoll::kHlToMeters);

    Check(maxPelvisZ <= snap0.parts[0].origin.z + 12.0f, "Delirium NEVER launched upward into sky (maxPelvisZ <= initZ + 12)");
    Check(horizTravel <= 140.0f, "Delirium horizontal travel stayed realistic (<= 140 units)");
    Check(snapEnd.parts[0].origin.z < snap0.parts[0].origin.z - 10.0f, "Delirium dropped onto BSP floor");

    ragdoll::RagdollDebugInfo finalDbg{};
    Check(mgr.GetRagdollDebugInfo(h, finalDbg, true) && finalDbg.valid, "Delirium GetRagdollDebugInfo valid");
    Check(finalDbg.lines.size() >= 20, "Delirium debug info returned >= 20 skeleton/contact/vector lines");
    Check(std::isfinite(finalDbg.comPos.z) && finalDbg.maxPartSpeed < 600.0f, "Delirium debug CoM finite & speed < 600 u/s");
    std::printf("  Delirium debug lines=%zu touching=%d maxJoint=%.2f (p%d) rigWarn='%s'\n",
        finalDbg.lines.size(), finalDbg.touchingParts, finalDbg.maxJointRatio, finalDbg.worstJointIndex,
        finalDbg.rigWarning.empty() ? "none" : finalDbg.rigWarning.c_str());

    Check(finalDbg.rigWarning.empty(), "Delirium T-pose rig has ZERO nm_rig_check warnings on leet.mdl");

    // Verify kinematic socket pinning: 0.000-unit translation gap across all 10 visual parent-child joints
    auto maxSocketGap = [&](const ragdoll::RagdollPoseSnapshot& s) -> float {
        float worst = 0.0f;
        for (int32_t p = 1; p < ragdoll::kRagdollPartCount; ++p) {
            const auto& spec = leet.meta.parts[p];
            if (spec.parentPart < 0 || s.parts[p].severed || s.parts[spec.parentPart].severed) continue;
            const ragdoll::Vec3 sockParent = ragdoll::TransformPoint(s.parts[spec.parentPart].worldTransform, spec.socketInParentLocal);
            const ragdoll::Vec3 sockChild = ragdoll::TransformPoint(s.parts[p].worldTransform, spec.pivotInChildLocal);
            worst = std::max(worst, ragdoll::Length(sockParent - sockChild));
        }
        return worst;
    };
    const float worstGap = std::max({maxSocketGap(snap0), maxSocketGap(snapQtr), maxSocketGap(snapMid), maxSocketGap(snapEnd)});
    std::printf("  Delirium worst visual joint socket gap across t=0..3s = %.5f units\n", worstGap);
    Check(worstGap < 0.05f, "Delirium visual parent-child joint sockets stay pinned (< 0.05 units)");

    // Also test Delirium on a clean flat floor at z=0 (spawn z=38, feet at z~2)
    ragdoll::BspCollisionMesh flatFloor;
    flatFloor.vertices = {-512, -512, 0,  512, -512, 0,  512, 512, 0,  -512, 512, 0};
    flatFloor.indices = {0, 1, 2,  0, 2, 3};
    mgr.SetWorldMesh(flatFloor);
    const ragdoll::Vec3 flatOrigin{0.0f, 0.0f, 38.0f};
    ragdoll::MdlSlicer::EvaluatePose(
        leet.meta.sourceMdlBytes.data(), leet.meta.sourceMdlBytes.size(),
        flatOrigin, {0.0f, 0.0f, 0.0f}, 0, 0.0f, ctrl, blend, nowBones);
    ragdoll::RagdollHitInfo flatHit = hit;
    flatHit.hitPos = flatOrigin + ragdoll::Vec3{0.0f, 0.0f, 12.0f};
    const int32_t hFlat = mgr.SpawnRagdoll(skelId, nowBones, nowBones, 1.0f / 60.0f, flatHit);
    ragdoll::RagdollPoseSnapshot f0{}, f1{}, f60{}, f180{};
    mgr.GetRagdollPose(hFlat, f0);
    mgr.Step(1.0f / 60.0f);
    mgr.GetRagdollPose(hFlat, f1);
    for (int s = 1; s < 60; ++s) mgr.Step(1.0f / 60.0f);
    mgr.GetRagdollPose(hFlat, f60);
    for (int s = 0; s < 120; ++s) mgr.Step(1.0f / 60.0f);
    mgr.GetRagdollPose(hFlat, f180);
    std::printf("  Delirium flat-floor pelvis: t=0 (%.1f,%.1f,%.1f) -> 1step (%.1f,%.1f,%.1f) -> 1s (%.1f,%.1f,%.1f) -> 3s (%.1f,%.1f,%.1f)\n",
        f0.parts[0].origin.x, f0.parts[0].origin.y, f0.parts[0].origin.z,
        f1.parts[0].origin.x, f1.parts[0].origin.y, f1.parts[0].origin.z,
        f60.parts[0].origin.x, f60.parts[0].origin.y, f60.parts[0].origin.z,
        f180.parts[0].origin.x, f180.parts[0].origin.y, f180.parts[0].origin.z);
    Check(f180.parts[0].origin.z > -5.0f && f180.parts[0].origin.z < 40.0f, "Delirium flat-floor ragdoll settled cleanly on z=0 floor");

    bool allFinite = true;
    for (int32_t p = 0; p < ragdoll::kRagdollPartCount; ++p) {
        const auto& pp = snapEnd.parts[p];
        if (!std::isfinite(pp.origin.x) || !std::isfinite(pp.origin.y) || !std::isfinite(pp.origin.z) ||
            !std::isfinite(pp.studioAngles.x) || !std::isfinite(pp.studioAngles.y) || !std::isfinite(pp.studioAngles.z)) {
            allFinite = false;
        }
    }
    Check(allFinite, "All 11 Delirium visual limb poses & Studio angles are finite");

    const float moved = ragdoll::Length(snapEnd.parts[0].origin - snap0.parts[0].origin);
    const float drop = snap0.parts[0].origin.z - snapEnd.parts[0].origin.z;
    Check(moved > 5.0f, "Delirium Euphoria agent actively moved/reacted to gunshot");
    Check(drop < 200.0f, "Delirium Euphoria agent stayed supported by BSP floor (did not tunnel)");
}

void TestHitboxAndWeaponReactions(const ragdoll::MdlSliceResult& leet) {
    std::printf("[Test 5] Weapon power scaling (Glock vs AK47 vs AWP vs M3) & hitbox limb targeting...\n");

    ragdoll::BspCollisionMesh flatFloor;
    flatFloor.vertices = {-512, -512, 0,  512, -512, 0,  512, 512, 0,  -512, 512, 0};
    flatFloor.indices = {0, 1, 2,  0, 2, 3};

    const ragdoll::Vec3 origin{0.0f, 0.0f, 0.0f};
    const uint8_t ctrl[4] = {127, 127, 127, 127};
    const uint8_t blend[2] = {127, 127};
    std::vector<ragdoll::Mat3x4> nowBones;
    Check(ragdoll::MdlSlicer::EvaluatePose(
        leet.meta.sourceMdlBytes.data(), leet.meta.sourceMdlBytes.size(),
        origin, {0.0f, 0.0f, 0.0f}, -1, 0.0f, ctrl, blend, nowBones), "Neutral T-pose EvaluatePose succeeded");

    auto runWeaponCase = [&](ragdoll::RagdollManager& mgr, int32_t skelId, const ragdoll::RagdollHitInfo& hit,
                             float& outEarlyComSpeed, float& outHorizTravel, float& outMaxPelvisZ, float& outInitZ) {
        mgr.ClearAllRagdolls();
        const int32_t h = mgr.SpawnRagdoll(skelId, nowBones, nowBones, 1.0f / 60.0f, hit);
        Check(h > 0, "SpawnRagdoll succeeded in weapon test");
        if (h <= 0) return;

        ragdoll::RagdollPoseSnapshot s0{}, sEnd{};
        mgr.GetRagdollPose(h, s0);
        outInitZ = s0.parts[0].origin.z;
        outMaxPelvisZ = outInitZ;
        outEarlyComSpeed = 0.0f;

        for (int step = 1; step <= 90; ++step) {
            mgr.Step(1.0f / 60.0f);
            ragdoll::RagdollPoseSnapshot cur{};
            if (mgr.GetRagdollPose(h, cur) && cur.valid) {
                outMaxPelvisZ = std::max(outMaxPelvisZ, cur.parts[0].origin.z);
                if (step == 90) sEnd = cur;
            }
            if (step == 2) {
                ragdoll::RagdollDebugInfo dbg{};
                if (mgr.GetRagdollDebugInfo(h, dbg, false) && dbg.valid) {
                    outEarlyComSpeed = ragdoll::Length(dbg.comVel);
                }
            }
        }
        outHorizTravel = ragdoll::Length(ragdoll::Vec3{
            sEnd.parts[0].origin.x - s0.parts[0].origin.x,
            sEnd.parts[0].origin.y - s0.parts[0].origin.y,
            0.0f});
    };

    auto makeChestHit = [&](int32_t wpnId, float dmg, int32_t pellets) {
        ragdoll::RagdollHitInfo hit{};
        hit.hitPos = nowBones[leet.meta.parts[ragdoll::kPartTorso].anchorBone].Translation();
        hit.shotDir = {1.0f, 0.0f, 0.0f};
        hit.hitgroup = 2;
        hit.weaponId = wpnId;
        hit.damage = dmg;
        hit.pelletCount = pellets;
        hit.impulseScale = 1.0f;
        hit.euphoriaStaggerSec = 1.2f;
        if (pellets > 1) {
            const int32_t n = std::min(pellets, 8);
            hit.numStoredPellets = n;
            for (int32_t i = 0; i < n; ++i) {
                const float dy = static_cast<float>((i % 3) - 1) * 2.5f;
                const float dz = static_cast<float>((i / 3) - 1) * 2.5f;
                hit.pellets[static_cast<size_t>(i)] = {
                    hit.hitPos + ragdoll::Vec3{0.0f, dy, dz},
                    hit.shotDir,
                    2,
                    dmg / static_cast<float>(pellets)
                };
            }
        }
        return hit;
    };

    // 5a. Weapon force ordering in Delirium (and Bullet)
    ragdoll::DeliriumConfig cfg;
    cfg.libraryPath = GetTestDeliriumLibPath();
    ragdoll::RagdollManager mgr;
    const bool hasDelirium = mgr.InitDelirium(cfg);
    Check(hasDelirium, "Delirium initialized for weapon/hitbox tests");
    if (hasDelirium) {
        mgr.SetRequestedMode(ragdoll::PhysicsMode::Delirium);
        mgr.SetWorldMesh(flatFloor);
        const int32_t skelId = mgr.RegisterSkeleton(leet.meta);

        float spGlock = 0, trGlock = 0, mzGlock = 0, izGlock = 0;
        float spAk = 0, trAk = 0, mzAk = 0, izAk = 0;
        float spAwp = 0, trAwp = 0, mzAwp = 0, izAwp = 0;
        float spM3 = 0, trM3 = 0, mzM3 = 0, izM3 = 0;

        runWeaponCase(mgr, skelId, makeChestHit(ragdoll::kWpnGlock18, 22.0f, 1), spGlock, trGlock, mzGlock, izGlock);
        runWeaponCase(mgr, skelId, makeChestHit(ragdoll::kWpnAk47, 36.0f, 1), spAk, trAk, mzAk, izAk);
        runWeaponCase(mgr, skelId, makeChestHit(ragdoll::kWpnAwp, 115.0f, 1), spAwp, trAwp, mzAwp, izAwp);
        runWeaponCase(mgr, skelId, makeChestHit(ragdoll::kWpnM3, 144.0f, 8), spM3, trM3, mzM3, izM3);

        std::printf("  Delirium CoM speed (t=33ms): Glock=%.1f | AK47=%.1f | AWP=%.1f | M3(8p)=%.1f u/s\n",
            spGlock, spAk, spAwp, spM3);
        std::printf("  Delirium horiz travel (1.5s): Glock=%.1f | AK47=%.1f | AWP=%.1f | M3(8p)=%.1f u\n",
            trGlock, trAk, trAwp, trM3);

        Check(spGlock < spAk && spAk < spAwp, "Delirium weapon knockback ordering: Glock18 < AK47 < AWP");
        Check(spM3 > spGlock * 2.0f, "Delirium 8-pellet M3 shotgun is >2x stronger than Glock18");
        Check(mzGlock <= izGlock + 16.0f && mzAk <= izAk + 16.0f &&
              mzAwp <= izAwp + 16.0f && mzM3 <= izM3 + 16.0f,
              "None of Glock/AK47/AWP/M3 launched pelvis skyward (maxPelvisZ <= initZ + 16)");

        // 5b. Hitbox limb differentiation (Head vs RightArm vs LeftLeg)
        auto measureHitboxShift = [&](int32_t hitgroup, int32_t targetPart, float outShiftX[4]) {
            mgr.ClearAllRagdolls();
            ragdoll::RagdollHitInfo hit{};
            const auto& tSpec = leet.meta.parts[targetPart];
            hit.hitPos = ragdoll::ConcatTransforms(nowBones[tSpec.anchorBone], tSpec.anchorToPartLocal).Translation();
            hit.shotDir = {1.0f, 0.0f, 0.0f};
            hit.hitgroup = hitgroup;
            hit.weaponId = ragdoll::kWpnAk47;
            hit.damage = 40.0f;
            hit.impulseScale = 1.0f;
            hit.euphoriaStaggerSec = 1.0f;
            hit.isHeadshot = (hitgroup == 1);

            const int32_t h = mgr.SpawnRagdoll(skelId, nowBones, nowBones, 1.0f / 60.0f, hit);
            ragdoll::RagdollPoseSnapshot s0{}, s4{};
            mgr.GetRagdollPose(h, s0);
            for (int step = 0; step < 4; ++step) mgr.Step(1.0f / 60.0f);
            mgr.GetRagdollPose(h, s4);

            outShiftX[0] = s4.parts[ragdoll::kPartHead].origin.x - s0.parts[ragdoll::kPartHead].origin.x;
            outShiftX[1] = s4.parts[ragdoll::kPartRForearm].origin.x - s0.parts[ragdoll::kPartRForearm].origin.x;
            outShiftX[2] = s4.parts[ragdoll::kPartLCalf].origin.x - s0.parts[ragdoll::kPartLCalf].origin.x;
            outShiftX[3] = s4.parts[ragdoll::kPartPelvis].origin.x - s0.parts[ragdoll::kPartPelvis].origin.x;
        };

        float shiftHeadShot[4] = {}, shiftRArmShot[4] = {}, shiftLLegShot[4] = {};
        measureHitboxShift(1, ragdoll::kPartHead, shiftHeadShot);
        measureHitboxShift(5, ragdoll::kPartRForearm, shiftRArmShot);
        measureHitboxShift(6, ragdoll::kPartLCalf, shiftLLegShot);

        const float headLeadOnHs = shiftHeadShot[0] - shiftHeadShot[3];
        const float headLeadOnArm = shiftRArmShot[0] - shiftRArmShot[3];
        const float headLeadOnLeg = shiftLLegShot[0] - shiftLLegShot[3];

        std::printf("  Delirium 67ms +X shift [Head, RForearm, LCalf, Pelvis]:\n");
        std::printf("    HEAD shot     -> [%.2f, %.2f, %.2f, %.2f] (headLead=%.2f)\n",
            shiftHeadShot[0], shiftHeadShot[1], shiftHeadShot[2], shiftHeadShot[3], headLeadOnHs);
        std::printf("    RIGHTARM shot -> [%.2f, %.2f, %.2f, %.2f] (headLead=%.2f)\n",
            shiftRArmShot[0], shiftRArmShot[1], shiftRArmShot[2], shiftRArmShot[3], headLeadOnArm);
        std::printf("    LEFTLEG shot  -> [%.2f, %.2f, %.2f, %.2f] (headLead=%.2f)\n",
            shiftLLegShot[0], shiftLLegShot[1], shiftLLegShot[2], shiftLLegShot[3], headLeadOnLeg);

        Check(shiftHeadShot[0] > 0.35f && headLeadOnHs > headLeadOnArm && headLeadOnHs > headLeadOnLeg &&
              shiftHeadShot[0] > shiftHeadShot[1] && shiftHeadShot[0] > shiftHeadShot[2],
              "HEAD shot snaps Head backward relative to body more than RIGHTARM or LEFTLEG shots");
        Check(shiftRArmShot[1] > shiftHeadShot[1] && shiftRArmShot[1] > shiftLLegShot[1],
              "RIGHTARM shot displaces RightForearm more than HEAD or LEFTLEG shots");
        Check(shiftLLegShot[2] > shiftHeadShot[2] && shiftLLegShot[2] > shiftRArmShot[2],
              "LEFTLEG shot displaces LeftCalf more than HEAD or RIGHTARM shots");
    }

    // 5c. Bullet backend weapon force ordering
    ragdoll::RagdollManager bMgr;
    bMgr.SetRequestedMode(ragdoll::PhysicsMode::Bullet);
    bMgr.SetWorldMesh(flatFloor);
    const int32_t bSkelId = bMgr.RegisterSkeleton(leet.meta);
    float bGlock = 0, bAk = 0, bAwp = 0, bM3 = 0, dummy = 0;
    runWeaponCase(bMgr, bSkelId, makeChestHit(ragdoll::kWpnGlock18, 22.0f, 1), bGlock, dummy, dummy, dummy);
    runWeaponCase(bMgr, bSkelId, makeChestHit(ragdoll::kWpnAk47, 36.0f, 1), bAk, dummy, dummy, dummy);
    runWeaponCase(bMgr, bSkelId, makeChestHit(ragdoll::kWpnAwp, 115.0f, 1), bAwp, dummy, dummy, dummy);
    runWeaponCase(bMgr, bSkelId, makeChestHit(ragdoll::kWpnM3, 144.0f, 8), bM3, dummy, dummy, dummy);
    std::printf("  Bullet CoM speed (t=33ms):   Glock=%.1f | AK47=%.1f | AWP=%.1f | M3(8p)=%.1f u/s\n",
        bGlock, bAk, bAwp, bM3);
    Check(bGlock < bAk && bAk < bAwp, "Bullet weapon knockback ordering: Glock18 < AK47 < AWP");
    Check(bM3 > bGlock * 2.0f, "Bullet 8-pellet M3 shotgun is >2x stronger than Glock18");
}

void TestExplosionPhysics(const ragdoll::MdlSliceResult& leet) {
    std::printf("\n[TEST 6] HE Grenade Multi-Variant & Outer-Radius Explosion Physics\n");

    ragdoll::BspCollisionMesh flatFloor;
    flatFloor.vertices = {-1024, -1024, 0,  1024, -1024, 0,  1024, 1024, 0,  -1024, 1024, 0};
    flatFloor.indices = {0, 1, 2,  0, 2, 3};

    const ragdoll::Vec3 origin{0.0f, 0.0f, 0.0f};
    const uint8_t ctrl[4] = {127, 127, 127, 127};
    const uint8_t blend[2] = {127, 127};
    std::vector<ragdoll::Mat3x4> nowBones;
    Check(ragdoll::MdlSlicer::EvaluatePose(
        leet.meta.sourceMdlBytes.data(), leet.meta.sourceMdlBytes.size(),
        origin, {0.0f, 0.0f, 0.0f}, -1, 0.0f, ctrl, blend, nowBones), "Neutral T-pose EvaluatePose succeeded for explosion test");

    auto isSnapshotFinite = [](const ragdoll::RagdollPoseSnapshot& snap) {
        if (!snap.valid) return false;
        for (int32_t p = 0; p < ragdoll::kRagdollPartCount; ++p) {
            const auto& pp = snap.parts[p];
            if (!std::isfinite(pp.origin.x) || !std::isfinite(pp.origin.y) || !std::isfinite(pp.origin.z) ||
                !std::isfinite(pp.studioAngles.x) || !std::isfinite(pp.studioAngles.y) || !std::isfinite(pp.studioAngles.z)) {
                return false;
            }
        }
        return true;
    };

    struct BlastMetrics {
        bool allFinite = true;
        float earlyComSpeed = 0.0f;
        float horizTravel = 0.0f;
        float initPelvisZ = 0.0f;
        float maxPelvisZ = 0.0f;
        float endPelvisZ = 0.0f;
    };

    auto runBlast = [&](ragdoll::RagdollManager& mgr, int32_t skelId, const ragdoll::Vec3& blastPos,
                        float damage, const ragdoll::Vec3& shotDir) {
        BlastMetrics m{};
        mgr.ClearAllRagdolls();

        ragdoll::RagdollHitInfo hit{};
        hit.hitPos = blastPos;
        hit.shotDir = shotDir;
        hit.hitgroup = 2;
        hit.weaponId = ragdoll::kWpnHeGrenade;
        hit.damage = damage;
        hit.isExplosion = true;
        hit.impulseScale = 1.0f;
        hit.euphoriaStaggerSec = 1.4f;

        const int32_t h = mgr.SpawnRagdoll(skelId, nowBones, nowBones, 1.0f / 60.0f, hit);
        Check(h > 0, "SpawnRagdoll succeeded in explosion test");
        if (h <= 0) {
            m.allFinite = false;
            return m;
        }

        ragdoll::RagdollPoseSnapshot s0{}, sEnd{};
        if (!mgr.GetRagdollPose(h, s0) || !isSnapshotFinite(s0)) {
            m.allFinite = false;
            return m;
        }
        m.initPelvisZ = s0.parts[0].origin.z;
        m.maxPelvisZ = m.initPelvisZ;
        sEnd = s0;

        for (int step = 1; step <= 120; ++step) {
            mgr.Step(1.0f / 60.0f);
            ragdoll::RagdollPoseSnapshot cur{};
            if (!mgr.GetRagdollPose(h, cur) || !isSnapshotFinite(cur)) {
                m.allFinite = false;
                break;
            }
            m.maxPelvisZ = std::max(m.maxPelvisZ, cur.parts[0].origin.z);
            if (step == 2) {
                ragdoll::RagdollDebugInfo dbg{};
                if (mgr.GetRagdollDebugInfo(h, dbg, false) && dbg.valid) {
                    m.earlyComSpeed = ragdoll::Length(dbg.comVel);
                }
            }
            if (step == 120) {
                sEnd = cur;
            }
        }
        m.endPelvisZ = sEnd.parts[0].origin.z;
        m.horizTravel = ragdoll::Length(ragdoll::Vec3{
            sEnd.parts[0].origin.x - s0.parts[0].origin.x,
            sEnd.parts[0].origin.y - s0.parts[0].origin.y,
            0.0f
        });
        return m;
    };

    // 6a. Delirium mode (sv_ragdoll_mode 2): 6 close-range + 6 outer-radius HE blasts (covers all 3 variants x2!)
    ragdoll::DeliriumConfig cfg;
    cfg.libraryPath = GetTestDeliriumLibPath();
    ragdoll::RagdollManager dMgr;
    const bool hasDelirium = dMgr.InitDelirium(cfg);
    Check(hasDelirium, "Delirium initialized for explosion tests");
    if (hasDelirium) {
        dMgr.SetRequestedMode(ragdoll::PhysicsMode::Delirium);
        dMgr.SetWorldMesh(flatFloor);
        const int32_t dSkelId = dMgr.RegisterSkeleton(leet.meta);

        float sumCloseTravel = 0.0f, sumCloseSpeed = 0.0f;
        bool allCloseFinite = true, allCloseMoved = true, allCloseBounded = true, allCloseDropped = true;
        for (int i = 0; i < 6; ++i) {
            const bool underFeet = (i == 5);
            const ragdoll::Vec3 blastPos = underFeet
                ? ragdoll::Vec3{0.0f, 0.0f, 2.0f}
                : ragdoll::Vec3{-45.0f, 10.0f * static_cast<float>(i), 4.0f};
            const float dmg = underFeet ? 98.0f : 95.0f;
            const BlastMetrics m = runBlast(dMgr, dSkelId, blastPos, dmg, {1.0f, 0.0f, 0.0f});
            std::printf("  Delirium CLOSE HE #%d (var=%d%s): finite=%d spd=%.1f u/s travel=%.1f u Z=%.1f->max=%.1f->end=%.1f\n",
                i + 1, (i + 1) % 3, underFeet ? " under-feet" : "",
                m.allFinite ? 1 : 0, m.earlyComSpeed, m.horizTravel, m.initPelvisZ, m.maxPelvisZ, m.endPelvisZ);
            allCloseFinite &= m.allFinite;
            allCloseMoved &= (m.horizTravel > 50.0f);
            allCloseBounded &= (m.maxPelvisZ < m.initPelvisZ + 95.0f);
            allCloseDropped &= (m.endPelvisZ < m.initPelvisZ - 14.0f);
            sumCloseTravel += m.horizTravel;
            sumCloseSpeed += m.earlyComSpeed;
        }
        Check(allCloseFinite, "Delirium 6 close-range HE blasts produced 100% finite poses across all 3 variants");
        Check(allCloseMoved, "Delirium 6 close-range HE blasts launched ragdoll >50u horizontally");
        Check(allCloseBounded, "Delirium 6 close-range HE blasts stayed bounded (maxPelvisZ < initZ + 95)");
        Check(allCloseDropped, "Delirium 6 close-range HE blasts all collapsed onto floor (endZ < initZ - 14)");

        float sumFarTravel = 0.0f, sumFarSpeed = 0.0f;
        bool allFarFinite = true, allFarMoved = true, allFarDropped = true;
        for (int i = 0; i < 6; ++i) {
            const ragdoll::Vec3 blastPos{-290.0f, 8.0f * static_cast<float>(i), 4.0f};
            const BlastMetrics m = runBlast(dMgr, dSkelId, blastPos, 16.0f, {1.0f, 0.0f, 0.0f});
            std::printf("  Delirium OUTER HE #%d (var=%d, 290u): finite=%d spd=%.1f u/s travel=%.1f u Z=%.1f->max=%.1f->end=%.1f\n",
                i + 1, (i + 7) % 3, m.allFinite ? 1 : 0, m.earlyComSpeed, m.horizTravel, m.initPelvisZ, m.maxPelvisZ, m.endPelvisZ);
            allFarFinite &= m.allFinite;
            allFarMoved &= (m.horizTravel > 15.0f);
            allFarDropped &= (m.endPelvisZ < m.initPelvisZ - 14.0f);
            sumFarTravel += m.horizTravel;
            sumFarSpeed += m.earlyComSpeed;
        }
        Check(allFarFinite, "Delirium 6 outer-radius (290u) HE blasts produced 100% finite poses across all 3 variants");
        Check(allFarMoved, "Delirium 6 outer-radius (290u) HE blasts displaced ragdoll >15u away");
        Check(allFarDropped, "Delirium 6 outer-radius (290u) HE blasts all collapsed onto floor (0 upright frozen statues)");

        const float avgCloseTravel = sumCloseTravel / 6.0f;
        const float avgFarTravel = sumFarTravel / 6.0f;
        const float avgCloseSpeed = sumCloseSpeed / 6.0f;
        const float avgFarSpeed = sumFarSpeed / 6.0f;
        std::printf("  Delirium HE summary: closeAvg=(spd=%.1f u/s, travel=%.1f u) vs outerAvg=(spd=%.1f u/s, travel=%.1f u)\n",
            avgCloseSpeed, avgCloseTravel, avgFarSpeed, avgFarTravel);
        Check(avgCloseSpeed > avgFarSpeed * 1.7f && avgCloseTravel > avgFarTravel * 1.7f,
              "Delirium close-range HE blasts are >1.7x stronger in speed & travel than outer-radius HE blasts");
    }

    // 6b. Bullet mode (sv_ragdoll_mode 1): close, under-feet, and outer-radius HE blasts
    ragdoll::RagdollManager bMgr;
    bMgr.SetRequestedMode(ragdoll::PhysicsMode::Bullet);
    bMgr.SetWorldMesh(flatFloor);
    const int32_t bSkelId = bMgr.RegisterSkeleton(leet.meta);

    const BlastMetrics bClose = runBlast(bMgr, bSkelId, {-45.0f, 0.0f, 4.0f}, 95.0f, {1.0f, 0.0f, 0.0f});
    const BlastMetrics bFeet  = runBlast(bMgr, bSkelId, {0.0f, 0.0f, 2.0f}, 98.0f, {1.0f, 0.0f, 0.0f});
    const BlastMetrics bFar   = runBlast(bMgr, bSkelId, {-290.0f, 0.0f, 4.0f}, 16.0f, {1.0f, 0.0f, 0.0f});
    std::printf("  Bullet HE: close=(travel=%.1f maxZ=%.1f endZ=%.1f) feet=(travel=%.1f maxZ=%.1f endZ=%.1f) outer=(travel=%.1f endZ=%.1f)\n",
        bClose.horizTravel, bClose.maxPelvisZ, bClose.endPelvisZ,
        bFeet.horizTravel, bFeet.maxPelvisZ, bFeet.endPelvisZ,
        bFar.horizTravel, bFar.endPelvisZ);

    Check(bClose.allFinite && bFeet.allFinite && bFar.allFinite, "Bullet HE blasts produced 100% finite poses");
    Check(bClose.maxPelvisZ < bClose.initPelvisZ + 95.0f && bFeet.maxPelvisZ < bFeet.initPelvisZ + 95.0f,
          "Bullet close & under-feet HE blasts stayed bounded (maxPelvisZ < initZ + 95)");
    Check(bClose.horizTravel > 40.0f && bFeet.horizTravel > 40.0f && bFar.horizTravel > 12.0f,
          "Bullet close, under-feet, and outer-radius HE blasts displaced ragdolls horizontally");
    Check(bClose.endPelvisZ < bClose.initPelvisZ - 14.0f &&
          bFeet.endPelvisZ < bFeet.initPelvisZ - 14.0f &&
          bFar.endPelvisZ < bFar.initPelvisZ - 14.0f,
          "Bullet close, under-feet, and outer-radius HE blasts all collapsed onto floor");
}

void TestBeamVisualAlignmentAndGroundAgony(const ragdoll::MdlSliceResult& leet) {
    std::printf("\n[Test 7] Visual Model vs Physical Beams Alignment & Non-Headshot Ground Agony...\n");

    ragdoll::BspCollisionMesh flatFloor;
    flatFloor.vertices = {-1024, -1024, 0,  1024, -1024, 0,  1024, 1024, 0,  -1024, 1024, 0};
    flatFloor.indices = {0, 1, 2,  0, 2, 3};

    ragdoll::DeliriumConfig cfg;
    cfg.libraryPath = GetTestDeliriumLibPath();
    ragdoll::RagdollManager mgr;
    const bool hasDelirium = mgr.InitDelirium(cfg);
    Check(hasDelirium, "Delirium initialized for beam alignment & ground agony tests");
    if (!hasDelirium) return;

    mgr.SetRequestedMode(ragdoll::PhysicsMode::Delirium);
    mgr.SetWorldMesh(flatFloor);
    const int32_t skelId = mgr.RegisterSkeleton(leet.meta);
    Check(skelId >= 0, "Registered skeleton for Test 7");
    if (skelId < 0) return;

    const uint8_t ctrl[4] = {127, 127, 127, 127};
    const uint8_t blend[2] = {127, 127};

    // 7a. Visual submodels vs live input pose (t=0) & physical Euphoria beams (t=0..3s) across 4 yaw angles
    static constexpr float kYaws[4] = {0.0f, 90.0f, 180.0f, -45.0f};
    float worstTick0Err = 0.0f;
    float worstBeamLinkDist = 0.0f;
    int32_t worstBeamPart = -1;

    for (float yaw : kYaws) {
        std::vector<ragdoll::Mat3x4> liveBones;
        const ragdoll::Vec3 spawnPos{0.0f, 0.0f, 36.0f};
        Check(ragdoll::MdlSlicer::EvaluatePose(
            leet.meta.sourceMdlBytes.data(), leet.meta.sourceMdlBytes.size(),
            spawnPos, {0.0f, yaw, 0.0f}, 1, 0.0f, ctrl, blend, liveBones),
            "EvaluatePose succeeded for yaw alignment test");

        mgr.ClearAllRagdolls();
        ragdoll::RagdollHitInfo hit{};
        hit.hitPos = liveBones[leet.meta.parts[ragdoll::kPartTorso].anchorBone].Translation();
        hit.shotDir = {1.0f, 0.0f, 0.0f};
        hit.hitgroup = 2;
        hit.weaponId = ragdoll::kWpnAk47;
        hit.damage = 45.0f;
        hit.impulseScale = 1.0f;
        hit.euphoriaStaggerSec = 1.2f;

        const int32_t h = mgr.SpawnRagdoll(skelId, liveBones, liveBones, 1.0f / 60.0f, hit);
        Check(h > 0, "SpawnRagdoll succeeded in yaw alignment test");
        if (h <= 0) continue;

        ragdoll::RagdollPoseSnapshot s0{};
        Check(mgr.GetRagdollPose(h, s0) && s0.valid, "Tick-0 pose valid in yaw alignment test");
        for (int32_t p = 0; p < ragdoll::kRagdollPartCount; ++p) {
            const auto& spec = leet.meta.parts[p];
            const ragdoll::Vec3 expectedOrigin = ragdoll::ConcatTransforms(
                liveBones[spec.anchorBone], spec.anchorToPartLocal).Translation();
            const float err = ragdoll::Length(s0.parts[p].origin - expectedOrigin);
            worstTick0Err = std::max(worstTick0Err, err);
        }

        for (int step = 1; step <= 180; ++step) {
            mgr.Step(1.0f / 60.0f);
            if (step == 1 || step == 30 || step == 90 || step == 180) {
                ragdoll::RagdollDebugInfo dbg{};
                if (mgr.GetRagdollDebugInfo(h, dbg, true) && dbg.valid) {
                    int32_t subIdx = 0;
                    for (const auto& ln : dbg.lines) {
                        if (ln.kind == ragdoll::DebugLineKind::SubmodelLink) {
                            const float d = ragdoll::Length(ln.end - ln.start);
                            if (d > worstBeamLinkDist) {
                                worstBeamLinkDist = d;
                                worstBeamPart = subIdx;
                            }
                            subIdx++;
                        }
                    }
                }
            }
        }
    }

    std::printf("  7a Alignment across 4 yaws (0,90,180,-45): worst tick-0 visual err=%.2f u | worst visual-to-beam link=%.2f u (part %d)\n",
        worstTick0Err, worstBeamLinkDist, worstBeamPart);
    Check(worstTick0Err < 5.0f, "Visual submodels match live input player pose across all 4 yaw angles (< 5.0 u, 0 deg root offset)");
    Check(worstBeamLinkDist < 14.0f, "Visual submodels stay locked to physical Euphoria beams during & after fall (< 14.0 u)");

    // 7b. Non-headshot ground agony vs headshot instant collapse contrast
    std::vector<ragdoll::Mat3x4> standBones;
    const ragdoll::Vec3 standPos{0.0f, 0.0f, 0.0f};
    Check(ragdoll::MdlSlicer::EvaluatePose(
        leet.meta.sourceMdlBytes.data(), leet.meta.sourceMdlBytes.size(),
        standPos, {0.0f, 0.0f, 0.0f}, -1, 0.0f, ctrl, blend, standBones),
        "Neutral standing pose evaluated for agony contrast test");

    struct AgonyStats {
        bool sawAgony = false;
        bool relaxedAt60 = false;
        bool relaxedAtEnd = false;
        float agonyMotion = 0.0f;
        float initZ = 0.0f;
        float endZ = 0.0f;
    };

    auto runAgonyCase = [&](int32_t hitgroup, bool isHeadshot) {
        AgonyStats st{};
        mgr.ClearAllRagdolls();

        const int32_t targetPart = (hitgroup == 1)
            ? ragdoll::kPartHead
            : ((hitgroup == 3) ? ragdoll::kPartPelvis : ragdoll::kPartTorso);
        ragdoll::RagdollHitInfo hit{};
        hit.hitPos = standBones[leet.meta.parts[targetPart].anchorBone].Translation();
        hit.shotDir = {1.0f, 0.0f, 0.0f};
        hit.hitgroup = hitgroup;
        hit.weaponId = ragdoll::kWpnAk47;
        hit.damage = isHeadshot ? 110.0f : 42.0f;
        hit.isHeadshot = isHeadshot;
        hit.impulseScale = 1.0f;
        hit.euphoriaStaggerSec = 1.6f;

        const int32_t h = mgr.SpawnRagdoll(skelId, standBones, standBones, 1.0f / 60.0f, hit);
        Check(h > 0, "SpawnRagdoll succeeded in agony contrast test");
        if (h <= 0) return st;

        ragdoll::RagdollPoseSnapshot prev{}, cur{};
        mgr.GetRagdollPose(h, prev);
        st.initZ = prev.parts[0].origin.z;

        static constexpr int32_t kTrackedLimbs[5] = {
            ragdoll::kPartHead,
            ragdoll::kPartLForearm,
            ragdoll::kPartRForearm,
            ragdoll::kPartLCalf,
            ragdoll::kPartRCalf
        };

        for (int step = 1; step <= 230; ++step) {
            mgr.Step(1.0f / 60.0f);
            if (!mgr.GetRagdollPose(h, cur) || !cur.valid) continue;

            if (step >= 80 && step <= 175) {
                for (int32_t p : kTrackedLimbs) {
                    const ragdoll::Vec3 relCur = cur.parts[p].origin - cur.parts[ragdoll::kPartPelvis].origin;
                    const ragdoll::Vec3 relPrev = prev.parts[p].origin - prev.parts[ragdoll::kPartPelvis].origin;
                    st.agonyMotion += ragdoll::Length(relCur - relPrev);
                }
            }

            if (step % 5 == 0 || step == 60 || step == 230) {
                ragdoll::RagdollDebugInfo dbg{};
                if (mgr.GetRagdollDebugInfo(h, dbg, false) && dbg.valid) {
                    if (dbg.isAgony) st.sawAgony = true;
                    if (step == 60) st.relaxedAt60 = dbg.isRelaxed;
                    if (step == 230) st.relaxedAtEnd = dbg.isRelaxed;
                }
            }
            prev = cur;
        }
        st.endZ = cur.parts[0].origin.z;
        return st;
    };

    const AgonyStats hsStats = runAgonyCase(1, true);
    const AgonyStats gutStats = runAgonyCase(3, false);
    const AgonyStats chestStats = runAgonyCase(2, false);

    std::printf("  7b Agony (t=1.33..2.92s limb motion): HEAD=%.1f (agony=%d rel@1s=%d relEnd=%d endZ=%.1f) | STOMACH=%.1f (agony=%d relEnd=%d endZ=%.1f) | CHEST=%.1f (agony=%d relEnd=%d endZ=%.1f)\n",
        hsStats.agonyMotion, hsStats.sawAgony ? 1 : 0, hsStats.relaxedAt60 ? 1 : 0, hsStats.relaxedAtEnd ? 1 : 0, hsStats.endZ,
        gutStats.agonyMotion, gutStats.sawAgony ? 1 : 0, gutStats.relaxedAtEnd ? 1 : 0, gutStats.endZ,
        chestStats.agonyMotion, chestStats.sawAgony ? 1 : 0, chestStats.relaxedAtEnd ? 1 : 0, chestStats.endZ);

    Check(!hsStats.sawAgony && hsStats.relaxedAt60, "Headshot NEVER enters ground agony and relaxes immediately");
    Check(gutStats.sawAgony && chestStats.sawAgony, "Stomach and Chest kills both enter active ground agony");
    Check(gutStats.agonyMotion > std::max(40.0f, hsStats.agonyMotion * 3.0f) &&
          chestStats.agonyMotion > std::max(40.0f, hsStats.agonyMotion * 3.0f),
          "Stomach and Chest kills produce >3.0x more ground writhing limb motion than Headshots");
    Check(gutStats.relaxedAtEnd && chestStats.relaxedAtEnd &&
          gutStats.endZ < gutStats.initZ - 14.0f && chestStats.endZ < chestStats.initZ - 14.0f,
          "Stomach and Chest kills cleanly finish relaxed and lying on the floor by t=3.83s");
}

void TestMultiMeshChromeAndMassSpawn(
    const ragdoll::MdlSliceResult& leet,
    const ragdoll::BspCollisionMesh& worldMesh,
    const ragdoll::Vec3& spawnOrigin) {
    std::printf("\n[Test 8] Multi-Mesh Chrome Renderer Simulation & 32-Corpse Mass Burst...\n");

    constexpr int32_t kStudioNfChrome = 0x0002;
    const std::vector<std::string> skinNames = {
        "leet", "gign", "vip", "gsg9", "guerilla", "arctic", "sas", "terror", "urban", "spetsnaz", "militia"
    };

    std::vector<ragdoll::MdlSliceResult> slicedSkins;
    int skinsTested = 0;
    int multiMeshSubmodels = 0;
    int chromeMeshesVerified = 0;
    bool leetHeadChromeOk = false;
    bool gsg9HeadChromeOk = false;
    bool sasHeadChromeOk = false;
    bool vipMultiMeshOk = false;

    auto verifyMdlAsGoldSrcRenderer = [&](const std::string& label, const std::string& skinName, const ragdoll::MdlSliceResult& res) {
        Check(res.ok, "SliceFromFile succeeded in Test 8");
        if (!res.ok) return;
        std::string valErr;
        const bool valid = ragdoll::MdlSlicer::ValidateGeneratedMdl(
            res.outputMdlBytes.data(), res.outputMdlBytes.size(), &valErr);
        if (!valid) {
            std::fprintf(stderr, "  [FAIL] ValidateGeneratedMdl(%s): %s\n", label.c_str(), valErr.c_str());
        }
        Check(valid, "ValidateGeneratedMdl passed for sliced player MDL");
        if (!valid) return;

        const uint8_t* bytes = res.outputMdlBytes.data();
        const auto* hdr = reinterpret_cast<const ragdoll::StudioHdr*>(bytes);
        const auto* texs = reinterpret_cast<const ragdoll::StudioTexture*>(bytes + hdr->textureindex);
        const auto* skinRefTable = reinterpret_cast<const int16_t*>(bytes + hdr->skinindex);
        const auto* bp = reinterpret_cast<const ragdoll::StudioBodyPart*>(bytes + hdr->bodypartindex);
        const auto* models = reinterpret_cast<const ragdoll::StudioModel*>(bytes + bp->modelindex);

        for (int32_t subIdx = 0; subIdx < bp->nummodels; ++subIdx) {
            const auto& m = models[subIdx];
            const auto* meshes = reinterpret_cast<const ragdoll::StudioMesh*>(bytes + m.meshindex);
            const uint8_t* normBonesBase = bytes + m.norminfoindex;
            const auto* normsBase = reinterpret_cast<const ragdoll::Vec3*>(bytes + m.normindex);

            if (m.nummesh >= 2) {
                multiMeshSubmodels++;
                if (skinName == "vip") vipMultiMeshOk = true;
            }

            // Simulate exact hw.dll!R_GLStudioDrawPoints (r_studio.cpp:5633-5786) & sw.dll (r_studio.cpp:3803-3812)
            // sequential pointer walk across pmesh[0..nummesh-1]
            std::vector<int32_t> litFlags(static_cast<size_t>(m.numnorms), -1);
            const uint8_t* pnormbone = normBonesBase;
            const ragdoll::Vec3* pstudionorms = normsBase;
            int32_t lvIndex = 0;

            bool submodelChromeMesh1 = false;
            for (int32_t j = 0; j < m.nummesh; ++j) {
                const int32_t texIdx = skinRefTable[meshes[j].skinref];
                Check(texIdx >= 0 && texIdx < hdr->numtextures, "skinref maps to valid texture index");
                const int32_t flags = (texIdx >= 0 && texIdx < hdr->numtextures) ? texs[texIdx].flags : 0;
                const bool isChrome = (flags & kStudioNfChrome) != 0;
                if (isChrome) {
                    chromeMeshesVerified++;
                    if (subIdx == ragdoll::kPartHead && j >= 1) {
                        submodelChromeMesh1 = true;
                    }
                }

                for (int32_t k = 0; k < meshes[j].numnorms; ++k) {
                    Check(lvIndex < m.numnorms && lvIndex < ragdoll::kMaxStudioVerts,
                          "R_GLStudioDrawPoints normal cursor never exceeds submodel->numnorms");
                    Check(pnormbone < normBonesBase + m.numnorms,
                          "R_GLStudioDrawPoints pnormbone never reads past norminfo into vertindex");
                    if (pnormbone < normBonesBase + m.numnorms) {
                        const uint8_t bone = *pnormbone;
                        Check(bone == 0 && bone < ragdoll::kMaxStudioBones,
                              "R_StudioChrome/R_StudioLighting bone index is always 0 (< 128, never corrupts r_chromeright[128]/pstudiohdr)");
                    }
                    if (lvIndex < m.numnorms) {
                        litFlags[static_cast<size_t>(lvIndex)] = flags;
                    }
                    ++pnormbone;
                    ++pstudionorms;
                    ++lvIndex;
                }
            }

            Check(lvIndex == m.numnorms &&
                  pnormbone == normBonesBase + m.numnorms &&
                  pstudionorms == normsBase + m.numnorms,
                  "R_GLStudioDrawPoints normal pointers advance by exact submodel->numnorms");

            // Verify every tricmd in every mesh indexes a normal computed with that mesh's exact texture flags
            for (int32_t j = 0; j < m.nummesh; ++j) {
                const int32_t texIdx = skinRefTable[meshes[j].skinref];
                const int32_t expectedFlags = (texIdx >= 0 && texIdx < hdr->numtextures) ? texs[texIdx].flags : 0;
                const auto* ptricmds = reinterpret_cast<const int16_t*>(bytes + meshes[j].triindex);
                while (int16_t cmd = *ptricmds++) {
                    const int32_t count = (cmd < 0) ? -cmd : cmd;
                    for (int32_t k = 0; k < count; ++k, ptricmds += 4) {
                        const int16_t ni = ptricmds[1];
                        Check(ni >= 0 && ni < m.numnorms && litFlags[static_cast<size_t>(ni)] == expectedFlags,
                              "Mesh tricmd normal index matches its own mesh texture/chrome flags");
                    }
                }
            }

            if (submodelChromeMesh1) {
                if (skinName == "leet") leetHeadChromeOk = true;
                else if (skinName == "gsg9") gsg9HeadChromeOk = true;
                else if (skinName == "sas") sasHeadChromeOk = true;
            }
        }
    };

    for (const auto& skin : skinNames) {
        for (const char* baseDir : {"Z:/steam/steamapps/common/Half-Life/cstrike/models/player",
                                    "Z:/steam/steamapps/common/Half-Life/cstrike_hd/models/player"}) {
            const std::string p = std::string(baseDir) + "/" + skin + "/" + skin + ".mdl";
            if (!std::filesystem::exists(p)) continue;
            auto res = ragdoll::MdlSlicer::SliceFromFile(p, skin);
            verifyMdlAsGoldSrcRenderer(p, skin, res);
            skinsTested++;
            if (std::string(baseDir).find("cstrike_hd") == std::string::npos && res.ok) {
                slicedSkins.push_back(std::move(res));
            }
        }
    }

    if (slicedSkins.empty()) {
        // Fallback for CI runners without Steam Half-Life installed: still verify leetRes passed in
        verifyMdlAsGoldSrcRenderer("leet_fallback", "leet", leet);
    }

    std::printf("  8a Renderer simulation: skinsTested=%d multiMeshSubmodels=%d chromeMeshes=%d (leet=%d gsg9=%d sas=%d vip=%d)\n",
        skinsTested, multiMeshSubmodels, chromeMeshesVerified,
        leetHeadChromeOk ? 1 : 0, gsg9HeadChromeOk ? 1 : 0, sasHeadChromeOk ? 1 : 0, vipMultiMeshOk ? 1 : 0);

    if (skinsTested > 0) {
        Check(multiMeshSubmodels >= 4, "Verified >= 4 multi-mesh submodels across CS 1.6 player models");
        Check(leetHeadChromeOk && gsg9HeadChromeOk && sasHeadChromeOk,
              "Verified STUDIO_NF_CHROME head Mesh 1 on leet, gsg9, and sas with 0 OOB pnormbone reads");
        Check(vipMultiMeshOk, "Verified multi-mesh vip torso/head normal partitioning");
    }

    // 8b. Simultaneous 32-corpse mass-death burst in both Delirium & Bullet (maxActive=8 and maxActive=20)
    const uint8_t ctrl[4] = {127, 127, 127, 127};
    const uint8_t blend[2] = {127, 127};

    auto runMassBurst = [&](ragdoll::PhysicsMode mode, int32_t maxActive) {
        ragdoll::RagdollManager mgr;
        if (mode == ragdoll::PhysicsMode::Delirium) {
            ragdoll::DeliriumConfig cfg;
            cfg.libraryPath = GetTestDeliriumLibPath();
            if (!mgr.InitDelirium(cfg)) {
                Check(false, "Delirium initialized for 32-corpse mass burst");
                return;
            }
        }
        mgr.SetRequestedMode(mode);
        mgr.SetMaxActiveRagdolls(maxActive);
        mgr.SetWorldMesh(worldMesh);

        std::vector<const ragdoll::SlicedModelMeta*> metas;
        if (!slicedSkins.empty()) {
            for (const auto& s : slicedSkins) metas.push_back(&s.meta);
        } else {
            metas.push_back(&leet.meta);
        }

        std::vector<int32_t> skelIds;
        for (const auto* m : metas) {
            skelIds.push_back(mgr.RegisterSkeleton(*m));
        }

        std::vector<int32_t> liveHandles;
        int32_t evictedCount = 0;
        for (int i = 0; i < 32; ++i) {
            const size_t sIdx = static_cast<size_t>(i) % metas.size();
            const ragdoll::Vec3 pos{
                spawnOrigin.x + static_cast<float>((i % 8) - 4) * 42.0f,
                spawnOrigin.y + static_cast<float>((i / 8) - 2) * 42.0f,
                spawnOrigin.z
            };
            std::vector<ragdoll::Mat3x4> bones;
            Check(ragdoll::MdlSlicer::EvaluatePose(
                metas[sIdx]->sourceMdlBytes.data(), metas[sIdx]->sourceMdlBytes.size(),
                pos, {0.0f, static_cast<float>(i * 37 % 360), 0.0f}, -1, 0.0f, ctrl, blend, bones),
                "EvaluatePose succeeded in 32-corpse burst");

            ragdoll::RagdollHitInfo hit{};
            hit.hitPos = pos + ragdoll::Vec3{0.0f, 0.0f, 18.0f};
            hit.shotDir = {1.0f, 0.0f, 0.0f};
            hit.hitgroup = (i % 4 == 0) ? 1 : 2;
            hit.weaponId = (i % 5 == 0) ? ragdoll::kWpnHeGrenade : ragdoll::kWpnAk47;
            hit.isExplosion = (i % 5 == 0);
            hit.isHeadshot = (hit.hitgroup == 1);
            hit.damage = hit.isExplosion ? 85.0f : 45.0f;
            hit.impulseScale = 1.0f;
            hit.euphoriaStaggerSec = 1.4f;

            int32_t evicted = -1;
            const int32_t h = mgr.SpawnRagdoll(skelIds[sIdx], bones, bones, 1.0f / 60.0f, hit, &evicted);
            Check(h > 0, "SpawnRagdoll succeeded in 32-corpse burst");
            if (evicted > 0) {
                evictedCount++;
                liveHandles.erase(std::remove(liveHandles.begin(), liveHandles.end(), evicted), liveHandles.end());
            }
            if (h > 0) liveHandles.push_back(h);
        }

        Check(evictedCount == 32 - maxActive, "Exact expected eviction count in 32-corpse burst");
        Check(static_cast<int32_t>(liveHandles.size()) == maxActive, "Live ragdoll count matches maxActive after burst");

        bool allFinite = true;
        for (int step = 0; step < 120; ++step) {
            mgr.Step(1.0f / 60.0f);
            if (step == 0 || step == 30 || step == 119) {
                for (int32_t h : liveHandles) {
                    ragdoll::RagdollPoseSnapshot snap{};
                    if (!mgr.GetRagdollPose(h, snap) || !snap.valid) {
                        allFinite = false;
                        break;
                    }
                    for (int32_t p = 0; p < ragdoll::kRagdollPartCount; ++p) {
                        const auto& pp = snap.parts[p];
                        if (!std::isfinite(pp.origin.x) || !std::isfinite(pp.origin.y) || !std::isfinite(pp.origin.z) ||
                            !std::isfinite(pp.studioAngles.x) || !std::isfinite(pp.studioAngles.y) || !std::isfinite(pp.studioAngles.z)) {
                            allFinite = false;
                            break;
                        }
                    }
                }
            }
        }
        std::printf("  8b Mass burst (mode=%d, maxActive=%d): spawned=32 evicted=%d live=%zu allFinite=%d\n",
            static_cast<int>(mode), maxActive, evictedCount, liveHandles.size(), allFinite ? 1 : 0);
        Check(allFinite, "All surviving ragdolls stayed 100% finite through 2.0s after 32-corpse simultaneous burst");
    };

    runMassBurst(ragdoll::PhysicsMode::Bullet, 8);
    runMassBurst(ragdoll::PhysicsMode::Bullet, 20);
    runMassBurst(ragdoll::PhysicsMode::Delirium, 8);
    runMassBurst(ragdoll::PhysicsMode::Delirium, 20);
}

} // namespace

int main() {
    TestStudioAngleMath();

    ragdoll::MdlSliceResult leetRes;
    if (TestRealMdlSlicing(leetRes)) {
        ragdoll::Vec3 spawnOrigin{};
        auto worldMesh = MakeTestWorldMesh(spawnOrigin);
        TestBulletBackend(leetRes, worldMesh, spawnOrigin);
        TestOpenDeliriumBackend(leetRes, worldMesh, spawnOrigin);
        TestHitboxAndWeaponReactions(leetRes);
        TestExplosionPhysics(leetRes);
        TestBeamVisualAlignmentAndGroundAgony(leetRes);
        TestMultiMeshChromeAndMassSpawn(leetRes, worldMesh, spawnOrigin);
    }

    if (g_failures == 0) {
        std::printf("\nALL TESTS PASSED!\n");
        return 0;
    }
    std::fprintf(stderr, "\nTESTS FAILED: %d failure(s)\n", g_failures);
    return 1;
}
