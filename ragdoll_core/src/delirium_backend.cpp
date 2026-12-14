#include "ragdoll_core/physics_backend.h"
#include "ragdoll_core/math_utils.h"
#include "ragdoll_core/weapon_ballistics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#endif

namespace ragdoll {

namespace {

// Opaque C handles matching delirium_physics.h (0.9.3 + Open-Delirium++ hybrid)
struct NmWorld;
struct NmBuild;
struct NmAgent;
struct NmRig;

struct DeliriumDynApi {
    void* handle = nullptr;

    int32_t (*nm_version)() = nullptr;
    int32_t (*nm_last_error)(char*, int32_t) = nullptr;

    // Open-Delirium++ hybrid standalone entrypoints (zero GTAIV.exe required!)
    int32_t (*nm_unlock_own)(const char*) = nullptr;
    int32_t (*nm_own_character)(char*, int32_t) = nullptr;
    int32_t (*nm_numbers_are_provisional)() = nullptr;
    int32_t (*nm_agent_hazard_awareness)(NmAgent*, int32_t, int32_t) = nullptr;

    // Legacy upstream entrypoints (fallback if non-hybrid DLL is loaded)
    int32_t (*nm_unlock)(const char*) = nullptr;
    int32_t (*nm_init)(const char*) = nullptr;
    int32_t (*nm_load_task_params)(const char*) = nullptr;
    NmBuild* (*nm_build_load)(const char*) = nullptr;

    // Character JSON & builds
    int32_t (*nm_init_character)(const char*) = nullptr;
    NmBuild* (*nm_build_from_character)(const char*) = nullptr;
    void (*nm_build_destroy)(NmBuild*) = nullptr;
    NmBuild* (*nm_build_fit)(const NmBuild*, const float*) = nullptr;
    int32_t (*nm_build_part_frame)(const NmBuild*, int32_t, float*, float*) = nullptr;
    int32_t (*nm_build_part_count)(const NmBuild*) = nullptr;
    int32_t (*nm_build_part_info)(const NmBuild*, int32_t, float*, float*, float*, int32_t*) = nullptr;

    // World
    NmWorld* (*nm_world_create)() = nullptr;
    void (*nm_world_destroy)(NmWorld*) = nullptr;
    int32_t (*nm_world_add_mesh)(NmWorld*, const float*, int32_t, const uint32_t*, int32_t, const uint8_t*) = nullptr;
    int32_t (*nm_world_set_boxes)(NmWorld*, const float*, int32_t) = nullptr;
    int32_t (*nm_world_set_box_kinds)(NmWorld*, const int32_t*, int32_t) = nullptr;
    int32_t (*nm_world_step_agents)(const NmWorld*, NmAgent* const*, int32_t, float, int32_t) = nullptr;
    int32_t (*nm_world_triangle_count)(const NmWorld*) = nullptr;

    // Agents & actions
    NmAgent* (*nm_agent_create)(const NmBuild*, const float*, float, float) = nullptr;
    void (*nm_agent_destroy)(NmAgent*) = nullptr;
    int32_t (*nm_agent_set_part_state)(NmAgent*, int32_t, const float*, const float*, const float*, const float*) = nullptr;
    int32_t (*nm_agent_get_part_transform)(const NmAgent*, int32_t, float*, float*) = nullptr;
    int32_t (*nm_agent_is_resting)(const NmAgent*, const NmWorld*) = nullptr;
    int32_t (*nm_agent_is_awake)(const NmAgent*) = nullptr;
    int32_t (*nm_agent_set_dead)(NmAgent*, int32_t) = nullptr;
    int32_t (*nm_agent_task_stop)(NmAgent*) = nullptr;
    int32_t (*nm_agent_task_balance)(NmAgent*, const NmWorld*, const char*, const float*) = nullptr;
    int32_t (*nm_agent_task_relax)(NmAgent*, float, float) = nullptr;
    int32_t (*nm_agent_task_explosion)(NmAgent*, const NmWorld*, const float*, float, float) = nullptr;
    int32_t (*nm_agent_task_on_fire)(NmAgent*, const NmWorld*, float) = nullptr;
    int32_t (*nm_agent_task_fall_down)(NmAgent*, const NmWorld*, float) = nullptr;
    int32_t (*nm_agent_task_shot_force)(NmAgent*, const NmWorld*, const char*, int32_t, const float*, const float*, float, float) = nullptr;
    int32_t (*nm_agent_apply_impulse)(NmAgent*, int32_t, const float*, const float*) = nullptr;
    int32_t (*nm_agent_apply_push)(NmAgent*, const float*, const float*) = nullptr;
    int32_t (*nm_agent_set_override)(NmAgent*, const char*, const char*, float) = nullptr;
    int32_t (*nm_msg_send_text)(NmAgent*, const NmWorld*, const char*) = nullptr;
    int32_t (*nm_agent_raycast)(const NmAgent*, const float*, const float*, float*, float*) = nullptr;
    int32_t (*nm_agent_nearest_part)(const NmAgent*, const float*) = nullptr;
    int32_t (*nm_agent_sever)(NmAgent*, const NmWorld*, int32_t, const float*, const float*) = nullptr;
    int32_t (*nm_agent_is_severed)(const NmAgent*, int32_t) = nullptr;
    int32_t (*nm_weapons_parse)(const char*) = nullptr;
    int32_t (*nm_weapon_find)(const char*) = nullptr;
    float (*nm_agent_shoot_weapon)(NmAgent*, const NmWorld*, int32_t, int32_t, const float*, const float*, float) = nullptr;
    void (*nm_set_headshot_kills)(int32_t) = nullptr;
    void (*nm_set_carry_pushes)(int32_t) = nullptr;
    int32_t (*nm_agent_get_com)(const NmAgent*, float*, float*) = nullptr;
    int32_t (*nm_agent_get_part_velocity)(const NmAgent*, int32_t, float*, float*) = nullptr;
    int32_t (*nm_agent_get_part_contact)(const NmAgent*, int32_t) = nullptr;
    int32_t (*nm_agent_get_joint)(const NmAgent*, int32_t, int32_t*, float*, float*, float*, float*) = nullptr;
    float (*nm_agent_get_joint_angle)(const NmAgent*, int32_t, float*) = nullptr;
    int32_t (*nm_agent_recentre_joint)(NmAgent*, int32_t) = nullptr;
    int32_t (*nm_agent_is_balancing)(const NmAgent*) = nullptr;
    int32_t (*nm_agent_has_fallen)(const NmAgent*) = nullptr;
    int32_t (*nm_agent_set_reactions)(NmAgent*, int32_t) = nullptr;

    // Skeleton auto-rigging
    int32_t (*nm_rig_part_for_name)(const char*) = nullptr;
    int32_t (*nm_rig_check)(int32_t, const int32_t*, const float*, const int32_t*, char*, int32_t) = nullptr;
    int32_t (*nm_rig_joints)(int32_t, const int32_t*, const float*, int32_t*, float*) = nullptr;
    NmRig* (*nm_rig_create)(const NmAgent*, int32_t, const int32_t*, const float*, const int32_t*) = nullptr;
    void (*nm_rig_destroy)(NmRig*) = nullptr;
    int32_t (*nm_rig_take)(const NmRig*, NmAgent*, const float*, const float*, float) = nullptr;
    int32_t (*nm_rig_pose)(const NmRig*, const NmAgent*, float*) = nullptr;

    void Unload() {
        if (!handle) return;
#ifdef _WIN32
        FreeLibrary(static_cast<HMODULE>(handle));
#else
        dlclose(handle);
#endif
        handle = nullptr;
    }

    template <typename Fn>
    bool Resolve(Fn& out, const char* name, bool required = true) {
#ifdef _WIN32
        void* sym = reinterpret_cast<void*>(GetProcAddress(static_cast<HMODULE>(handle), name));
#else
        void* sym = dlsym(handle, name);
#endif
        out = reinterpret_cast<Fn>(sym);
        return !required || out != nullptr;
    }

    bool LoadFrom(const std::string& path) {
#ifdef _WIN32
        handle = static_cast<void*>(LoadLibraryA(path.c_str()));
#else
        handle = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
#endif
        if (!handle) return false;

        bool ok = true;
        ok &= Resolve(nm_version, "nm_version");
        ok &= Resolve(nm_last_error, "nm_last_error");

        // Optional Open-Delirium++ hybrid exports
        Resolve(nm_unlock_own, "nm_unlock_own", false);
        Resolve(nm_own_character, "nm_own_character", false);
        Resolve(nm_numbers_are_provisional, "nm_numbers_are_provisional", false);
        Resolve(nm_agent_hazard_awareness, "nm_agent_hazard_awareness", false);

        // Optional legacy exports
        Resolve(nm_unlock, "nm_unlock", false);
        Resolve(nm_init, "nm_init", false);
        Resolve(nm_load_task_params, "nm_load_task_params", false);
        Resolve(nm_build_load, "nm_build_load", false);

        // Core required exports
        ok &= Resolve(nm_init_character, "nm_init_character");
        ok &= Resolve(nm_build_from_character, "nm_build_from_character");
        ok &= Resolve(nm_build_destroy, "nm_build_destroy");
        ok &= Resolve(nm_build_fit, "nm_build_fit");
        ok &= Resolve(nm_build_part_frame, "nm_build_part_frame");
        ok &= Resolve(nm_build_part_count, "nm_build_part_count");
        Resolve(nm_build_part_info, "nm_build_part_info", false);

        ok &= Resolve(nm_world_create, "nm_world_create");
        ok &= Resolve(nm_world_destroy, "nm_world_destroy");
        ok &= Resolve(nm_world_add_mesh, "nm_world_add_mesh");
        ok &= Resolve(nm_world_set_boxes, "nm_world_set_boxes");
        ok &= Resolve(nm_world_set_box_kinds, "nm_world_set_box_kinds");
        ok &= Resolve(nm_world_step_agents, "nm_world_step_agents");
        ok &= Resolve(nm_world_triangle_count, "nm_world_triangle_count");

        ok &= Resolve(nm_agent_create, "nm_agent_create");
        ok &= Resolve(nm_agent_destroy, "nm_agent_destroy");
        ok &= Resolve(nm_agent_set_part_state, "nm_agent_set_part_state");
        ok &= Resolve(nm_agent_get_part_transform, "nm_agent_get_part_transform");
        ok &= Resolve(nm_agent_is_resting, "nm_agent_is_resting");
        ok &= Resolve(nm_agent_is_awake, "nm_agent_is_awake");
        ok &= Resolve(nm_agent_set_dead, "nm_agent_set_dead");
        ok &= Resolve(nm_agent_task_stop, "nm_agent_task_stop");
        ok &= Resolve(nm_agent_task_balance, "nm_agent_task_balance");
        ok &= Resolve(nm_agent_task_relax, "nm_agent_task_relax");
        ok &= Resolve(nm_agent_task_explosion, "nm_agent_task_explosion");
        ok &= Resolve(nm_agent_task_on_fire, "nm_agent_task_on_fire");
        ok &= Resolve(nm_agent_task_fall_down, "nm_agent_task_fall_down");
        ok &= Resolve(nm_agent_task_shot_force, "nm_agent_task_shot_force");
        Resolve(nm_agent_apply_impulse, "nm_agent_apply_impulse", false);
        ok &= Resolve(nm_agent_apply_push, "nm_agent_apply_push");
        Resolve(nm_agent_set_override, "nm_agent_set_override", false);
        Resolve(nm_msg_send_text, "nm_msg_send_text", false);
        ok &= Resolve(nm_agent_raycast, "nm_agent_raycast");
        ok &= Resolve(nm_agent_nearest_part, "nm_agent_nearest_part");
        ok &= Resolve(nm_agent_sever, "nm_agent_sever");
        ok &= Resolve(nm_agent_is_severed, "nm_agent_is_severed");
        ok &= Resolve(nm_weapons_parse, "nm_weapons_parse");
        ok &= Resolve(nm_weapon_find, "nm_weapon_find");
        ok &= Resolve(nm_agent_shoot_weapon, "nm_agent_shoot_weapon");
        Resolve(nm_set_headshot_kills, "nm_set_headshot_kills", false);
        Resolve(nm_set_carry_pushes, "nm_set_carry_pushes", false);
        Resolve(nm_agent_get_com, "nm_agent_get_com", false);
        Resolve(nm_agent_get_part_velocity, "nm_agent_get_part_velocity", false);
        Resolve(nm_agent_get_part_contact, "nm_agent_get_part_contact", false);
        Resolve(nm_agent_get_joint, "nm_agent_get_joint", false);
        Resolve(nm_agent_get_joint_angle, "nm_agent_get_joint_angle", false);
        Resolve(nm_agent_recentre_joint, "nm_agent_recentre_joint", false);
        Resolve(nm_agent_is_balancing, "nm_agent_is_balancing", false);
        Resolve(nm_agent_has_fallen, "nm_agent_has_fallen", false);
        Resolve(nm_agent_set_reactions, "nm_agent_set_reactions", false);

        ok &= Resolve(nm_rig_part_for_name, "nm_rig_part_for_name");
        Resolve(nm_rig_check, "nm_rig_check", false);
        ok &= Resolve(nm_rig_joints, "nm_rig_joints");
        ok &= Resolve(nm_rig_create, "nm_rig_create");
        ok &= Resolve(nm_rig_destroy, "nm_rig_destroy");
        ok &= Resolve(nm_rig_take, "nm_rig_take");
        ok &= Resolve(nm_rig_pose, "nm_rig_pose");

        if (!ok) {
            Unload();
            return false;
        }
        return true;
    }

    std::string LastError() const {
        if (!nm_last_error) return "";
        char buf[512] = {};
        nm_last_error(buf, static_cast<int32_t>(sizeof(buf)));
        return buf;
    }
};

bool ReadTextFile(const std::filesystem::path& p, std::string& out) {
    std::ifstream ifs(p, std::ios::binary);
    if (!ifs) return false;
    std::ostringstream ss;
    ss << ifs.rdbuf();
    out = ss.str();
    return !out.empty();
}

std::filesystem::path GetCurrentModuleDir() {
#ifdef _WIN32
    HMODULE mod = nullptr;
    if (GetModuleHandleExA(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            reinterpret_cast<LPCSTR>(&GetCurrentModuleDir),
            &mod) && mod) {
        char buf[MAX_PATH] = {};
        const DWORD n = GetModuleFileNameA(mod, buf, static_cast<DWORD>(sizeof(buf)));
        if (n > 0 && n < sizeof(buf)) {
            return std::filesystem::path(buf).parent_path();
        }
    }
#else
    Dl_info info{};
    if (dladdr(reinterpret_cast<const void*>(&GetCurrentModuleDir), &info) != 0 &&
        info.dli_fname && info.dli_fname[0]) {
        return std::filesystem::path(info.dli_fname).parent_path();
    }
#endif
    return {};
}

void PackBoneFramesMeters(const std::vector<Mat3x4>& bonesHl, std::vector<float>& out7) {
    out7.resize(bonesHl.size() * 7);
    for (size_t i = 0; i < bonesHl.size(); ++i) {
        const Vec3 p = bonesHl[i].Translation() * kHlToMeters;
        const Quat q = MatrixToQuaternion(bonesHl[i]);
        out7[i * 7 + 0] = p.x;
        out7[i * 7 + 1] = p.y;
        out7[i * 7 + 2] = p.z;
        out7[i * 7 + 3] = q.x;
        out7[i * 7 + 4] = q.y;
        out7[i * 7 + 5] = q.z;
        out7[i * 7 + 6] = q.w;
    }
}

struct NmPartMeta {
    float mass = 1.0f;
    float radius = 0.05f;
    float half = 0.10f;
    int32_t parent = -1;
};

struct DeliriumSkeleton {
    SlicedModelMeta meta;
    NmBuild* fittedBuild = nullptr;
    NmRig* sharedRig = nullptr;
    uint32_t bindRecentreMask = 0;
    std::string rigWarning;
    std::vector<NmPartMeta> nmParts;
    std::vector<int32_t> parents;
    std::vector<int32_t> nmPartMap;
    std::vector<float> restFramesMeters; // numBones * 7 (in build's standing pose)
    std::vector<Vec3> localBindOffsetsHl; // bone[i] translation in parent's local frame (GoldSrc units)
    std::array<int32_t, kRagdollPartCount> partToNmPart{};
    int32_t hipsBoneIndex = 0;
};

struct DeliriumRagdollInstance {
    int32_t id = -1;
    int32_t skeletonId = -1;
    NmAgent* agent = nullptr;
    const NmRig* rig = nullptr; // non-owning pointer to DeliriumSkeleton::sharedRig
    float elapsedSec = 0.0f;
    float relaxAtSec = 1.6f;
    bool relaxed = false;
    bool isBlastAirborne = false;
    bool blastCatchSent = false;
    float blastCatchTimeSec = -1.0f;
    bool allowGroundAgony = false;
    int32_t hitgroup = 0;
    int32_t agonyStage = 0;       // 0 = pre-agony, 1 = active ground agony, 2 = fading final spasms
    float staggerLimitSec = 0.9f;
    float agonyActiveDur = 1.4f;
    float agonyFadeDur = 0.7f;
    float agonyFadeAtSec = 2.3f;
    Vec3 lastHitPosHl{};
    Vec3 lastImpulseDir{1.0f, 0.0f, 0.0f};
    float lastImpulseNs = 0.0f;
    float lastImpulseTimeSec = -10.0f;
    mutable std::array<Vec3, kRagdollPartCount> prevAngles{};
    mutable bool hasPrevAngles = false;
};

class DeliriumRagdollBackend final : public IRagdollBackend {
public:
    explicit DeliriumRagdollBackend(const DeliriumConfig& cfg) {
        Init(cfg);
    }

    ~DeliriumRagdollBackend() override {
        ClearAllRagdolls();
        for (auto& skel : skeletons_) {
            if (skel.sharedRig && api_.nm_rig_destroy) {
                api_.nm_rig_destroy(skel.sharedRig);
            }
            if (skel.fittedBuild && api_.nm_build_destroy) {
                api_.nm_build_destroy(skel.fittedBuild);
            }
        }
        skeletons_.clear();
        if (world_ && api_.nm_world_destroy) {
            api_.nm_world_destroy(world_);
            world_ = nullptr;
        }
        if (baseBuild_ && api_.nm_build_destroy) {
            api_.nm_build_destroy(baseBuild_);
            baseBuild_ = nullptr;
        }
        api_.Unload();
    }

    bool IsAvailable() const override { return available_; }
    const char* BackendName() const override {
        return isHybridStandalone_
            ? "Open-Delirium++ (Hybrid Euphoria, No-Game)"
            : "Delirium Physics (Euphoria)";
    }

    std::string StatusSummary() const override {
        if (!available_) {
            return "Delirium unavailable: " + statusMsg_;
        }
        char buf[384];
        std::snprintf(
            buf, sizeof(buf),
            "%s v%d | lib=%s | world tris=%d | skeletons=%zu | active=%zu",
            BackendName(),
            api_.nm_version ? api_.nm_version() : 0,
            loadedLibPath_.c_str(),
            (world_ && api_.nm_world_triangle_count) ? api_.nm_world_triangle_count(world_) : 0,
            skeletons_.size(),
            ragdolls_.size());
        return buf;
    }

    void ResetWorld() override {
        ClearAllRagdolls();
        if (!available_) return;
        if (world_) {
            api_.nm_world_destroy(world_);
        }
        world_ = api_.nm_world_create();
    }

    bool SetWorldMesh(const BspCollisionMesh& mesh) override {
        if (!available_ || !world_ || mesh.Empty()) return false;

        // Recreate clean NmWorld for new map
        ClearAllRagdolls();
        api_.nm_world_destroy(world_);
        world_ = api_.nm_world_create();
        if (!world_) return false;

        // Convert GoldSrc vertices to NM metres (Z-up matches GoldSrc Z-up!)
        std::vector<float> vertsM(mesh.vertices.size());
        for (size_t i = 0; i < mesh.vertices.size(); ++i) {
            vertsM[i] = mesh.vertices[i] * kHlToMeters;
        }

        const int32_t rc = api_.nm_world_add_mesh(
            world_,
            vertsM.data(),
            mesh.VertexCount(),
            mesh.indices.data(),
            mesh.TriangleCount(),
            nullptr);
        return rc >= 0;
    }

    void SetDynamicBoxes(const DynamicCollisionBox* boxes, int32_t count) override {
        if (!available_ || !world_) return;
        if (!boxes || count <= 0) {
            api_.nm_world_set_boxes(world_, nullptr, 0);
            return;
        }
        std::vector<float> packed(static_cast<size_t>(count) * 13);
        std::vector<int32_t> kinds(static_cast<size_t>(count));
        for (int32_t i = 0; i < count; ++i) {
            const auto& b = boxes[i];
            float* p = &packed[static_cast<size_t>(i) * 13];
            p[0] = b.center.x * kHlToMeters;
            p[1] = b.center.y * kHlToMeters;
            p[2] = b.center.z * kHlToMeters;
            p[3] = b.rotation.x;
            p[4] = b.rotation.y;
            p[5] = b.rotation.z;
            p[6] = b.rotation.w;
            p[7] = b.halfExtents.x * kHlToMeters;
            p[8] = b.halfExtents.y * kHlToMeters;
            p[9] = b.halfExtents.z * kHlToMeters;
            p[10] = b.velocity.x * kHlToMeters;
            p[11] = b.velocity.y * kHlToMeters;
            p[12] = b.velocity.z * kHlToMeters;
            kinds[i] = b.kind;
        }
        api_.nm_world_set_boxes(world_, packed.data(), count);
        api_.nm_world_set_box_kinds(world_, kinds.data(), count);
    }

    int32_t RegisterSkeleton(const SlicedModelMeta& meta) override {
        if (!available_ || !baseBuild_) return -1;

        DeliriumSkeleton skel;
        skel.meta = meta;
        const int32_t nBones = static_cast<int32_t>(meta.bones.size());
        if (nBones <= 0) return -1;

        skel.parents.resize(nBones);
        skel.nmPartMap.resize(nBones);
        skel.localBindOffsetsHl.resize(nBones);

        std::vector<float> restPosM(static_cast<size_t>(nBones) * 3);
        int32_t hipsIdx = -1;

        for (int32_t i = 0; i < nBones; ++i) {
            skel.parents[i] = meta.bones[i].parent;
            const Vec3 posHl = meta.bones[i].refWorld.Translation();
            restPosM[i * 3 + 0] = posHl.x * kHlToMeters;
            restPosM[i * 3 + 1] = posHl.y * kHlToMeters;
            restPosM[i * 3 + 2] = posHl.z * kHlToMeters;

            int32_t nmPart = -1;
            const std::string& bname = meta.bones[i].name;
            size_t firstCh = 0;
            while (firstCh < bname.size() && bname[firstCh] == ' ') ++firstCh;
            const bool isHelperBone = (firstCh + 2 <= bname.size() && bname[firstCh] == '-' && bname[firstCh + 1] == '-') ||
                                      (bname.find("smooth") != std::string::npos) ||
                                      (bname.find("Smooth") != std::string::npos);
            if (!isHelperBone) {
                nmPart = api_.nm_rig_part_for_name(bname.c_str());
            }
            if (nmPart == 0 && hipsIdx < 0) hipsIdx = i;
            skel.nmPartMap[i] = nmPart;

            if (skel.parents[i] >= 0 && skel.parents[i] < nBones) {
                const Mat3x4 parentInv = InverseRigid(meta.bones[skel.parents[i]].refWorld);
                skel.localBindOffsetsHl[i] = TransformPoint(parentInv, posHl);
            } else {
                skel.localBindOffsetsHl[i] = posHl;
            }
        }

        if (hipsIdx < 0) {
            hipsIdx = meta.parts[kPartPelvis].anchorBone;
            if (hipsIdx >= 0 && hipsIdx < nBones) {
                skel.nmPartMap[hipsIdx] = 0;
            } else {
                hipsIdx = 0;
                skel.nmPartMap[0] = 0;
            }
        }
        skel.hipsBoneIndex = hipsIdx;

        // Run nm_rig_check on a copy of the map before nm_rig_joints mutates it
        if (api_.nm_rig_check) {
            std::vector<int32_t> mapCopy = skel.nmPartMap;
            char checkBuf[1024] = {};
            const int32_t warnCount = api_.nm_rig_check(
                nBones, skel.parents.data(), restPosM.data(), mapCopy.data(),
                checkBuf, static_cast<int32_t>(sizeof(checkBuf)));
            if (warnCount > 0 && checkBuf[0] != '\0') {
                skel.rigWarning = checkBuf;
            }
        }

        // Compute 21 NM joint positions and fit the Euphoria body build to this CS 1.6 skeleton
        float joints21M[21 * 3] = {};
        if (api_.nm_rig_joints(nBones, skel.parents.data(), restPosM.data(), skel.nmPartMap.data(), joints21M) < 0) {
            statusMsg_ = "nm_rig_joints failed: " + api_.LastError();
            return -1;
        }

        skel.fittedBuild = api_.nm_build_fit(baseBuild_, joints21M);
        if (!skel.fittedBuild) {
            statusMsg_ = "nm_build_fit failed: " + api_.LastError();
            return -1;
        }

        // Cache per-part capsule geometry & parent hierarchy for debug visualization
        static constexpr int32_t kFallbackParents[21] = {
            -1, 0, 1, 2, 0, 4, 5, 0, 7, 8, 9, 10, 11, 10, 13, 14, 15, 10, 17, 18, 19
        };
        const int32_t nmPartCount = api_.nm_build_part_count(skel.fittedBuild);
        skel.nmParts.resize(static_cast<size_t>(std::max(0, nmPartCount)));
        for (int32_t k = 0; k < nmPartCount; ++k) {
            auto& pm = skel.nmParts[static_cast<size_t>(k)];
            pm.parent = (k < 21) ? kFallbackParents[k] : 0;
            if (api_.nm_build_part_info) {
                api_.nm_build_part_info(skel.fittedBuild, k, &pm.mass, &pm.radius, &pm.half, &pm.parent);
            }
        }

        // Pack reference bone frames in meters for nm_rig_create
        std::vector<Mat3x4> refMats(nBones);
        for (int32_t i = 0; i < nBones; ++i) {
            refMats[i] = meta.bones[i].refWorld;
        }
        PackBoneFramesMeters(refMats, skel.restFramesMeters);

        // Create and cache shared NmRig once on a temporary bind-pose agent at (0,0,0),
        // and check if any bind-pose joint exceeds 0.90 of its limit so SpawnRagdoll can recentre it.
        const float zeroPos[3] = {0.0f, 0.0f, 0.0f};
        const float zeroVel[3] = {0.0f, 0.0f, 0.0f};
        NmAgent* bindAgent = api_.nm_agent_create(skel.fittedBuild, zeroPos, 0.0f, 0.1f);
        if (!bindAgent) {
            api_.nm_build_destroy(skel.fittedBuild);
            skel.fittedBuild = nullptr;
            statusMsg_ = "nm_agent_create (bind) failed: " + api_.LastError();
            return -1;
        }
        for (int32_t k = 0; k < nmPartCount; ++k) {
            float pos[3], rot[4];
            if (api_.nm_build_part_frame(skel.fittedBuild, k, pos, rot) == 0) {
                api_.nm_agent_set_part_state(bindAgent, k, pos, rot, zeroVel, zeroVel);
            }
        }
        skel.sharedRig = api_.nm_rig_create(
            bindAgent,
            nBones,
            skel.parents.data(),
            skel.restFramesMeters.data(),
            skel.nmPartMap.data());
        if (api_.nm_agent_get_joint_angle) {
            for (int32_t k = 1; k < std::min(nmPartCount, 31); ++k) {
                const float ratio = api_.nm_agent_get_joint_angle(bindAgent, k, nullptr);
                if (ratio > 0.90f) {
                    skel.bindRecentreMask |= (1u << static_cast<uint32_t>(k));
                }
            }
        }
        api_.nm_agent_destroy(bindAgent);
        if (!skel.sharedRig) {
            api_.nm_build_destroy(skel.fittedBuild);
            skel.fittedBuild = nullptr;
            statusMsg_ = "nm_rig_create failed: " + api_.LastError();
            return -1;
        }

        // Map each of our 11 visual parts to its closest NM 21-part index (for dismemberment/sever tracking)
        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            const int32_t ab = meta.parts[p].anchorBone;
            int32_t mapped = (ab >= 0 && ab < nBones) ? skel.nmPartMap[ab] : -1;
            if (mapped < 0) mapped = 0;
            skel.partToNmPart[p] = mapped;
        }

        const int32_t id = static_cast<int32_t>(skeletons_.size());
        skeletons_.push_back(std::move(skel));
        return id;
    }

    int32_t SpawnRagdoll(
        int32_t skeletonId,
        const std::vector<Mat3x4>& nowBones,
        const std::vector<Mat3x4>& prevBones,
        float poseDt,
        const RagdollHitInfo& hit) override {
        if (!available_ || !world_ || skeletonId < 0 || static_cast<size_t>(skeletonId) >= skeletons_.size()) {
            return -1;
        }
        const DeliriumSkeleton& skel = skeletons_[skeletonId];
        if (!skel.fittedBuild || !skel.sharedRig) return -1;

        // CRITICAL FIX: Spawn NmAgent directly at the victim's actual world position (in metres)
        // rather than at (0,0,0), so Ragdoll::o matches the map coordinates from tick 0 (|d| < 0.2m)
        // instead of creating an 80-meter torque lever arm when impulses are applied before step 1!
        float spawnPosM[3] = {0.0f, 0.0f, 0.0f};
        if (skel.hipsBoneIndex >= 0 && static_cast<size_t>(skel.hipsBoneIndex) < nowBones.size()) {
            const Vec3 hipsHl = nowBones[skel.hipsBoneIndex].Translation();
            spawnPosM[0] = hipsHl.x * kHlToMeters;
            spawnPosM[1] = hipsHl.y * kHlToMeters;
            spawnPosM[2] = hipsHl.z * kHlToMeters - 0.90f;
        }

        const float seed = static_cast<float>((nextRagdollId_ * 37) % 100) * 0.01f;
        NmAgent* agent = api_.nm_agent_create(skel.fittedBuild, spawnPosM, 0.0f, seed);
        if (!agent) return -1;

        // Recentre any bind-pose joint that started past 0.90 of its limit BEFORE nm_rig_take
        if (skel.bindRecentreMask != 0 && api_.nm_agent_recentre_joint) {
            for (int32_t k = 1; k < 31; ++k) {
                if (skel.bindRecentreMask & (1u << static_cast<uint32_t>(k))) {
                    api_.nm_agent_recentre_joint(agent, k);
                }
            }
        }

        // Hand off live CS 1.6 pose + sanitized velocities into Euphoria with zero snap!
        if (nowBones.size() == skel.meta.bones.size()) {
            const float effDt = std::max(poseDt, 1.0f / 60.0f);
            std::vector<float> nowM, prevM;
            PackBoneFramesMeters(nowBones, nowM);
            const float* prevPtr = nullptr;
            if (prevBones.size() == skel.meta.bones.size()) {
                std::vector<Mat3x4> safePrev = prevBones;
                if (skel.hipsBoneIndex >= 0 && static_cast<size_t>(skel.hipsBoneIndex) < nowBones.size()) {
                    const Vec3 deltaHl = nowBones[skel.hipsBoneIndex].Translation() - prevBones[skel.hipsBoneIndex].Translation();
                    const float speedHl = Length(deltaHl) / effDt;
                    if (!std::isfinite(speedHl)) {
                        safePrev = nowBones;
                    } else if (speedHl > 600.0f) {
                        // Clamp excessive death-tick velocity spikes to 600 u/s (~15.2 m/s)
                        const float ratio = 600.0f / speedHl;
                        for (size_t i = 0; i < safePrev.size(); ++i) {
                            const Vec3 nT = nowBones[i].Translation();
                            const Vec3 pT = prevBones[i].Translation();
                            const Vec3 clamped = nT - (nT - pT) * ratio;
                            safePrev[i].m[0][3] = clamped.x;
                            safePrev[i].m[1][3] = clamped.y;
                            safePrev[i].m[2][3] = clamped.z;
                        }
                    }
                }
                PackBoneFramesMeters(safePrev, prevM);
                prevPtr = prevM.data();
            }
            api_.nm_rig_take(skel.sharedRig, agent, nowM.data(), prevPtr, effDt);
        }

        if (api_.nm_agent_hazard_awareness) {
            api_.nm_agent_hazard_awareness(agent, 1, 1);
        }
        if (api_.nm_agent_set_reactions) {
            // NM_XR_WINDMILL(1) | NM_XR_LEDGE(16) | NM_XR_SMART_FALL(32) | NM_XR_ARMS_OUT(256)
            api_.nm_agent_set_reactions(agent, 1 | 16 | 32 | 256);
        }

        auto inst = std::make_unique<DeliriumRagdollInstance>();
        inst->id = nextRagdollId_++;
        inst->skeletonId = skeletonId;
        inst->agent = agent;
        inst->rig = skel.sharedRig;
        inst->elapsedSec = 0.0f;
        inst->relaxAtSec = std::clamp(hit.euphoriaStaggerSec, 0.0f, 5.0f);
        inst->relaxed = false;
        inst->hitgroup = hit.hitgroup;

        // Dispatch GTA IV / Euphoria reaction based on weapon ballistics & CS 1.6 hitgroup
        auto selectHitNmPart = [&](int32_t hitgroup, const Vec3& hitPosM, Vec3& outClampedPosM) -> int32_t {
            const int32_t partCount = static_cast<int32_t>(skel.nmParts.size());
            const int32_t* cands = nullptr;
            int32_t candCount = 0;

            static constexpr int32_t kHeadCands[] = {12};
            static constexpr int32_t kChestCands[] = {10, 9, 8, 13, 17};
            static constexpr int32_t kStomachCands[] = {7, 0, 8};
            static constexpr int32_t kLArmCands[] = {14, 15, 16};
            static constexpr int32_t kRArmCands[] = {18, 19, 20};
            static constexpr int32_t kLLegCands[] = {1, 2, 3};
            static constexpr int32_t kRLegCands[] = {4, 5, 6};

            switch (hitgroup) {
                case 1: cands = kHeadCands;    candCount = 1; break;
                case 2: cands = kChestCands;   candCount = 5; break;
                case 3: cands = kStomachCands; candCount = 3; break;
                case 4: cands = kLArmCands;    candCount = 3; break;
                case 5: cands = kRArmCands;    candCount = 3; break;
                case 6: cands = kLLegCands;    candCount = 3; break;
                case 7: cands = kRLegCands;    candCount = 3; break;
                default: break;
            }

            int32_t bestPart = -1;
            Vec3 bestCenter = hitPosM;
            float bestDistSq = 1e18f;

            if (cands && candCount > 0) {
                for (int32_t i = 0; i < candCount; ++i) {
                    const int32_t p = cands[i];
                    if (p < 0 || p >= partCount) continue;
                    float posM[3] = {}, rotQ[4] = {0, 0, 0, 1};
                    if (api_.nm_agent_get_part_transform(agent, p, posM, rotQ) == 0) {
                        const Vec3 c{posM[0], posM[1], posM[2]};
                        const float d2 = LengthSq(hitPosM - c);
                        if (d2 < bestDistSq) {
                            bestDistSq = d2;
                            bestPart = p;
                            bestCenter = c;
                        }
                    }
                }
            }

            if (bestPart < 0) {
                const float rawArr[3] = {hitPosM.x, hitPosM.y, hitPosM.z};
                bestPart = api_.nm_agent_nearest_part(agent, rawArr);
                if (bestPart < 0 || bestPart >= partCount) bestPart = std::min(10, std::max(0, partCount - 1));
                float posM[3] = {}, rotQ[4] = {0, 0, 0, 1};
                if (api_.nm_agent_get_part_transform(agent, bestPart, posM, rotQ) == 0) {
                    bestCenter = {posM[0], posM[1], posM[2]};
                }
            }

            // Clamp hit point to the part's actual capsule scale (never exceeding 0.22m, and tight on small parts like Head)
            float maxOffsetM = 0.22f;
            if (bestPart >= 0 && static_cast<size_t>(bestPart) < skel.nmParts.size()) {
                const auto& pm = skel.nmParts[static_cast<size_t>(bestPart)];
                maxOffsetM = std::clamp(pm.half + pm.radius * 0.5f, 0.04f, 0.22f);
            }
            const Vec3 offset = hitPosM - bestCenter;
            const float dist = Length(offset);
            if (!std::isfinite(dist)) {
                outClampedPosM = bestCenter;
            } else if (dist > maxOffsetM) {
                outClampedPosM = bestCenter + (offset / dist) * maxOffsetM;
            } else {
                outClampedPosM = hitPosM;
            }
            // For headshots (part 12), ensure impact point is at cranium/forehead height (>= CoM + 3.5cm)
            // so lower-face/chin hits never create reverse torque nodding the head toward the shooter!
            if (hitgroup == 1 && bestPart == 12) {
                outClampedPosM.x = bestCenter.x;
                outClampedPosM.y = bestCenter.y;
                outClampedPosM.z = std::max(outClampedPosM.z, bestCenter.z + 0.045f);
            }
            return bestPart;
        };

        auto sanitizeShotDir = [](Vec3 d, bool addHeavyLift) -> Vec3 {
            if (LengthSq(d) < 1e-4f) {
                d = {1.0f, 0.0f, 0.0f};
            } else {
                d = Normalize(d);
            }
            if (addHeavyLift && d.z > -0.10f) {
                d.z += 0.06f;
            }
            d.z = std::clamp(d.z, -0.45f, 0.22f);
            return Normalize(d);
        };

        auto applyRawPartImpulse = [&](int32_t partIdx, const Vec3& ptM, const Vec3& impVec) {
            const float atArr[3] = {ptM.x, ptM.y, ptM.z};
            const float impArr[3] = {impVec.x, impVec.y, impVec.z};
            if (api_.nm_agent_apply_impulse) {
                api_.nm_agent_apply_impulse(agent, partIdx, atArr, impArr);
            } else {
                api_.nm_agent_apply_push(agent, atArr, impArr);
            }
        };

        auto applyLimbImpulseWithCarry = [&](int32_t partIdx, const Vec3& ptM, const Vec3& shotDir, float impulseNs, float carryRatio, int32_t hitgroup) {
            if (impulseNs <= 0.01f) return;
            const float partMass = (partIdx >= 0 && static_cast<size_t>(partIdx) < skel.nmParts.size())
                ? std::max(1.2f, skel.nmParts[static_cast<size_t>(partIdx)].mass)
                : 4.0f;
            const float directShare = impulseNs * std::clamp(1.0f - carryRatio, 0.0f, 1.0f);
            const float limbVelCap = (hitgroup == 1) ? 9.5f : 8.5f;
            const float minCapNs = (hitgroup == 1) ? 28.0f : 16.0f;
            const float maxDirectNs = std::max(minCapNs, partMass * limbVelCap);
            const float actualDirectNs = std::min(directShare, maxDirectNs);
            const float carryNs = std::max(0.0f, impulseNs - actualDirectNs);

            applyRawPartImpulse(partIdx, ptM, shotDir * actualDirectNs);

            if (carryNs > 1.0f) {
                // Headshot overflow carries into Spine3 (10, directly beneath neck);
                // upper-body/arm overflow carries into Spine2 (9); stomach/leg overflow carries into Pelvis (0)
                int32_t carrierPart = (hitgroup == 1)
                    ? 10
                    : ((hitgroup == 3 || hitgroup == 6 || hitgroup == 7) ? 0 : 9);
                if (carrierPart >= static_cast<int32_t>(skel.nmParts.size())) carrierPart = 0;
                if (carrierPart == partIdx) {
                    applyRawPartImpulse(partIdx, ptM, shotDir * carryNs);
                } else {
                    float cPosM[3] = {}, cRotQ[4] = {0, 0, 0, 1};
                    Vec3 carrierPosM = ptM;
                    if (api_.nm_agent_get_part_transform(agent, carrierPart, cPosM, cRotQ) == 0) {
                        carrierPosM = {cPosM[0], cPosM[1], cPosM[2]};
                    }
                    applyRawPartImpulse(carrierPart, carrierPosM, shotDir * carryNs);
                }
            }
        };

        const WeaponBallistics wb = ComputeWeaponBallistics(hit);
        const Vec3 rawHitPosMVec{
            hit.hitPos.x * kHlToMeters,
            hit.hitPos.y * kHlToMeters,
            hit.hitPos.z * kHlToMeters
        };
        const float rawHitPosM[3] = {rawHitPosMVec.x, rawHitPosMVec.y, rawHitPosMVec.z};
        const Vec3 dir = sanitizeShotDir(hit.shotDir, wb.heavyImpact && (hit.hitgroup == 2 || hit.hitgroup == 0));
        const float dirArr[3] = {dir.x, dir.y, dir.z};

        Vec3 clampedHitPosMVec{};
        const int32_t hitNmPart = selectHitNmPart(hit.hitgroup, rawHitPosMVec, clampedHitPosMVec);
        const float clampedHitPosM[3] = {clampedHitPosMVec.x, clampedHitPosMVec.y, clampedHitPosMVec.z};

        inst->lastHitPosHl = clampedHitPosMVec * kMetersToHl;
        inst->lastImpulseDir = dir;
        inst->lastImpulseNs = wb.totalImpulseNs;
        inst->lastImpulseTimeSec = 0.0f;

        if (hit.isExplosion) {
            const int32_t nmPartCount = static_cast<int32_t>(skel.nmParts.size());
            std::vector<Vec3> partPosM(static_cast<size_t>(std::max(0, nmPartCount)), rawHitPosMVec);
            Vec3 weightedPosM{};
            float totalMass = 0.0f;
            for (int32_t k = 0; k < nmPartCount; ++k) {
                float pM[3] = {}, rQ[4] = {0, 0, 0, 1};
                if (api_.nm_agent_get_part_transform(agent, k, pM, rQ) == 0) {
                    partPosM[static_cast<size_t>(k)] = {pM[0], pM[1], pM[2]};
                }
                const float m = std::max(0.8f, skel.nmParts[static_cast<size_t>(k)].mass);
                weightedPosM += partPosM[static_cast<size_t>(k)] * m;
                totalMass += m;
            }
            const Vec3 comPosM = (totalMass > 1e-4f) ? (weightedPosM / totalMass) : rawHitPosMVec;
            const Vec3 comDeltaM = comPosM - rawHitPosMVec;
            const float comDistM = Length(comDeltaM);

            // Coherent horizontal blast fallback when grenade detonates directly under feet
            Vec3 horizDir{1.0f, 0.0f, 0.0f};
            const Vec3 comDeltaXY{comDeltaM.x, comDeltaM.y, 0.0f};
            const Vec3 shotDirXY{hit.shotDir.x, hit.shotDir.y, 0.0f};
            if (Length(comDeltaXY) > 0.18f) {
                horizDir = Normalize(comDeltaXY);
            } else if (Length(shotDirXY) > 1e-3f) {
                horizDir = Normalize(shotDirXY);
            } else if (LengthSq(hit.attackerOrigin) > 1e-4f) {
                const Vec3 atkDeltaXY{
                    comPosM.x - hit.attackerOrigin.x * kHlToMeters,
                    comPosM.y - hit.attackerOrigin.y * kHlToMeters,
                    0.0f
                };
                if (Length(atkDeltaXY) > 0.05f) {
                    horizDir = Normalize(atkDeltaXY);
                }
            }

            const bool isC4 = (hit.weaponId == kWpnC4);
            const float nominalRadiusM = isC4 ? 45.0f : 9.5f;
            const float effectiveRadiusM = std::max(nominalRadiusM, comDistM + 2.5f);
            const float impScale = std::clamp(hit.impulseScale, 0.0f, 3.0f);
            const float dmgClamped = std::clamp(hit.damage, 5.0f, isC4 ? 220.0f : 120.0f);
            const float basePeakSpeedMs = isC4
                ? std::clamp(5.2f + dmgClamped * 0.025f, 5.5f, 9.5f)
                : std::clamp(4.2f + dmgClamped * 0.042f, 4.4f, 8.4f);

            float totalAppliedNs = 0.0f;
            for (int32_t k = 0; k < nmPartCount; ++k) {
                if (api_.nm_agent_is_severed(agent, k) != 0) continue;
                const Vec3& pM = partPosM[static_cast<size_t>(k)];
                const Vec3 radial = pM - rawHitPosMVec;
                const float partDistM = Length(radial);
                const float falloff = std::clamp(1.0f - partDistM / effectiveRadiusM, 0.24f, 1.0f);
                const Vec3 radialXY{radial.x, radial.y, 0.0f};
                const Vec3 dirXY = (Length(radialXY) > 0.18f) ? Normalize(radialXY) : horizDir;
                const float zLift = (radial.z < -0.25f) ? 0.12f : (0.34f + 0.14f * falloff);
                const Vec3 pushDir = Normalize(Vec3{dirXY.x, dirXY.y, zLift});
                const float minKnockdownSpeedMs = 2.45f * std::min(impScale, 1.0f);
                const float partSpeedMs = (impScale > 0.0f)
                    ? std::max(minKnockdownSpeedMs, basePeakSpeedMs * falloff * impScale)
                    : 0.0f;
                const float partMass = std::max(0.8f, skel.nmParts[static_cast<size_t>(k)].mass);
                const float partImpNs = partMass * partSpeedMs;
                applyRawPartImpulse(k, pM, pushDir * partImpNs);
                totalAppliedNs += partImpNs;
            }

            inst->lastHitPosHl = hit.hitPos;
            inst->lastImpulseDir = Normalize(Vec3{horizDir.x, horizDir.y, 0.38f});
            inst->lastImpulseNs = totalAppliedNs * 0.15f;

            // Trigger valid non-zero Euphoria airborne blast reactions (avoiding nm_agent_task_explosion's
            // period=0.0 NaN bug in bodyWrithe/armsWindmillAdaptive when taskparams.txt is not loaded).
            api_.nm_agent_task_stop(agent);
            if (api_.nm_msg_send_text) {
                api_.nm_msg_send_text(agent, world_, "stopAllBehaviours");
                const int32_t variant = inst->id % 3;
                if (variant == 0) {
                    api_.nm_msg_send_text(
                        agent, world_,
                        "pedalLegs start=true backPedal=false legStiffness=8.5 pedalLeftLeg=true pedalRightLeg=true radius=0.22 angularSpeed=7.5 pedalOffset=0.05 speedAsymmetry=1.2 adaptivePedal4Dragging=false");
                    api_.nm_msg_send_text(
                        agent, world_,
                        "bodyRollUp start=true mask=fb stiffness=8.5 legPush=0.6 armReachAmount=0.8 useArmToSlowDown=0.7 asymmetricalLegs=0.35");
                } else if (variant == 1) {
                    api_.nm_msg_send_text(
                        agent, world_,
                        "bodyWrithe start=true mask=fb armStiffness=8.5 legStiffness=8.0 backStiffness=8.5 armPeriod=0.62 legPeriod=0.55 backPeriod=0.72 armDamping=0.55 legDamping=0.55 backDamping=0.60 armAmplitude=0.85 legAmplitude=0.75 backAmplitude=0.50 kneeAmplitude=0.65 elbowAmplitude=0.70 rollOverFlag=false");
                } else {
                    api_.nm_msg_send_text(
                        agent, world_,
                        "armsWindmillAdaptive start=true armStiffness=8.5 bodyStiffness=8.0 period=0.58 amplitude=0.95 phase=1.57 disableOnImpact=true");
                    api_.nm_msg_send_text(
                        agent, world_,
                        "pedalLegs start=true backPedal=true legStiffness=8.0 pedalLeftLeg=true pedalRightLeg=true radius=0.20 angularSpeed=6.5 pedalOffset=0.04 speedAsymmetry=1.0 adaptivePedal4Dragging=false");
                }
                inst->isBlastAirborne = true;
                if (hit.euphoriaStaggerSec > 0.1f) {
                    const float baseStagger = std::clamp(hit.euphoriaStaggerSec, 0.4f, 5.0f);
                    inst->allowGroundAgony = true;
                    inst->staggerLimitSec = std::clamp(baseStagger * 0.75f, 0.80f, 1.35f);
                    inst->agonyActiveDur = std::clamp(baseStagger * 0.70f, 0.75f, 1.50f);
                    inst->agonyFadeDur = std::clamp(baseStagger * 0.40f, 0.45f, 0.85f);
                    inst->relaxAtSec = inst->staggerLimitSec + inst->agonyActiveDur + inst->agonyFadeDur;
                } else {
                    inst->relaxAtSec = 0.95f;
                }
            } else {
                api_.nm_agent_set_dead(agent, 1);
                api_.nm_agent_task_relax(agent, -1.0f, -1.0f);
                inst->relaxed = true;
            }

            if (hit.allowSever && hit.damage >= 90.0f && hitNmPart > 0) {
                const float sevImp[3] = {dir.x * 28.0f, dir.y * 28.0f, (dir.z + 0.4f) * 28.0f};
                api_.nm_agent_sever(agent, world_, hitNmPart, clampedHitPosM, sevImp);
            }
        } else if (hit.isFire) {
            if (isHybridStandalone_ && api_.nm_msg_send_text) {
                api_.nm_agent_task_balance(agent, world_, nullptr, nullptr);
                api_.nm_msg_send_text(
                    agent, world_,
                    "bodyWrithe start=true mask=ub armStiffness=9.0 armDamping=0.5 armPeriod=0.55 armAmplitude=1.0 elbowAmplitude=0.8 backStiffness=9.0 backDamping=0.5 backPeriod=0.65 backAmplitude=0.6");
            } else {
                api_.nm_agent_task_on_fire(agent, world_, 35.0f);
            }
            inst->lastImpulseNs = 0.0f;
            inst->relaxAtSec = std::max(inst->relaxAtSec, 2.5f);
        } else if (hit.isHeadshot || hit.hitgroup == 1) {
            const float hsTotalNs = wb.totalImpulseNs * 1.10f;
            const float hsCarry = std::max(0.20f, wb.torsoCarryRatio * 0.60f);
            inst->lastImpulseNs = hsTotalNs;
            api_.nm_agent_set_dead(agent, 1);
            api_.nm_agent_task_relax(agent, 0.0f, 0.15f);
            applyLimbImpulseWithCarry(hitNmPart, clampedHitPosMVec, dir, hsTotalNs, hsCarry, 1);
            inst->relaxAtSec = std::min(inst->relaxAtSec, 0.30f);
            if (inst->relaxAtSec <= 0.05f) {
                api_.nm_agent_task_relax(agent, -1.0f, -1.0f);
                inst->relaxed = true;
            }
        } else {
            // Hitgroup-specific Euphoria behaviour tuning before launching balance + shot tasks
            if (api_.nm_agent_set_override) {
                if (hit.hitgroup == 6 || hit.hitgroup == 7) {
                    // Leg shot: weaken leg balance stiffness & abort threshold so shot leg sweeps/buckles
                    api_.nm_agent_set_override(agent, "configureBalance", "legStiffness", wb.heavyImpact ? 3.8f : 4.8f);
                    api_.nm_agent_set_override(agent, "configureBalance", "balanceAbortThreshold", 0.35f);
                    api_.nm_agent_set_override(agent, "shot", "maxSteps", 1.0f);
                    api_.nm_agent_set_override(agent, "shot", "timeBeforeCollapseWoundLeg", 0.04f);
                    api_.nm_agent_set_override(agent, "shot", "reachForWound", 1.0f);
                } else if (hit.hitgroup == 4 || hit.hitgroup == 5) {
                    // Arm shot: whip the arm/shoulder & twist upper torso
                    api_.nm_agent_set_override(agent, "shot", "fling", 1.0f);
                    api_.nm_agent_set_override(agent, "shot", "addShockSpin", 1.0f);
                    api_.nm_agent_set_override(agent, "shot", "reachForWound", 1.0f);
                    api_.nm_agent_set_override(agent, "shot", "timeBeforeReachForWound", 0.04f);
                } else if (hit.hitgroup == 3) {
                    // Stomach shot: fold sharply at the waist clutching gut before knees give out
                    api_.nm_agent_set_override(agent, "configureBalance", "legStiffness", 5.4f);
                    api_.nm_agent_set_override(agent, "shot", "reachForWound", 1.0f);
                    api_.nm_agent_set_override(agent, "shot", "timeBeforeReachForWound", 0.0f);
                    api_.nm_agent_set_override(agent, "shot", "spinePainMultiplier", 2.0f);
                    api_.nm_agent_set_override(agent, "shot", "spinePainTwistMultiplier", 1.6f);
                } else if (hit.hitgroup == 2) {
                    // Chest shot: reach for wound & arch spine; heavy hits slam down quickly into ground agony
                    api_.nm_agent_set_override(agent, "shot", "reachForWound", 1.0f);
                    api_.nm_agent_set_override(agent, "shot", "timeBeforeReachForWound", 0.02f);
                    api_.nm_agent_set_override(agent, "shot", "spinePainMultiplier", 1.5f);
                    if (wb.heavyImpact) {
                        api_.nm_agent_set_override(agent, "shot", "fling", 1.0f);
                        api_.nm_agent_set_override(agent, "shot", "alwaysAddShockSpin", 1.0f);
                    }
                }
            }

            if (inst->relaxAtSec > 0.1f && api_.nm_msg_send_text != nullptr) {
                const float baseStagger = std::clamp(hit.euphoriaStaggerSec, 0.4f, 5.0f);
                inst->allowGroundAgony = true;
                inst->staggerLimitSec = (hit.hitgroup == 2 && wb.heavyImpact)
                    ? std::clamp(baseStagger * 0.40f, 0.45f, 0.75f)
                    : std::clamp(baseStagger * 0.65f, 0.55f, 1.15f);
                inst->agonyActiveDur = std::clamp(baseStagger * 0.90f, 0.85f, 1.90f);
                inst->agonyFadeDur = std::clamp(baseStagger * 0.45f, 0.50f, 0.95f);
                inst->relaxAtSec = inst->staggerLimitSec + inst->agonyActiveDur + inst->agonyFadeDur;
            }

            api_.nm_agent_task_balance(agent, world_, nullptr, nullptr);

            const float staggerHealth = (inst->relaxAtSec > 0.1f) ? (wb.heavyImpact ? 55.0f : 85.0f) : 0.0f;

            if (hit.numStoredPellets > 1) {
                const int32_t nStored = std::min<int32_t>(hit.numStoredPellets, static_cast<int32_t>(hit.pellets.size()));
                const float perStoredNs = wb.totalImpulseNs / static_cast<float>(nStored);
                int32_t secondaryPart = -1;
                Vec3 secondaryPosM{};
                Vec3 secondaryDir = dir;

                for (int32_t pi = 0; pi < nStored; ++pi) {
                    const auto& pel = hit.pellets[static_cast<size_t>(pi)];
                    const Vec3 pelPosM{pel.hitPos.x * kHlToMeters, pel.hitPos.y * kHlToMeters, pel.hitPos.z * kHlToMeters};
                    const int32_t pelHg = (pel.hitgroup > 0) ? pel.hitgroup : hit.hitgroup;
                    const Vec3 pelDir = sanitizeShotDir(LengthSq(pel.shotDir) > 1e-4f ? pel.shotDir : hit.shotDir, wb.heavyImpact && pelHg == 2);
                    Vec3 pelClampedM{};
                    const int32_t pelNmPart = selectHitNmPart(pelHg, pelPosM, pelClampedM);
                    applyLimbImpulseWithCarry(pelNmPart, pelClampedM, pelDir, perStoredNs, wb.torsoCarryRatio, pelHg);
                    if (secondaryPart < 0 && pelNmPart != hitNmPart) {
                        secondaryPart = pelNmPart;
                        secondaryPosM = pelClampedM;
                        secondaryDir = pelDir;
                    }
                }

                api_.nm_agent_task_shot_force(agent, world_, wb.euphoriaWeaponSet, hitNmPart, clampedHitPosM, dirArr, staggerHealth, wb.euphoriaShotForce);
                if (secondaryPart >= 0) {
                    const float secPosArr[3] = {secondaryPosM.x, secondaryPosM.y, secondaryPosM.z};
                    const float secDirArr[3] = {secondaryDir.x, secondaryDir.y, secondaryDir.z};
                    api_.nm_agent_task_shot_force(agent, world_, wb.euphoriaWeaponSet, secondaryPart, secPosArr, secDirArr, staggerHealth, wb.euphoriaShotForce * 0.8f);
                }
            } else {
                applyLimbImpulseWithCarry(hitNmPart, clampedHitPosMVec, dir, wb.totalImpulseNs, wb.torsoCarryRatio, hit.hitgroup);
                api_.nm_agent_task_shot_force(agent, world_, wb.euphoriaWeaponSet, hitNmPart, clampedHitPosM, dirArr, staggerHealth, wb.euphoriaShotForce);
            }

            if (inst->relaxAtSec <= 0.1f) {
                api_.nm_agent_set_dead(agent, 1);
                inst->relaxed = true;
            }
        }

        const int32_t id = inst->id;
        ragdolls_.emplace(id, std::move(inst));
        return id;
    }

    void DestroyRagdoll(int32_t ragdollId) override {
        auto it = ragdolls_.find(ragdollId);
        if (it == ragdolls_.end()) return;
        // Note: inst->rig is non-owning (owned by DeliriumSkeleton::sharedRig)
        if (it->second->agent) api_.nm_agent_destroy(it->second->agent);
        ragdolls_.erase(it);
    }

    void ClearAllRagdolls() override {
        for (auto& [id, inst] : ragdolls_) {
            if (inst->agent) api_.nm_agent_destroy(inst->agent);
        }
        ragdolls_.clear();
    }

    void Step(float dt) override {
        if (!available_ || !world_ || ragdolls_.empty() || dt <= 0.0f) return;

        accumDt_ += std::min(dt, 0.05f);
        constexpr float kFixedStep = 1.0f / 60.0f;

        std::vector<NmAgent*> batch;
        batch.reserve(ragdolls_.size());
        for (auto& [id, inst] : ragdolls_) {
            if (inst->agent) batch.push_back(inst->agent);
        }

        int substeps = 0;
        while (accumDt_ >= kFixedStep && substeps < 4) {
            api_.nm_world_step_agents(world_, batch.data(), static_cast<int32_t>(batch.size()), kFixedStep, 1);
            accumDt_ -= kFixedStep;
            substeps++;

            auto startGroundAgonyStage1 = [&](DeliriumRagdollInstance& inst) {
                api_.nm_agent_task_stop(inst.agent);
                api_.nm_msg_send_text(inst.agent, world_, "stopAllBehaviours");
                // NOTE: Never format floats with %f into nm_msg_send_text because ReHLDS/Windows Russian
                // locale sets LC_NUMERIC=',' while Rust f32::parse requires '.'; only %d is formatted!
                char cmd[320];
                if (inst.hitgroup == 3) {
                    // Stomach shot: fetal gut-clutch + kicking/writhing legs
                    std::snprintf(
                        cmd, sizeof(cmd),
                        "bodyFoetal start=true mask=fb stiffness=8.2 dampingFactor=0.60 asymmetry=0.38 backTwist=0.65 randomSeed=%d",
                        100 + inst.id * 17);
                    api_.nm_msg_send_text(inst.agent, world_, cmd);
                    api_.nm_msg_send_text(
                        inst.agent, world_,
                        "bodyWrithe start=true mask=lb legStiffness=8.2 legDamping=0.50 legPeriod=0.62 legAmplitude=0.95 kneeAmplitude=1.00 armPeriod=0.80 backPeriod=0.85 rollOverFlag=false");
                } else if (inst.hitgroup == 6 || inst.hitgroup == 7) {
                    // Leg shot: wounded legs curled + upper-body agony thrashing
                    std::snprintf(
                        cmd, sizeof(cmd),
                        "bodyFoetal start=true mask=fb stiffness=7.6 dampingFactor=0.62 asymmetry=0.42 backTwist=0.50 randomSeed=%d",
                        200 + inst.id * 19);
                    api_.nm_msg_send_text(inst.agent, world_, cmd);
                    api_.nm_msg_send_text(
                        inst.agent, world_,
                        "bodyWrithe start=true mask=ub armStiffness=8.4 backStiffness=8.4 armDamping=0.50 backDamping=0.55 armPeriod=0.60 backPeriod=0.72 legPeriod=0.80 armAmplitude=0.95 elbowAmplitude=0.95 backAmplitude=0.70 rollOverFlag=false");
                } else {
                    // Chest / arms / blast: 3 distinct GTA IV / RDR ground agony styles
                    const int32_t style = (inst.id + std::max(0, inst.hitgroup)) % 3;
                    if (style == 0) {
                        api_.nm_msg_send_text(
                            inst.agent, world_,
                            "bodyWrithe start=true mask=fb armStiffness=8.8 legStiffness=8.4 backStiffness=9.0 armPeriod=0.52 legPeriod=0.56 backPeriod=0.64 armDamping=0.45 legDamping=0.45 backDamping=0.50 armAmplitude=1.35 legAmplitude=1.05 backAmplitude=0.85 kneeAmplitude=1.10 elbowAmplitude=1.20 rollOverFlag=true");
                    } else if (style == 1) {
                        std::snprintf(
                            cmd, sizeof(cmd),
                            "bodyFoetal start=true mask=fb stiffness=8.0 dampingFactor=0.60 asymmetry=0.35 backTwist=0.55 randomSeed=%d",
                            300 + inst.id * 23);
                        api_.nm_msg_send_text(inst.agent, world_, cmd);
                        api_.nm_msg_send_text(
                            inst.agent, world_,
                            "bodyWrithe start=true mask=lb legStiffness=8.2 legDamping=0.50 legPeriod=0.58 legAmplitude=0.95 kneeAmplitude=0.95 armPeriod=0.80 backPeriod=0.85 rollOverFlag=false");
                    } else {
                        api_.nm_msg_send_text(
                            inst.agent, world_,
                            "pedalLegs start=true backPedal=false legStiffness=7.8 pedalLeftLeg=true pedalRightLeg=true radius=0.18 angularSpeed=5.6 pedalOffset=0.05 speedAsymmetry=1.4 adaptivePedal4Dragging=true");
                        api_.nm_msg_send_text(
                            inst.agent, world_,
                            "bodyWrithe start=true mask=ub armStiffness=8.2 backStiffness=8.4 armDamping=0.52 backDamping=0.55 armPeriod=0.64 backPeriod=0.74 legPeriod=0.80 armAmplitude=0.88 elbowAmplitude=0.88 backAmplitude=0.65 rollOverFlag=false");
                    }
                }
                inst.agonyStage = 1;
                inst.agonyFadeAtSec = inst.elapsedSec + inst.agonyActiveDur;
                inst.relaxAtSec = inst.agonyFadeAtSec + inst.agonyFadeDur;
            };

            auto startGroundAgonyFadeStage2 = [&](DeliriumRagdollInstance& inst) {
                api_.nm_msg_send_text(inst.agent, world_, "stopAllBehaviours");
                api_.nm_msg_send_text(
                    inst.agent, world_,
                    "bodyWrithe start=true mask=fb armStiffness=5.2 legStiffness=4.8 backStiffness=5.4 armPeriod=1.25 legPeriod=1.35 backPeriod=1.40 armDamping=0.85 legDamping=0.85 backDamping=0.90 armAmplitude=0.35 legAmplitude=0.30 backAmplitude=0.25 kneeAmplitude=0.35 elbowAmplitude=0.38 rollOverFlag=false");
                inst.agonyStage = 2;
            };

            for (auto& [id, inst] : ragdolls_) {
                inst->elapsedSec += kFixedStep;

                bool coreContact = false;
                if (!inst->relaxed && api_.nm_agent_get_part_contact) {
                    static constexpr int32_t kCoreParts[5] = {0, 7, 8, 9, 10};
                    for (int32_t pIdx : kCoreParts) {
                        if (api_.nm_agent_get_part_contact(inst->agent, pIdx) != 0) {
                            coreContact = true;
                            break;
                        }
                    }
                }

                if (inst->isBlastAirborne && !inst->relaxed && !inst->blastCatchSent && inst->elapsedSec >= 0.32f && coreContact) {
                    if (api_.nm_msg_send_text) {
                        api_.nm_msg_send_text(inst->agent, world_, "stopAllBehaviours");
                        api_.nm_msg_send_text(
                            inst->agent, world_,
                            "catchFall start=true legsStiffness=6.5 armsStiffness=7.0 torsoStiffness=6.5 zAxisSpinReduction=0.5");
                    }
                    inst->blastCatchSent = true;
                    inst->blastCatchTimeSec = inst->elapsedSec;
                    if (!inst->allowGroundAgony) {
                        inst->relaxAtSec = std::min(inst->relaxAtSec, inst->elapsedSec + 0.35f);
                    }
                }

                if (!inst->relaxed && inst->allowGroundAgony && api_.nm_msg_send_text) {
                    if (inst->agonyStage == 0) {
                        bool triggerAgony = false;
                        if (inst->isBlastAirborne) {
                            triggerAgony = (inst->blastCatchSent && inst->elapsedSec >= inst->blastCatchTimeSec + 0.28f) ||
                                           (inst->elapsedSec >= inst->staggerLimitSec);
                        } else {
                            const bool fallen = api_.nm_agent_has_fallen && (api_.nm_agent_has_fallen(inst->agent) != 0);
                            const bool balancing = api_.nm_agent_is_balancing && (api_.nm_agent_is_balancing(inst->agent) != 0);
                            triggerAgony = (inst->elapsedSec >= 0.42f && (fallen || (!balancing && coreContact))) ||
                                           (inst->elapsedSec >= inst->staggerLimitSec);
                        }
                        if (triggerAgony) {
                            startGroundAgonyStage1(*inst);
                        }
                    } else if (inst->agonyStage == 1 && inst->elapsedSec >= inst->agonyFadeAtSec) {
                        startGroundAgonyFadeStage2(*inst);
                    }
                }

                if (!inst->relaxed && inst->elapsedSec >= inst->relaxAtSec) {
                    api_.nm_agent_set_dead(inst->agent, 1);
                    api_.nm_agent_task_stop(inst->agent);
                    if (api_.nm_msg_send_text) {
                        api_.nm_msg_send_text(inst->agent, world_, "stopAllBehaviours");
                    }
                    api_.nm_agent_task_relax(inst->agent, -1.0f, -1.0f);
                    inst->relaxed = true;
                    inst->agonyStage = 0;
                }
            }
        }
    }

    bool GetRagdollPose(int32_t ragdollId, RagdollPoseSnapshot& outPose) const override {
        auto it = ragdolls_.find(ragdollId);
        if (it == ragdolls_.end() || !available_ || !world_) {
            outPose.valid = false;
            return false;
        }
        const auto& inst = *it->second;
        const DeliriumSkeleton& skel = skeletons_[inst.skeletonId];
        const int32_t nBones = static_cast<int32_t>(skel.meta.bones.size());

        // nm_rig_pose writes nBones*4 local quaternions + 3 hips world position floats (metres)
        std::vector<float> poseOut(static_cast<size_t>(nBones) * 4 + 3, 0.0f);
        const int32_t hipsIdx = api_.nm_rig_pose(inst.rig, inst.agent, poseOut.data());
        if (hipsIdx < 0 || hipsIdx >= nBones) {
            outPose.valid = false;
            return false;
        }
        for (float v : poseOut) {
            if (!std::isfinite(v)) {
                outPose.valid = false;
                return false;
            }
        }

        const Vec3 hipsPosHl{
            poseOut[static_cast<size_t>(nBones) * 4 + 0] * kMetersToHl,
            poseOut[static_cast<size_t>(nBones) * 4 + 1] * kMetersToHl,
            poseOut[static_cast<size_t>(nBones) * 4 + 2] * kMetersToHl
        };

        // Reconstruct full skeleton world matrices in GoldSrc units
        std::vector<Mat3x4> boneWorld(static_cast<size_t>(nBones), Mat3x4::Identity());
        for (int32_t i = 0; i < nBones; ++i) {
            Quat q{
                poseOut[static_cast<size_t>(i) * 4 + 0],
                poseOut[static_cast<size_t>(i) * 4 + 1],
                poseOut[static_cast<size_t>(i) * 4 + 2],
                poseOut[static_cast<size_t>(i) * 4 + 3]
            };
            q = QuatNormalize(q);
            Mat3x4 localMat;
            QuaternionMatrix(q, localMat);

            const int32_t parent = skel.parents[i];
            if (parent >= 0 && parent < i) {
                localMat.m[0][3] = skel.localBindOffsetsHl[i].x;
                localMat.m[1][3] = skel.localBindOffsetsHl[i].y;
                localMat.m[2][3] = skel.localBindOffsetsHl[i].z;
                boneWorld[i] = ConcatTransforms(boneWorld[parent], localMat);
            } else {
                localMat.m[0][3] = hipsPosHl.x;
                localMat.m[1][3] = hipsPosHl.y;
                localMat.m[2][3] = hipsPosHl.z;
                boneWorld[i] = localMat;
            }
            if (i == hipsIdx) {
                boneWorld[i].m[0][3] = hipsPosHl.x;
                boneWorld[i].m[1][3] = hipsPosHl.y;
                boneWorld[i].m[2][3] = hipsPosHl.z;
            }
        }

        // Convert the 11 anatomical visual submodels via anchorToPartLocal + strict socket pinning
        // (Guarantees 0.000-unit translation gap between parent & child visual submodels even when
        // Euphoria bends Spine0..3, Clavicles, and Neck independently!)
        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            const PartSpec& spec = skel.meta.parts[p];
            const int32_t nmPart = skel.partToNmPart[p];
            const bool severed = (api_.nm_agent_is_severed(inst.agent, nmPart) != 0);

            Mat3x4 partXf = Mat3x4::Identity();
            if (severed) {
                float posM[3] = {}, rotQ[4] = {0, 0, 0, 1};
                api_.nm_agent_get_part_transform(inst.agent, nmPart, posM, rotQ);
                QuaternionMatrix(QuatNormalize({rotQ[0], rotQ[1], rotQ[2], rotQ[3]}), partXf);
                partXf.m[0][3] = posM[0] * kMetersToHl;
                partXf.m[1][3] = posM[1] * kMetersToHl;
                partXf.m[2][3] = posM[2] * kMetersToHl;
            } else {
                const int32_t ab = std::clamp(spec.anchorBone, 0, nBones - 1);
                partXf = ConcatTransforms(boneWorld[ab], spec.anchorToPartLocal);
                if (p == kPartTorso) {
                    const PartSpec& headSpec = skel.meta.parts[kPartHead];
                    const int32_t waistBone = std::clamp(spec.jointBone, 0, nBones - 1);
                    const int32_t topBone = std::clamp(headSpec.jointBone, 0, nBones - 1);
                    const Vec3 localChord = headSpec.socketInParentLocal - spec.pivotInChildLocal;
                    const Vec3 liveChord = boneWorld[topBone].Translation() - boneWorld[waistBone].Translation();
                    if (LengthSq(localChord) > 4.0f && LengthSq(liveChord) > 4.0f) {
                        const Vec3 u = Normalize(TransformVector(partXf, localChord));
                        const Vec3 v = Normalize(liveChord);
                        const float d = Dot(u, v);
                        if (d > -0.999f) {
                            const Vec3 axis = Cross(u, v);
                            const Quat qSwing = QuatNormalize({axis.x, axis.y, axis.z, 1.0f + d});
                            Mat3x4 swingMat = Mat3x4::Identity();
                            QuaternionMatrix(qSwing, swingMat);
                            partXf = ConcatTransforms(swingMat, partXf);
                        }
                    }
                }
                if (spec.parentPart >= 0 && spec.parentPart < p && !outPose.parts[spec.parentPart].severed) {
                    const Vec3 parentSocketW = TransformPoint(outPose.parts[spec.parentPart].worldTransform, spec.socketInParentLocal);
                    const Vec3 childPivotVecW = TransformVector(partXf, spec.pivotInChildLocal);
                    const Vec3 pinnedOrigin = parentSocketW - childPivotVecW;
                    partXf.m[0][3] = pinnedOrigin.x;
                    partXf.m[1][3] = pinnedOrigin.y;
                    partXf.m[2][3] = pinnedOrigin.z;
                }
            }

            auto& dst = outPose.parts[p];
            dst.worldTransform = partXf;
            dst.origin = partXf.Translation();
            const Vec3* prevPtr = inst.hasPrevAngles ? &inst.prevAngles[p] : nullptr;
            MatrixToStudioAngles(partXf, prevPtr, dst.studioAngles);
            inst.prevAngles[p] = dst.studioAngles;
            dst.active = true;
            dst.severed = severed;
        }

        inst.hasPrevAngles = true;
        outPose.asleep = (api_.nm_agent_is_resting(inst.agent, world_) != 0) ||
                         (inst.relaxed && api_.nm_agent_is_awake(inst.agent) == 0);
        outPose.valid = true;
        return true;
    }

    bool GetRagdollDebugInfo(
        int32_t ragdollId,
        RagdollDebugInfo& outDebug,
        bool includeSubmodelLinks) const override {
        outDebug = RagdollDebugInfo{};
        auto it = ragdolls_.find(ragdollId);
        if (it == ragdolls_.end() || !available_ || !world_) {
            return false;
        }
        const auto& inst = *it->second;
        const DeliriumSkeleton& skel = skeletons_[inst.skeletonId];
        const int32_t partCount = static_cast<int32_t>(skel.nmParts.size());
        if (partCount <= 0) return false;

        outDebug.valid = true;
        outDebug.mode = 2;
        outDebug.elapsedSec = inst.elapsedSec;
        outDebug.lastImpulseNs = inst.lastImpulseNs;
        outDebug.isAgony = (!inst.relaxed && inst.agonyStage > 0);
        outDebug.isRelaxed = inst.relaxed;
        outDebug.rigWarning = skel.rigWarning;
        outDebug.isAsleep = (api_.nm_agent_is_resting(inst.agent, world_) != 0) ||
                            (inst.relaxed && api_.nm_agent_is_awake(inst.agent) == 0);
        if (api_.nm_agent_is_balancing) {
            outDebug.isBalancing = (api_.nm_agent_is_balancing(inst.agent) != 0);
        }
        if (api_.nm_agent_has_fallen) {
            outDebug.hasFallen = (api_.nm_agent_has_fallen(inst.agent) != 0);
        }

        if (api_.nm_agent_get_com) {
            float cPos[3] = {}, cVel[3] = {};
            if (api_.nm_agent_get_com(inst.agent, cPos, cVel) == 0) {
                outDebug.comPos = {cPos[0] * kMetersToHl, cPos[1] * kMetersToHl, cPos[2] * kMetersToHl};
                outDebug.comVel = {cVel[0] * kMetersToHl, cVel[1] * kMetersToHl, cVel[2] * kMetersToHl};
            }
        }

        std::vector<Vec3> partPosHl(static_cast<size_t>(partCount));
        std::vector<Quat> partRot(static_cast<size_t>(partCount));
        std::vector<float> partSpeedHl(static_cast<size_t>(partCount), 0.0f);
        std::vector<float> jointRatio(static_cast<size_t>(partCount), 0.0f);
        std::vector<bool> partContact(static_cast<size_t>(partCount), false);

        for (int32_t k = 0; k < partCount; ++k) {
            float pM[3] = {}, q[4] = {0, 0, 0, 1};
            if (api_.nm_agent_get_part_transform(inst.agent, k, pM, q) == 0) {
                partPosHl[k] = {pM[0] * kMetersToHl, pM[1] * kMetersToHl, pM[2] * kMetersToHl};
                partRot[k] = QuatNormalize({q[0], q[1], q[2], q[3]});
            }
            if (api_.nm_agent_get_part_velocity) {
                float vM[3] = {}, w[3] = {};
                if (api_.nm_agent_get_part_velocity(inst.agent, k, vM, w) == 0) {
                    const float spdHl = Length(Vec3{vM[0], vM[1], vM[2]}) * kMetersToHl;
                    partSpeedHl[k] = spdHl;
                    if (spdHl > outDebug.maxPartSpeed) {
                        outDebug.maxPartSpeed = spdHl;
                        outDebug.fastestPartIndex = k;
                    }
                }
            }
            if (api_.nm_agent_get_joint_angle && k > 0) {
                const float r = api_.nm_agent_get_joint_angle(inst.agent, k, nullptr);
                jointRatio[k] = r;
                if (r > outDebug.maxJointRatio) {
                    outDebug.maxJointRatio = r;
                    outDebug.worstJointIndex = k;
                }
            }
            if (api_.nm_agent_get_part_contact) {
                if (api_.nm_agent_get_part_contact(inst.agent, k) != 0) {
                    partContact[k] = true;
                    outDebug.touchingParts++;
                }
            }
        }

        if (!api_.nm_agent_get_com) {
            outDebug.comPos = partPosHl[0];
        }

        outDebug.lines.reserve(static_cast<size_t>(partCount) + 16);

        // 20 parent->child Euphoria skeleton links
        for (int32_t k = 1; k < partCount; ++k) {
            const int32_t par = skel.nmParts[k].parent;
            if (par < 0 || par >= partCount) continue;
            const bool severed = (api_.nm_agent_is_severed(inst.agent, k) != 0);
            const bool flagged = severed || (jointRatio[k] > 1.0f) || (partSpeedHl[k] > 10.0f * kMetersToHl);

            RagdollDebugLine line{};
            line.start = partPosHl[par];
            line.end = partPosHl[k];
            if (outDebug.isAsleep) {
                line.r = 90; line.g = 140; line.b = 180; line.widthTenths = 8;
                line.kind = DebugLineKind::BoneAsleep;
            } else if (flagged) {
                line.r = 255; line.g = 55; line.b = 55; line.widthTenths = 12;
                line.kind = DebugLineKind::BoneLimit;
            } else {
                line.r = 40; line.g = 255; line.b = 90; line.widthTenths = 10;
                line.kind = DebugLineKind::BoneNormal;
            }
            outDebug.lines.push_back(line);
        }

        // Head & foot capsule tip indicators
        auto addTipLine = [&](int32_t k, const Vec3& localDir) {
            if (k < 0 || k >= partCount) return;
            Mat3x4 m;
            QuaternionMatrix(partRot[k], m);
            const float lenHl = (skel.nmParts[k].half + skel.nmParts[k].radius) * kMetersToHl;
            const Vec3 axisW = TransformVector(m, localDir);
            RagdollDebugLine line{};
            line.start = partPosHl[k];
            line.end = partPosHl[k] + axisW * std::max(lenHl, 4.0f);
            if (outDebug.isAsleep) {
                line.r = 90; line.g = 140; line.b = 180; line.widthTenths = 8;
                line.kind = DebugLineKind::BoneAsleep;
            } else {
                line.r = 40; line.g = 255; line.b = 90; line.widthTenths = 10;
                line.kind = DebugLineKind::BoneNormal;
            }
            outDebug.lines.push_back(line);
        };
        if (partCount > 12 && LengthSq(partPosHl[12] - partPosHl[11]) > 1e-3f) {
            const float headLenHl = (skel.nmParts[12].half + skel.nmParts[12].radius) * kMetersToHl;
            const Vec3 crownDir = Normalize(partPosHl[12] - partPosHl[11]);
            RagdollDebugLine headLine{};
            headLine.start = partPosHl[12];
            headLine.end = partPosHl[12] + crownDir * std::max(headLenHl, 4.0f);
            if (outDebug.isAsleep) {
                headLine.r = 90; headLine.g = 140; headLine.b = 180; headLine.widthTenths = 8;
                headLine.kind = DebugLineKind::BoneAsleep;
            } else {
                headLine.r = 40; headLine.g = 255; headLine.b = 90; headLine.widthTenths = 10;
                headLine.kind = DebugLineKind::BoneNormal;
            }
            outDebug.lines.push_back(headLine);
        } else {
            addTipLine(12, {0.0f, 1.0f, 0.0f}); // Head crown fallback
        }
        addTipLine(3, {0.0f, 1.0f, 0.0f});  // Left foot
        addTipLine(6, {0.0f, 1.0f, 0.0f});  // Right foot

        // Yellow ground/world contact ticks on touching parts (limit to 8 for beam budget)
        int contactLines = 0;
        for (int32_t k = 0; k < partCount && contactLines < 8; ++k) {
            if (!partContact[k]) continue;
            const float radHl = skel.nmParts[k].radius * kMetersToHl;
            RagdollDebugLine line{};
            line.start = partPosHl[k];
            line.end = partPosHl[k] - Vec3{0.0f, 0.0f, radHl + 3.0f};
            line.r = 255; line.g = 230; line.b = 40; line.widthTenths = 12;
            line.kind = DebugLineKind::Contact;
            outDebug.lines.push_back(line);
            contactLines++;
        }

        // Cyan Center-of-Mass velocity vector
        if (Length(outDebug.comVel) > 12.0f) {
            RagdollDebugLine velLine{};
            velLine.start = outDebug.comPos;
            velLine.end = outDebug.comPos + outDebug.comVel * 0.25f;
            velLine.r = 0; velLine.g = 220; velLine.b = 255; velLine.widthTenths = 12;
            velLine.kind = DebugLineKind::Velocity;
            outDebug.lines.push_back(velLine);
        }

        // Magenta impulse vector (visible for 2.5s after hit / corpse shot)
        if (inst.elapsedSec - inst.lastImpulseTimeSec <= 2.5f && inst.lastImpulseNs > 0.1f) {
            const float halfLen = std::clamp(inst.lastImpulseNs * 0.45f, 6.0f, 40.0f);
            RagdollDebugLine impLine{};
            impLine.start = inst.lastHitPosHl - inst.lastImpulseDir * halfLen;
            impLine.end = inst.lastHitPosHl + inst.lastImpulseDir * halfLen;
            impLine.r = 255; impLine.g = 50; impLine.b = 220; impLine.widthTenths = 14;
            impLine.kind = DebugLineKind::Impulse;
            outDebug.lines.push_back(impLine);
        }

        // Optional White links from the 11 CS 1.6 visual submodel origins to their mapped NM parts
        if (includeSubmodelLinks) {
            RagdollPoseSnapshot snap;
            if (GetRagdollPose(ragdollId, snap) && snap.valid) {
                for (int32_t p = 0; p < kRagdollPartCount; ++p) {
                    const int32_t nmIdx = skel.partToNmPart[p];
                    if (nmIdx < 0 || nmIdx >= partCount) continue;
                    RagdollDebugLine subLine{};
                    subLine.start = snap.parts[p].origin;
                    subLine.end = partPosHl[nmIdx];
                    subLine.r = 230; subLine.g = 230; subLine.b = 255; subLine.widthTenths = 6;
                    subLine.kind = DebugLineKind::SubmodelLink;
                    outDebug.lines.push_back(subLine);
                }
            }
        }

        return true;
    }

    bool RaycastImpulse(
        const Vec3& from,
        const Vec3& to,
        float impulseMag,
        Vec3* outHitPos,
        int32_t* outHitRagdollId) override {
        if (!available_ || !world_ || ragdolls_.empty()) return false;

        const float fromM[3] = {from.x * kHlToMeters, from.y * kHlToMeters, from.z * kHlToMeters};
        const float toM[3] = {to.x * kHlToMeters, to.y * kHlToMeters, to.z * kHlToMeters};
        const Vec3 dir = Normalize(to - from);
        const float dirArr[3] = {dir.x, dir.y, dir.z};

        float bestDistSq = 1e18f;
        int32_t bestId = -1;
        int32_t bestPart = -1;
        float bestHitM[3] = {};

        for (auto& [id, inst] : ragdolls_) {
            float hitPt[3] = {}, hitN[3] = {};
            const int32_t part = api_.nm_agent_raycast(inst->agent, fromM, toM, hitPt, hitN);
            if (part >= 0) {
                const float dx = hitPt[0] - fromM[0];
                const float dy = hitPt[1] - fromM[1];
                const float dz = hitPt[2] - fromM[2];
                const float d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < bestDistSq) {
                    bestDistSq = d2;
                    bestId = id;
                    bestPart = part;
                    std::memcpy(bestHitM, hitPt, sizeof(bestHitM));
                }
            }
        }

        if (bestId < 0) return false;
        auto& inst = *ragdolls_[bestId];
        // Scale HL impulse into realistic Newton-seconds for Euphoria (~15..65 Ns)
        const float ns = std::clamp(impulseMag * 0.22f, 12.0f, 75.0f);
        const float impM[3] = {dir.x * ns, dir.y * ns, dir.z * ns};
        if (api_.nm_agent_apply_impulse && bestPart >= 0) {
            api_.nm_agent_apply_impulse(inst.agent, bestPart, bestHitM, impM);
        } else {
            api_.nm_agent_apply_push(inst.agent, bestHitM, impM);
        }
        inst.lastHitPosHl = {bestHitM[0] * kMetersToHl, bestHitM[1] * kMetersToHl, bestHitM[2] * kMetersToHl};
        inst.lastImpulseDir = dir;
        inst.lastImpulseNs = ns;
        inst.lastImpulseTimeSec = inst.elapsedSec;
        if (!inst.relaxed) {
            api_.nm_agent_task_shot_force(inst.agent, world_, "POWERFUL_WEAPON", bestPart, bestHitM, dirArr, 30.0f, 200.0f);
        }

        if (outHitPos) {
            *outHitPos = {bestHitM[0] * kMetersToHl, bestHitM[1] * kMetersToHl, bestHitM[2] * kMetersToHl};
        }
        if (outHitRagdollId) *outHitRagdollId = bestId;
        return true;
    }

private:
    int32_t ResolveWeaponId(float damage) const {
        const char* name = "rifle";
        if (damage >= 85.0f) name = "shotgun";
        else if (damage <= 25.0f) name = "smg";
        else if (damage <= 36.0f) name = "pistol";
        int32_t idx = api_.nm_weapon_find(name);
        return (idx >= 0) ? idx : 0;
    }

    void Init(const DeliriumConfig& cfg) {
        std::vector<std::string> candidates;
        if (!cfg.libraryPath.empty()) {
            candidates.push_back(cfg.libraryPath);
        }
        const std::filesystem::path selfDir = GetCurrentModuleDir();
#ifdef _WIN32
        if (!selfDir.empty()) {
            candidates.push_back((selfDir / "delirium_physics.dll").string());
            if (selfDir.has_parent_path()) {
                candidates.push_back((selfDir.parent_path() / "delirium_physics.dll").string());
            }
        }
        candidates.push_back("delirium_physics.dll");
        candidates.push_back("cstrike/addons/ragdolls/delirium_physics.dll");
        candidates.push_back("addons/ragdolls/delirium_physics.dll");
        candidates.push_back("z:/ragdolls/external/Open-Delirium-PlusPlus/target/i686-pc-windows-msvc/release/delirium_physics.dll");
#else
        if (!selfDir.empty()) {
            candidates.push_back((selfDir / "libdelirium_physics.so").string());
            if (selfDir.has_parent_path()) {
                candidates.push_back((selfDir.parent_path() / "libdelirium_physics.so").string());
            }
        }
        candidates.push_back("./libdelirium_physics.so");
        candidates.push_back("cstrike/addons/ragdolls/libdelirium_physics.so");
        candidates.push_back("addons/ragdolls/libdelirium_physics.so");
        candidates.push_back("libdelirium_physics.so");
#endif

        for (const auto& c : candidates) {
            if (api_.LoadFrom(c)) {
                loadedLibPath_ = c;
                break;
            }
        }
        if (!api_.handle) {
            statusMsg_ = "Could not load delirium_physics shared library";
            return;
        }

        // Prefer Open-Delirium++ standalone hybrid path (zero GTAIV.exe required!)
        if (api_.nm_unlock_own && api_.nm_own_character) {
            isHybridStandalone_ = true;

            std::string customNumbers;
            bool hasCustomNumbers = false;
            if (!cfg.arenaDataDir.empty()) {
                hasCustomNumbers = ReadTextFile(std::filesystem::path(cfg.arenaDataDir) / "numbers-1096.txt", customNumbers);
            }
            const int32_t unlockRc = api_.nm_unlock_own(hasCustomNumbers ? customNumbers.c_str() : nullptr);
            if (unlockRc < 0) {
                statusMsg_ = "nm_unlock_own failed: " + api_.LastError();
                return;
            }

            std::string charJson;
            if (!cfg.arenaDataDir.empty()) {
                ReadTextFile(std::filesystem::path(cfg.arenaDataDir) / "character.json", charJson);
            }
            if (charJson.empty()) {
                std::vector<char> buf(128 * 1024, 0);
                const int32_t n = api_.nm_own_character(buf.data(), static_cast<int32_t>(buf.size()));
                if (n <= 0) {
                    statusMsg_ = "nm_own_character failed: " + api_.LastError();
                    return;
                }
                charJson.assign(buf.data(), static_cast<size_t>(std::min<int32_t>(n, static_cast<int32_t>(buf.size() - 1))));
            }

            if (api_.nm_init_character(charJson.c_str()) < 0) {
                statusMsg_ = "nm_init_character failed: " + api_.LastError();
                return;
            }
            baseBuild_ = api_.nm_build_from_character(charJson.c_str());
            if (!baseBuild_) {
                statusMsg_ = "nm_build_from_character failed: " + api_.LastError();
                return;
            }
        } else {
            // Legacy upstream PVCPC Delirium path (requires GTAIV.exe + exported files)
            isHybridStandalone_ = false;
            if (!api_.nm_unlock || cfg.gtaivExePath.empty()) {
                statusMsg_ = "Non-hybrid delirium_physics loaded, but gtaivExePath is empty";
                return;
            }
            if (api_.nm_unlock(cfg.gtaivExePath.c_str()) < 0) {
                statusMsg_ = "nm_unlock failed: " + api_.LastError();
                return;
            }
            const std::filesystem::path dataDir(cfg.legacyDataDir);
            if (api_.nm_init && api_.nm_init((dataDir / "character.xrt").string().c_str()) < 0) {
                statusMsg_ = "nm_init(character.xrt) failed: " + api_.LastError();
                return;
            }
            if (api_.nm_load_task_params) {
                api_.nm_load_task_params((dataDir / "taskparams.txt").string().c_str());
            }
            if (api_.nm_build_load) {
                baseBuild_ = api_.nm_build_load((dataDir / "build.txt").string().c_str());
            }
            if (!baseBuild_) {
                statusMsg_ = "nm_build_load(build.txt) failed: " + api_.LastError();
                return;
            }
        }

        api_.nm_weapons_parse(nullptr);
        if (api_.nm_set_carry_pushes) {
            // CRITICAL: shift pending impulses whenever Ragdoll::begin/recentre moves Ragdoll::o!
            api_.nm_set_carry_pushes(1);
        }
        if (api_.nm_set_headshot_kills) {
            api_.nm_set_headshot_kills(1);
        }

        world_ = api_.nm_world_create();
        if (!world_) {
            statusMsg_ = "nm_world_create failed";
            return;
        }

        available_ = true;
        statusMsg_ = "OK";
    }

    DeliriumDynApi api_;
    std::string loadedLibPath_;
    std::string statusMsg_;
    bool available_ = false;
    bool isHybridStandalone_ = false;

    NmBuild* baseBuild_ = nullptr;
    NmWorld* world_ = nullptr;
    float accumDt_ = 0.0f;

    std::vector<DeliriumSkeleton> skeletons_;
    std::unordered_map<int32_t, std::unique_ptr<DeliriumRagdollInstance>> ragdolls_;
    int32_t nextRagdollId_ = 1;
};

} // namespace

std::unique_ptr<IRagdollBackend> CreateDeliriumBackend(const DeliriumConfig& cfg) {
    return std::make_unique<DeliriumRagdollBackend>(cfg);
}

} // namespace ragdoll
