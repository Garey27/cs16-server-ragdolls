#pragma once

#include "ragdoll_core/bsp_extractor.h"
#include "ragdoll_core/types.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ragdoll {

enum class PhysicsMode : int32_t {
    Off = 0,
    Bullet = 1,
    Delirium = 2
};

struct DeliriumConfig {
    // Optional explicit path to delirium_physics.dll / libdelirium_physics.so
    std::string libraryPath;
    // Optional path to Open-Delirium++ SDK/arena-data (numbers-1096.txt + character.json).
    // When empty or missing, Open-Delirium++ hybrid build uses its built-in embedded profile (0 external files!).
    std::string arenaDataDir;
    // Optional legacy path to GTAIV.exe if loading upstream PVCPC delirium_physics.dll
    std::string gtaivExePath;
    // Optional directory containing character.xrt / build.txt / taskparams.txt for legacy upstream DLL
    std::string legacyDataDir;
};

class IRagdollBackend {
public:
    virtual ~IRagdollBackend() = default;

    virtual bool IsAvailable() const = 0;
    virtual const char* BackendName() const = 0;
    virtual std::string StatusSummary() const = 0;

    virtual void ResetWorld() = 0;
    virtual bool SetWorldMesh(const BspCollisionMesh& mesh) = 0;
    virtual void SetDynamicBoxes(const DynamicCollisionBox* boxes, int32_t count) = 0;

    virtual int32_t RegisterSkeleton(const SlicedModelMeta& meta) = 0;
    virtual int32_t SpawnRagdoll(
        int32_t skeletonId,
        const std::vector<Mat3x4>& nowBones,
        const std::vector<Mat3x4>& prevBones,
        float poseDt,
        const RagdollHitInfo& hit) = 0;
    virtual void DestroyRagdoll(int32_t ragdollId) = 0;
    virtual void ClearAllRagdolls() = 0;

    virtual void Step(float dt) = 0;
    virtual bool GetRagdollPose(int32_t ragdollId, RagdollPoseSnapshot& outPose) const = 0;
    virtual bool GetRagdollDebugInfo(
        int32_t ragdollId,
        RagdollDebugInfo& outDebug,
        bool includeSubmodelLinks = false) const = 0;
    virtual bool RaycastImpulse(
        const Vec3& from,
        const Vec3& to,
        float impulseMag,
        Vec3* outHitPos = nullptr,
        int32_t* outHitRagdollId = nullptr) = 0;
};

std::unique_ptr<IRagdollBackend> CreateBulletBackend();
std::unique_ptr<IRagdollBackend> CreateDeliriumBackend(const DeliriumConfig& cfg);

struct ActiveRagdollHandle {
    int32_t handle = -1;
    PhysicsMode backendMode = PhysicsMode::Off;
    int32_t backendRagdollId = -1;
};

class RagdollManager {
public:
    RagdollManager();
    ~RagdollManager();

    bool InitDelirium(const DeliriumConfig& cfg);

    void SetRequestedMode(PhysicsMode mode);
    PhysicsMode RequestedMode() const { return requestedMode_; }
    PhysicsMode EffectiveMode() const;

    void SetMaxActiveRagdolls(int32_t maxCount);
    int32_t MaxActiveRagdolls() const { return maxActive_; }

    bool IsDeliriumAvailable() const;
    std::string StatusSummary() const;

    void ResetWorld();
    bool SetWorldMesh(const BspCollisionMesh& mesh);
    void SetDynamicBoxes(const DynamicCollisionBox* boxes, int32_t count);

    int32_t RegisterSkeleton(const SlicedModelMeta& meta);
    const SlicedModelMeta* GetSkeletonMeta(int32_t skeletonId) const;

    // Spawns a ragdoll using the active backend; returns handle >= 1, or -1 on failure.
    // If maxActive_ is exceeded, evicts the oldest ragdoll and optionally writes its handle to outEvictedHandle.
    int32_t SpawnRagdoll(
        int32_t skeletonId,
        const std::vector<Mat3x4>& nowBones,
        const std::vector<Mat3x4>& prevBones,
        float poseDt,
        const RagdollHitInfo& hit,
        int32_t* outEvictedHandle = nullptr);

    void DestroyRagdoll(int32_t handle);
    void ClearAllRagdolls();

    void Step(float dt);
    bool GetRagdollPose(int32_t handle, RagdollPoseSnapshot& outPose) const;
    bool GetRagdollDebugInfo(
        int32_t handle,
        RagdollDebugInfo& outDebug,
        bool includeSubmodelLinks = false) const;
    bool RaycastImpulse(
        const Vec3& from,
        const Vec3& to,
        float impulseMag,
        Vec3* outHitPos = nullptr,
        int32_t* outHitHandle = nullptr);

    int32_t ActiveCount() const { return static_cast<int32_t>(active_.size()); }

private:
    struct Entry {
        int32_t handle = -1;
        PhysicsMode mode = PhysicsMode::Bullet;
        int32_t backendId = -1;
    };

    std::unique_ptr<IRagdollBackend> bullet_;
    std::unique_ptr<IRagdollBackend> delirium_;
    PhysicsMode requestedMode_ = PhysicsMode::Delirium;
    int32_t maxActive_ = 8;
    int32_t nextHandle_ = 1;

    BspCollisionMesh cachedWorldMesh_;
    bool hasWorldMesh_ = false;
    std::vector<SlicedModelMeta> skeletons_;
    std::vector<int32_t> bulletSkelIds_;
    std::vector<int32_t> deliriumSkelIds_;
    std::vector<Entry> active_;
};

} // namespace ragdoll
