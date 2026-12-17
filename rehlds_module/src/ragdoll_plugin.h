#pragma once

#include "sdk_includes.h"
#include "ragdoll_core/mdl_slicer.h"
#include "ragdoll_core/physics_backend.h"

#include <array>
#include <deque>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ragdoll_mm {

class RagdollServerPlugin {
public:
    static RagdollServerPlugin& Instance();

    void OnMetaAttach();
    void OnMetaDetach();

    // Engine & DLL hooks
    int OnPrecacheModel(const char* modelPath);
    void OnServerActivatePre(edict_t* pEdictList, int edictCount, int clientMax);
    void OnServerActivatePost(edict_t* pEdictList, int edictCount, int clientMax);
    void OnServerDeactivate();
    void OnStartFrame();
    int OnAddToFullPackPost(
        entity_state_t* state,
        int e,
        edict_t* ent,
        edict_t* host,
        int hostflags,
        int player,
        unsigned char* pSet);
    void OnTraceLinePost(
        const float* v1,
        const float* v2,
        int fNoMonsters,
        edict_t* pentToSkip,
        TraceResult* ptr);
    bool OnMessageBeginPre(int msgDest, int msgType, const float* pOrigin, edict_t* ed);

    // Console commands
    void CmdStatus();
    void CmdDebugDump();

    // ReGameDLL hook handlers (invoked from static trampolines)
    void HandlePlayerTraceAttack(CBasePlayer* victim, entvars_t* pevAttacker, float flDamage, Vector& vecDir, TraceResult* ptr, int bitsDamageType);
    void HandlePlayerTakeDamage(CBasePlayer* victim, entvars_t* pevInflictor, entvars_t* pevAttacker, float flDamage, int bitsDamageType);
    void HandlePlayerKilledPre(CBasePlayer* victim, entvars_t* pevAttacker, int iGib);
    void HandlePlayerKilledPost(CBasePlayer* victim, entvars_t* pevAttacker, int iGib);
    void HandleRoundRestart();

private:
    RagdollServerPlugin() = default;

    struct SlicedSkinEntry {
        std::string skinKey;           // lowercase skin name e.g. "leet"
        std::string sourcePath;        // "models/player/leet/leet.mdl"
        std::string slicedRelPath;     // "models/ragdolls/leet_a1b2c3d4.mdl"
        int32_t slicedModelIndex = 0;
        int32_t skeletonId = -1;
        ragdoll::SlicedModelMeta meta;
    };

    struct LastHitRecord {
        ragdoll::Vec3 hitPos{};
        ragdoll::Vec3 shotDir{};
        ragdoll::Vec3 attackerOrigin{};
        int32_t hitgroup = 0;
        int32_t weaponId = 0;
        int32_t pelletCount = 1;
        int32_t numStoredPellets = 0;
        std::array<ragdoll::RagdollHitInfo::PelletHit, 8> pellets{};
        float primaryPelletDamage = 0.0f;
        float damage = 50.0f;
        int32_t damageBits = 0;
        float timestamp = -100.0f;
    };

    struct PendingDeathPose {
        bool valid = false;
        std::string skinKey;
        std::vector<ragdoll::Mat3x4> nowBones;
        std::vector<ragdoll::Mat3x4> prevBones;
        ragdoll::RagdollHitInfo hit{};
        int32_t playerSkin = 0;
    };

    struct ActiveCorpse {
        int32_t handle = -1;
        float spawnTime = 0.0f;
        float lifetime = 30.0f;
        int32_t ticksAlive = 0;
        bool wasAsleep = false;
        std::array<edict_t*, ragdoll::kRagdollPartCount> limbEdicts{};
    };

    void InitReApis();
    void RegisterCvarsAndCommands();
    void InitOrReloadDelirium();
    void SliceAndPrecacheCandidate(const std::string& relMdlPath, const std::string& gamedir);
    void LoadWorldCollisionFromBsp(edict_t* pEdictList, int edictCount);
    void SyncCvarSettings();

    bool CapturePlayerBones(
        CBasePlayer* victim,
        edict_t* playerEdict,
        const SlicedSkinEntry& skinEntry,
        std::vector<ragdoll::Mat3x4>& outNow,
        std::vector<ragdoll::Mat3x4>& outPrev);

    void SpawnCorpseEntities(const PendingDeathPose& death, const SlicedSkinEntry& skinEntry);
    void DestroyCorpseByHandle(int32_t handle);
    void ClearAllCorpses();
    void EmitDebugOverlayAndLogs(float now);
    void BroadcastConsoleLine(const char* line);
    edict_t* AcquireLimbEdict();
    void ReleaseLimbEdict(edict_t* ed);

    static std::string ExtractSkinKeyFromPath(const std::string& relPath);
    static std::string ToLowerStr(std::string s);

    IRehldsApi* rehldsApi_ = nullptr;
    IReGameApi* regameApi_ = nullptr;
    bool hooksInstalled_ = false;

    ragdoll::RagdollManager manager_;
    bool deliriumInitialized_ = false;
    std::string lastDeliriumDll_;
    std::string lastArenaDir_;

    int gmsgClCorpse_ = 0;
    int bloodSpriteModel_ = 0;
    int bloodSprayModel_ = 0;
    int laserSpriteModel_ = 0;
    float nextDebugDrawTime_ = 0.0f;
    float nextDebugLogTime_ = 0.0f;
    bool mapActive_ = false;
    bool inOwnPrecache_ = false;

    std::vector<std::string> precachedModelPaths_;
    std::unordered_set<std::string> precachedModelSet_;
    std::deque<std::string> persistentPrecacheStrings_; // keeps char* alive for HLDS model_precache!
    std::unordered_map<std::string, SlicedSkinEntry> slicedSkins_;

    std::array<LastHitRecord, 33> lastHits_{};
    std::array<PendingDeathPose, 33> pendingDeaths_{};

    struct PooledLimbEdict {
        edict_t* ed = nullptr;
        float readyTime = 0.0f;
    };

    std::vector<ActiveCorpse> corpses_;
    std::deque<PooledLimbEdict> freeLimbPool_;
    std::unordered_set<edict_t*> activeLimbSet_;
};

} // namespace ragdoll_mm
