#include "ragdoll_plugin.h"
#include "ragdoll_core/bsp_extractor.h"
#include "ragdoll_core/math_utils.h"
#include "ragdoll_core/studio_format.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>

#ifdef _WIN32
#include <windows.h>
#else
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#endif

extern enginefuncs_t g_engfuncs;
extern globalvars_t* gpGlobals;
extern plugin_info_t Plugin_info;
extern gamedll_funcs_t* gpGamedllFuncs;
extern mutil_funcs_t* gpMetaUtilFuncs;

namespace ragdoll_mm {

namespace {

cvar_t g_cvRagdollMode = {"sv_ragdoll_mode", "2", FCVAR_SERVER};
cvar_t g_cvRagdollMax = {"sv_ragdoll_max", "8", FCVAR_SERVER};
cvar_t g_cvRagdollLifetime = {"sv_ragdoll_lifetime", "30", FCVAR_SERVER};
cvar_t g_cvRagdollImpulse = {"sv_ragdoll_impulse", "1.0", FCVAR_SERVER};
cvar_t g_cvRagdollEuphoriaMs = {"sv_ragdoll_euphoria_ms", "2000", FCVAR_SERVER};
cvar_t g_cvRagdollSever = {"sv_ragdoll_sever", "0", FCVAR_SERVER};
cvar_t g_cvRagdollDebug = {"sv_ragdoll_debug", "0", FCVAR_SERVER};
cvar_t g_cvDeliriumDll = {"sv_ragdoll_delirium_dll", "", FCVAR_SERVER};
cvar_t g_cvArenaDir = {"sv_ragdoll_arena_dir", "", FCVAR_SERVER};
cvar_t g_cvGtaivPath = {"sv_ragdoll_gtaiv_path", "", FCVAR_SERVER};

cvar_t* g_pMode = nullptr;
cvar_t* g_pMax = nullptr;
cvar_t* g_pLifetime = nullptr;
cvar_t* g_pImpulse = nullptr;
cvar_t* g_pEuphoriaMs = nullptr;
cvar_t* g_pSever = nullptr;
cvar_t* g_pDebug = nullptr;
cvar_t* g_pDeliriumDll = nullptr;
cvar_t* g_pArenaDir = nullptr;
cvar_t* g_pGtaivPath = nullptr;

using CreateInterfaceFn = void* (*)(const char* name, int* returnCode);

CreateInterfaceFn FindModuleFactory(const char* const* moduleNames) {
    for (int i = 0; moduleNames[i]; ++i) {
        if (!moduleNames[i][0]) continue;
#ifdef _WIN32
        HMODULE mod = GetModuleHandleA(moduleNames[i]);
        if (mod) {
            auto fn = reinterpret_cast<CreateInterfaceFn>(GetProcAddress(mod, "CreateInterface"));
            if (fn) return fn;
        }
#else
        void* mod = dlopen(moduleNames[i], RTLD_NOW | RTLD_NOLOAD);
        if (mod) {
            auto fn = reinterpret_cast<CreateInterfaceFn>(dlsym(mod, "CreateInterface"));
            dlclose(mod);
            if (fn) return fn;
        }
#endif
    }
    return nullptr;
}

CreateInterfaceFn FindFactoryFromAddress(const void* symAddr) {
#ifdef _WIN32
    (void)symAddr;
    return nullptr;
#else
    if (!symAddr) return nullptr;
    Dl_info info{};
    if (dladdr(symAddr, &info) != 0 && info.dli_fname && info.dli_fname[0]) {
        const char* names[2] = {info.dli_fname, nullptr};
        return FindModuleFactory(names);
    }
    return nullptr;
#endif
}

void ServerCmd_RagdollStatus() {
    RagdollServerPlugin::Instance().CmdStatus();
}

void ServerCmd_RagdollDebug() {
    RagdollServerPlugin::Instance().CmdDebugDump();
}

// ReGameDLL Hookchain trampolines
void Hook_CBasePlayer_TraceAttack(
    IReGameHook_CBasePlayer_TraceAttack* chain,
    CBasePlayer* pThis,
    entvars_t* pevAttacker,
    float flDamage,
    Vector& vecDir,
    TraceResult* ptr,
    int bitsDamageType) {
    RagdollServerPlugin::Instance().HandlePlayerTraceAttack(pThis, pevAttacker, flDamage, vecDir, ptr, bitsDamageType);
    chain->callNext(pThis, pevAttacker, flDamage, vecDir, ptr, bitsDamageType);
}

BOOL Hook_CBasePlayer_TakeDamage(
    IReGameHook_CBasePlayer_TakeDamage* chain,
    CBasePlayer* pThis,
    entvars_t* pevInflictor,
    entvars_t* pevAttacker,
    float& flDamage,
    int bitsDamageType) {
    RagdollServerPlugin::Instance().HandlePlayerTakeDamage(pThis, pevInflictor, pevAttacker, flDamage, bitsDamageType);
    return chain->callNext(pThis, pevInflictor, pevAttacker, flDamage, bitsDamageType);
}

void Hook_CBasePlayer_Killed(
    IReGameHook_CBasePlayer_Killed* chain,
    CBasePlayer* pThis,
    entvars_t* pevAttacker,
    int iGib) {
    RagdollServerPlugin::Instance().HandlePlayerKilledPre(pThis, pevAttacker, iGib);
    chain->callNext(pThis, pevAttacker, iGib);
    RagdollServerPlugin::Instance().HandlePlayerKilledPost(pThis, pevAttacker, iGib);
}

void Hook_CSGameRules_RestartRound(IReGameHook_CSGameRules_RestartRound* chain) {
    RagdollServerPlugin::Instance().HandleRoundRestart();
    chain->callNext();
}

constexpr int kExplosionDamageMask = DMG_BLAST | (1 << 24); // DMG_BLAST | DMG_EXPLOSION (CS 1.6 HE grenade)

int32_t GetPlayerWeaponIdFromEdict(edict_t* ed) {
    if (!ed || ed->free || !gpGlobals) return 0;
    const int idx = g_engfuncs.pfnIndexOfEdict(ed);
    if (idx < 1 || idx > gpGlobals->maxClients) return 0;
    CBasePlayer* pl = static_cast<CBasePlayer*>(GET_PRIVATE(ed));
    if (!pl || !pl->m_pActiveItem) return 0;
    return pl->m_pActiveItem->m_iId;
}

int32_t GetAttackerWeaponId(entvars_t* pevAttacker) {
    if (!pevAttacker) return 0;
    return GetPlayerWeaponIdFromEdict(ENT(pevAttacker));
}

float GetCorpseShotBaseImpulse(int32_t weaponId) {
    switch (weaponId) {
        case ragdoll::kWpnAwp:
            return 340.0f;
        case ragdoll::kWpnM3:
        case ragdoll::kWpnXm1014:
            return 280.0f;
        case ragdoll::kWpnDeagle:
        case ragdoll::kWpnScout:
        case ragdoll::kWpnSg550:
        case ragdoll::kWpnG3Sg1:
        case ragdoll::kWpnM249:
            return 240.0f;
        case ragdoll::kWpnAk47:
        case ragdoll::kWpnM4A1:
        case ragdoll::kWpnAug:
        case ragdoll::kWpnSg552:
        case ragdoll::kWpnFamas:
        case ragdoll::kWpnGalil:
            return 190.0f;
        case ragdoll::kWpnKnife:
        case ragdoll::kWpnGlock:
        case ragdoll::kWpnGlock18:
        case ragdoll::kWpnTmp:
        case ragdoll::kWpnMac10:
        case ragdoll::kWpnElite:
        case ragdoll::kWpnFiveSeven:
            return 105.0f;
        default:
            return 145.0f;
    }
}

constexpr const char* kStandardCsPlayerModels[] = {
    "models/player/leet/leet.mdl",
    "models/player/gign/gign.mdl",
    "models/player/vip/vip.mdl",
    "models/player/gsg9/gsg9.mdl",
    "models/player/guerilla/guerilla.mdl",
    "models/player/arctic/arctic.mdl",
    "models/player/sas/sas.mdl",
    "models/player/terror/terror.mdl",
    "models/player/urban/urban.mdl",
    "models/player/spetsnaz/spetsnaz.mdl",
    "models/player/militia/militia.mdl"
};

} // namespace

RagdollServerPlugin& RagdollServerPlugin::Instance() {
    static RagdollServerPlugin inst;
    return inst;
}

std::string RagdollServerPlugin::ToLowerStr(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string RagdollServerPlugin::ExtractSkinKeyFromPath(const std::string& relPath) {
    std::filesystem::path p(relPath);
    return ToLowerStr(p.stem().string());
}

void RagdollServerPlugin::RegisterCvarsAndCommands() {
    g_engfuncs.pfnCVarRegister(&g_cvRagdollMode);
    g_engfuncs.pfnCVarRegister(&g_cvRagdollMax);
    g_engfuncs.pfnCVarRegister(&g_cvRagdollLifetime);
    g_engfuncs.pfnCVarRegister(&g_cvRagdollImpulse);
    g_engfuncs.pfnCVarRegister(&g_cvRagdollEuphoriaMs);
    g_engfuncs.pfnCVarRegister(&g_cvRagdollSever);
    g_engfuncs.pfnCVarRegister(&g_cvRagdollDebug);
    g_engfuncs.pfnCVarRegister(&g_cvDeliriumDll);
    g_engfuncs.pfnCVarRegister(&g_cvArenaDir);
    g_engfuncs.pfnCVarRegister(&g_cvGtaivPath);

    g_pMode = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_mode");
    g_pMax = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_max");
    g_pLifetime = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_lifetime");
    g_pImpulse = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_impulse");
    g_pEuphoriaMs = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_euphoria_ms");
    g_pSever = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_sever");
    g_pDebug = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_debug");
    g_pDeliriumDll = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_delirium_dll");
    g_pArenaDir = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_arena_dir");
    g_pGtaivPath = g_engfuncs.pfnCVarGetPointer("sv_ragdoll_gtaiv_path");

    g_engfuncs.pfnAddServerCommand(const_cast<char*>("ragdoll_status"), ServerCmd_RagdollStatus);
    g_engfuncs.pfnAddServerCommand(const_cast<char*>("ragdoll_debug"), ServerCmd_RagdollDebug);
}

void RagdollServerPlugin::InitReApis() {
#ifdef _WIN32
    static constexpr const char* kEngineMods[] = {"swds.dll", "hw.dll", nullptr};
    static constexpr const char* kGameMods[] = {"mp.dll", nullptr};
#else
    static constexpr const char* kEngineMods[] = {"./engine_i486.so", "engine_i486.so", nullptr};
    static constexpr const char* kGameMods[] = {"./cstrike/dlls/cs.so", "cstrike/dlls/cs.so", "cs.so", nullptr};
#endif

    CreateInterfaceFn engineFactory = FindModuleFactory(kEngineMods);
    if (!engineFactory) {
        engineFactory = FindFactoryFromAddress(reinterpret_cast<const void*>(g_engfuncs.pfnPrecacheModel));
    }
    if (engineFactory) {
        auto* api = static_cast<IRehldsApi*>(engineFactory(VREHLDS_HLDS_API_VERSION, nullptr));
        if (api && api->GetMajorVersion() == REHLDS_API_VERSION_MAJOR) {
            rehldsApi_ = api;
            g_engfuncs.pfnServerPrint("[Ragdolls] Attached to ReHLDS API\n");
        }
    }

    CreateInterfaceFn gameFactory = nullptr;
#ifndef _WIN32
    if (gpMetaUtilFuncs && gpMetaUtilFuncs->pfnGetGameInfo) {
        const char* realDllPath = gpMetaUtilFuncs->pfnGetGameInfo(&Plugin_info, GINFO_REALDLL_FULLPATH);
        if (realDllPath && realDllPath[0]) {
            const char* names[2] = {realDllPath, nullptr};
            gameFactory = FindModuleFactory(names);
        }
    }
    if (!gameFactory && gpGamedllFuncs && gpGamedllFuncs->dllapi_table) {
        gameFactory = FindFactoryFromAddress(reinterpret_cast<const void*>(gpGamedllFuncs->dllapi_table->pfnSpawn));
    }
#endif
    if (!gameFactory) {
        gameFactory = FindModuleFactory(kGameMods);
    }

    if (gameFactory) {
        auto* api = static_cast<IReGameApi*>(gameFactory(VRE_GAMEDLL_API_VERSION, nullptr));
        if (api && api->GetMajorVersion() == REGAMEDLL_API_VERSION_MAJOR) {
            regameApi_ = api;
            auto* hc = regameApi_->GetHookchains();
            hc->CBasePlayer_TraceAttack()->registerHook(Hook_CBasePlayer_TraceAttack);
            hc->CBasePlayer_TakeDamage()->registerHook(Hook_CBasePlayer_TakeDamage);
            hc->CBasePlayer_Killed()->registerHook(Hook_CBasePlayer_Killed);
            hc->CSGameRules_RestartRound()->registerHook(Hook_CSGameRules_RestartRound);
            hooksInstalled_ = true;
            g_engfuncs.pfnServerPrint("[Ragdolls] Attached to ReGameDLL_CS API hookchains\n");
        }
    }
}

void RagdollServerPlugin::InitOrReloadDelirium() {
    const std::string dllPath = (g_pDeliriumDll && g_pDeliriumDll->string) ? g_pDeliriumDll->string : "";
    const std::string arenaDir = (g_pArenaDir && g_pArenaDir->string) ? g_pArenaDir->string : "";
    if (deliriumInitialized_ && dllPath == lastDeliriumDll_ && arenaDir == lastArenaDir_) {
        return;
    }

    ragdoll::DeliriumConfig cfg;
    cfg.libraryPath = dllPath;
    cfg.arenaDataDir = arenaDir;
    cfg.gtaivExePath = (g_pGtaivPath && g_pGtaivPath->string) ? g_pGtaivPath->string : "";

    lastDeliriumDll_ = dllPath;
    lastArenaDir_ = arenaDir;
    deliriumInitialized_ = true;

    if (manager_.InitDelirium(cfg)) {
        g_engfuncs.pfnServerPrint("[Ragdolls] Open-Delirium++ Euphoria backend initialized (standalone no-game mode)\n");
    } else {
        g_engfuncs.pfnServerPrint("[Ragdolls] Delirium backend unavailable, using Bullet backend fallback\n");
    }
}

void RagdollServerPlugin::OnMetaAttach() {
    RegisterCvarsAndCommands();
    InitReApis();
    InitOrReloadDelirium();
}

void RagdollServerPlugin::OnMetaDetach() {
    ClearAllCorpses();
    manager_.ResetWorld();

    if (regameApi_ && hooksInstalled_) {
        auto* hc = regameApi_->GetHookchains();
        hc->CBasePlayer_TraceAttack()->unregisterHook(Hook_CBasePlayer_TraceAttack);
        hc->CBasePlayer_TakeDamage()->unregisterHook(Hook_CBasePlayer_TakeDamage);
        hc->CBasePlayer_Killed()->unregisterHook(Hook_CBasePlayer_Killed);
        hc->CSGameRules_RestartRound()->unregisterHook(Hook_CSGameRules_RestartRound);
        hooksInstalled_ = false;
    }
}

int RagdollServerPlugin::OnPrecacheModel(const char* modelPath) {
    if (!modelPath || inOwnPrecache_) return 0;

    std::string path(modelPath);
    if (path.size() >= 4) {
        const std::string low = ToLowerStr(path);
        if (low.size() >= 4 && low.compare(low.size() - 4, 4, ".mdl") == 0 &&
            low.find("models/ragdolls/") == std::string::npos) {
            if (precachedModelSet_.insert(low).second) {
                precachedModelPaths_.push_back(path);
            }
        }
    }
    return 0;
}

void RagdollServerPlugin::SliceAndPrecacheCandidate(const std::string& relMdlPath, const std::string& gamedir) {
    const std::string skinKey = ExtractSkinKeyFromPath(relMdlPath);
    if (skinKey.empty() || slicedSkins_.count(skinKey) > 0) return;

    // Load source .mdl bytes via GoldSrc filesystem (finds base cstrike, cstrike_addon, cstrike_downloads, etc.)
    int srcLen = 0;
    byte* srcBuf = g_engfuncs.pfnLoadFileForMe(const_cast<char*>(relMdlPath.c_str()), &srcLen);
    if (!srcBuf || srcLen <= 0) {
        if (srcBuf) g_engfuncs.pfnFreeFile(srcBuf);
        return;
    }

    // Quickly skip non-humanoid models (weapons, props, hostages with broken rigs, etc.)
    if (!ragdoll::MdlSlicer::IsHumanoidMdl(srcBuf, static_cast<size_t>(srcLen))) {
        g_engfuncs.pfnFreeFile(srcBuf);
        return;
    }

    // Check if source model uses external *T.mdl textures
    byte* texBuf = nullptr;
    int texLen = 0;
    if (srcLen >= static_cast<int>(sizeof(ragdoll::StudioHdr))) {
        const auto* hdr = reinterpret_cast<const ragdoll::StudioHdr*>(srcBuf);
        if (hdr->numtextures == 0 && relMdlPath.size() > 4) {
            std::string tPath = relMdlPath.substr(0, relMdlPath.size() - 4) + "T.mdl";
            texBuf = g_engfuncs.pfnLoadFileForMe(const_cast<char*>(tPath.c_str()), &texLen);
            if (!texBuf) {
                tPath = relMdlPath.substr(0, relMdlPath.size() - 4) + "t.mdl";
                texBuf = g_engfuncs.pfnLoadFileForMe(const_cast<char*>(tPath.c_str()), &texLen);
            }
        }
    }

    auto sliceRes = ragdoll::MdlSlicer::SliceFromMemory(
        srcBuf, static_cast<size_t>(srcLen),
        skinKey,
        texBuf, static_cast<size_t>(std::max(0, texLen)));

    g_engfuncs.pfnFreeFile(srcBuf);
    if (texBuf) g_engfuncs.pfnFreeFile(texBuf);

    if (!sliceRes.ok) {
        char msg[256];
        std::snprintf(msg, sizeof(msg), "[Ragdolls] Skip '%s': %s\n", relMdlPath.c_str(), sliceRes.error.c_str());
        g_engfuncs.pfnServerPrint(msg);
        return;
    }

    const std::string relOutPath = "models/ragdolls/" + sliceRes.suggestedFilename;
    const std::filesystem::path diskOutPath = std::filesystem::path(gamedir) / "models" / "ragdolls" / sliceRes.suggestedFilename;

    // Write only if this exact CRC32 sliced .mdl is not already cached on disk
    std::error_code ec;
    if (!std::filesystem::exists(diskOutPath, ec)) {
        std::filesystem::create_directories(diskOutPath.parent_path(), ec);
        std::ofstream ofs(diskOutPath, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            char msg[256];
            std::snprintf(msg, sizeof(msg), "[Ragdolls] Failed to write '%s'\n", diskOutPath.string().c_str());
            g_engfuncs.pfnServerPrint(msg);
            return;
        }
        ofs.write(
            reinterpret_cast<const char*>(sliceRes.outputMdlBytes.data()),
            static_cast<std::streamsize>(sliceRes.outputMdlBytes.size()));
        ofs.close();
    }

    // Precache the sliced multi-submodel .mdl while g_psv.state == ss_loading!
    persistentPrecacheStrings_.push_back(relOutPath);
    inOwnPrecache_ = true;
    const int mdlIdx = g_engfuncs.pfnPrecacheModel(const_cast<char*>(persistentPrecacheStrings_.back().c_str()));
    inOwnPrecache_ = false;

    SlicedSkinEntry entry;
    entry.skinKey = skinKey;
    entry.sourcePath = relMdlPath;
    entry.slicedRelPath = relOutPath;
    entry.slicedModelIndex = mdlIdx;
    entry.meta = std::move(sliceRes.meta);
    entry.skeletonId = manager_.RegisterSkeleton(entry.meta);

    char logBuf[256];
    std::snprintf(
        logBuf, sizeof(logBuf),
        "[Ragdolls] Ready skin '%s' -> %s (precache idx=%d, skel=%d, bytes=%zu)\n",
        skinKey.c_str(), relOutPath.c_str(), mdlIdx, entry.skeletonId, sliceRes.outputMdlBytes.size());
    g_engfuncs.pfnServerPrint(logBuf);

    slicedSkins_.emplace(skinKey, std::move(entry));
}

void RagdollServerPlugin::LoadWorldCollisionFromBsp(edict_t* pEdictList, int edictCount) {
    const char* mapName = STRING(gpGlobals->mapname);
    if (!mapName || !*mapName) return;

    std::string bspRelPath = std::string("maps/") + mapName + ".bsp";
    int bspLen = 0;
    byte* bspBuf = g_engfuncs.pfnLoadFileForMe(const_cast<char*>(bspRelPath.c_str()), &bspLen);
    if (!bspBuf || bspLen <= 0) {
        if (bspBuf) g_engfuncs.pfnFreeFile(bspBuf);
        g_engfuncs.pfnServerPrint("[Ragdolls] Warning: could not load map BSP for physics world\n");
        return;
    }

    ragdoll::BspCollisionMesh worldMesh;
    std::string err;
    if (ragdoll::BspExtractor::ExtractFromMemory(bspBuf, static_cast<size_t>(bspLen), worldMesh, false, &err)) {
        // Also append static SOLID_BSP map entities (func_wall crates/bridges/boxes!)
        int addedSubmodels = 0;
        for (int i = 1; i < edictCount; ++i) {
            edict_t* ed = &pEdictList[i];
            if (ed->free) continue;
            if (ed->v.solid != SOLID_BSP || ed->v.movetype != MOVETYPE_PUSH) continue;
            const char* cname = STRING(ed->v.classname);
            if (!cname) continue;
            // Include static func_wall / func_illusionary-not-solid already skipped by SOLID_BSP
            if (std::strcmp(cname, "func_wall") != 0 && std::strcmp(cname, "func_breakable") != 0) {
                continue;
            }
            const char* mname = STRING(ed->v.model);
            if (mname && mname[0] == '*') {
                const int subIdx = std::atoi(mname + 1);
                if (subIdx > 0) {
                    ragdoll::BspExtractor::AppendBrushSubmodel(
                        bspBuf, static_cast<size_t>(bspLen),
                        subIdx,
                        {ed->v.origin.x, ed->v.origin.y, ed->v.origin.z},
                        {ed->v.angles.x, ed->v.angles.y, ed->v.angles.z},
                        worldMesh);
                    addedSubmodels++;
                }
            }
        }

        manager_.SetWorldMesh(worldMesh);
        char msg[256];
        std::snprintf(
            msg, sizeof(msg),
            "[Ragdolls] Built physics world from %s: %d verts, %d tris (+%d static brush entities)\n",
            bspRelPath.c_str(), worldMesh.VertexCount(), worldMesh.TriangleCount(), addedSubmodels);
        g_engfuncs.pfnServerPrint(msg);
    }

    g_engfuncs.pfnFreeFile(bspBuf);
}

void RagdollServerPlugin::OnServerActivatePre(edict_t* pEdictList, int edictCount, int /*clientMax*/) {
    ClearAllCorpses();
    freeLimbPool_.clear();
    activeLimbSet_.clear();
    slicedSkins_.clear();
    persistentPrecacheStrings_.clear();
    manager_.ResetWorld();

    InitOrReloadDelirium();
    SyncCvarSettings();

    // Load map collision mesh first so registered skeletons/world are ready
    LoadWorldCollisionFromBsp(pEdictList, edictCount);

    char gameDirBuf[256] = {};
    g_engfuncs.pfnGetGameDir(gameDirBuf);
    const std::string gamedir = gameDirBuf[0] ? std::string(gameDirBuf) : "cstrike";

    // Precache blood sprites for shooting corpses and laserbeam sprite for sv_ragdoll_debug lines
    inOwnPrecache_ = true;
    bloodSpriteModel_ = g_engfuncs.pfnPrecacheModel(const_cast<char*>("sprites/blood.spr"));
    bloodSprayModel_ = g_engfuncs.pfnPrecacheModel(const_cast<char*>("sprites/bloodspray.spr"));
    laserSpriteModel_ = g_engfuncs.pfnPrecacheModel(const_cast<char*>("sprites/laserbeam.spr"));
    inOwnPrecache_ = false;
    nextDebugDrawTime_ = 0.0f;
    nextDebugLogTime_ = 0.0f;

    // 1. Slice & precache every custom/standard player model precached during ss_loading
    for (const auto& relPath : precachedModelPaths_) {
        const std::string low = ToLowerStr(relPath);
        if (low.find("models/player/") != std::string::npos) {
            SliceAndPrecacheCandidate(relPath, gamedir);
        }
    }

    // 2. Also ensure all standard CS 1.6 skins are sliced & precached even if a mod didn't precache them directly
    for (const char* stdMdl : kStandardCsPlayerModels) {
        SliceAndPrecacheCandidate(stdMdl, gamedir);
    }

    char summary[256];
    std::snprintf(
        summary, sizeof(summary),
        "[Ragdolls] End-of-precache slicing complete: %zu player skins ready.\n",
        slicedSkins_.size());
    g_engfuncs.pfnServerPrint(summary);
}

void RagdollServerPlugin::OnServerActivatePost(edict_t* /*pEdictList*/, int /*edictCount*/, int /*clientMax*/) {
    gmsgClCorpse_ = g_engfuncs.pfnRegUserMsg("ClCorpse", -1);
    mapActive_ = true;
}

void RagdollServerPlugin::OnServerDeactivate() {
    mapActive_ = false;
    ClearAllCorpses();
    freeLimbPool_.clear();
    activeLimbSet_.clear();
    precachedModelPaths_.clear();
    precachedModelSet_.clear();
    slicedSkins_.clear();
    manager_.ResetWorld();
}

void RagdollServerPlugin::SyncCvarSettings() {
    if (g_pMode) {
        const int m = static_cast<int>(g_pMode->value);
        if (m <= 0) manager_.SetRequestedMode(ragdoll::PhysicsMode::Off);
        else if (m == 1) manager_.SetRequestedMode(ragdoll::PhysicsMode::Bullet);
        else manager_.SetRequestedMode(ragdoll::PhysicsMode::Delirium);
    }
    if (g_pMax) {
        const int32_t maxCount = std::clamp(static_cast<int32_t>(g_pMax->value), 1, 20);
        while (static_cast<int32_t>(corpses_.size()) > maxCount) {
            DestroyCorpseByHandle(corpses_.front().handle);
        }
        manager_.SetMaxActiveRagdolls(maxCount);
    }
}

bool RagdollServerPlugin::CapturePlayerBones(
    CBasePlayer* victim,
    edict_t* playerEdict,
    const SlicedSkinEntry& skinEntry,
    std::vector<ragdoll::Mat3x4>& outNow,
    std::vector<ragdoll::Mat3x4>& outPrev) {
    const ragdoll::Vec3 origin{playerEdict->v.origin.x, playerEdict->v.origin.y, playerEdict->v.origin.z};
    // CRITICAL: In GoldSrc/CS 1.6, pev->angles.x stores v_angle.x / 3 (view pitch inclination),
    // which R_StudioPlayerBlend converts into upper-body blending and zeroes root pitch!
    // Passing raw angles.x tilts the standing player's feet deep into the BSP floor on death.
    const int32_t gaitSeq = victim ? victim->m_iGaitsequence : playerEdict->v.gaitsequence;
    const float gaitFrame = victim ? victim->m_flGaitframe : 0.0f;
    float rootYaw = playerEdict->v.angles.y;
    if (victim && gaitSeq > 0 && std::isfinite(victim->m_flGaityaw)) {
        rootYaw = victim->m_flGaityaw;
    }
    const ragdoll::Vec3 angles{0.0f, rootYaw, 0.0f};
    ragdoll::Vec3 vel{playerEdict->v.velocity.x, playerEdict->v.velocity.y, playerEdict->v.velocity.z};
    const float speed = ragdoll::Length(vel);
    if (!std::isfinite(speed)) {
        vel = {};
    } else if (speed > 600.0f) {
        vel = (vel / speed) * 600.0f;
    }

    // Evaluate directly on the exact player skin .mdl in ragdoll_core (with 9-way aim blend + lower-body gait!)
    if (!ragdoll::MdlSlicer::EvaluatePose(
            skinEntry.meta.sourceMdlBytes.data(),
            skinEntry.meta.sourceMdlBytes.size(),
            origin,
            angles,
            playerEdict->v.sequence,
            playerEdict->v.frame,
            playerEdict->v.controller,
            playerEdict->v.blending,
            outNow,
            gaitSeq,
            gaitFrame)) {
        return false;
    }

    // Build previous-tick bones (dt = 1/60s ago) from linear velocity so nm_rig_take gets true momentum!
    constexpr float kPrevDt = 1.0f / 60.0f;
    outPrev = outNow;
    for (auto& m : outPrev) {
        m.m[0][3] -= vel.x * kPrevDt;
        m.m[1][3] -= vel.y * kPrevDt;
        m.m[2][3] -= vel.z * kPrevDt;
    }
    return true;
}

void RagdollServerPlugin::HandlePlayerTraceAttack(
    CBasePlayer* victim,
    entvars_t* pevAttacker,
    float flDamage,
    Vector& vecDir,
    TraceResult* ptr,
    int bitsDamageType) {
    if (!victim || !victim->pev) return;
    const int idx = g_engfuncs.pfnIndexOfEdict(victim->edict());
    if (idx < 1 || idx > 32) return;

    auto& rec = lastHits_[idx];
    const int32_t hg = (ptr && ptr->iHitgroup > 0) ? ptr->iHitgroup : victim->m_LastHitGroup;
    const ragdoll::Vec3 hPos = ptr
        ? ragdoll::Vec3{ptr->vecEndPos.x, ptr->vecEndPos.y, ptr->vecEndPos.z}
        : ragdoll::Vec3{victim->pev->origin.x, victim->pev->origin.y, victim->pev->origin.z + 12.0f};
    const ragdoll::Vec3 sDir{vecDir.x, vecDir.y, vecDir.z};
    const int32_t wpnId = GetAttackerWeaponId(pevAttacker);

    // Same server tick -> accumulate multi-pellet shotgun bursts (M3 = 9 pellets, XM1014 = 6 pellets)
    if (std::fabs(gpGlobals->time - rec.timestamp) < 0.001f) {
        rec.pelletCount++;
        rec.damage += flDamage;
        rec.damageBits |= bitsDamageType;
        if (wpnId > 0) rec.weaponId = wpnId;
        if (rec.numStoredPellets < static_cast<int32_t>(rec.pellets.size())) {
            rec.pellets[static_cast<size_t>(rec.numStoredPellets++)] = {hPos, sDir, hg, flDamage};
        }
        // Keep highest-impact pellet (or headshot pellet) as primary hit point
        if (hg == 1 || (rec.hitgroup != 1 && flDamage > rec.primaryPelletDamage)) {
            rec.hitPos = hPos;
            rec.shotDir = sDir;
            rec.hitgroup = hg;
            rec.primaryPelletDamage = flDamage;
        }
    } else {
        rec.hitPos = hPos;
        rec.shotDir = sDir;
        rec.hitgroup = hg;
        rec.weaponId = wpnId;
        rec.pelletCount = 1;
        rec.numStoredPellets = 1;
        rec.pellets[0] = {hPos, sDir, hg, flDamage};
        rec.primaryPelletDamage = flDamage;
        rec.damage = flDamage;
        rec.damageBits = bitsDamageType;
        rec.timestamp = gpGlobals->time;
    }

    if (pevAttacker) {
        rec.attackerOrigin = {pevAttacker->origin.x, pevAttacker->origin.y, pevAttacker->origin.z};
    }
}

void RagdollServerPlugin::HandlePlayerTakeDamage(
    CBasePlayer* victim,
    entvars_t* pevInflictor,
    entvars_t* pevAttacker,
    float flDamage,
    int bitsDamageType) {
    if (!victim || !victim->pev) return;
    const int idx = g_engfuncs.pfnIndexOfEdict(victim->edict());
    if (idx < 1 || idx > 32) return;

    auto& rec = lastHits_[idx];
    const bool isBlast = (bitsDamageType & kExplosionDamageMask) != 0;
    // For explosions (C4 DMG_BLAST / HE grenade DMG_EXPLOSION) / fire / fall damage where TraceAttack isn't invoked:
    if (isBlast || (bitsDamageType & (DMG_BURN | DMG_FALL)) || (gpGlobals->time - rec.timestamp > 0.05f)) {
        const ragdoll::Vec3 vOrg{victim->pev->origin.x, victim->pev->origin.y, victim->pev->origin.z};
        if (pevInflictor && g_engfuncs.pfnIndexOfEdict(ENT(pevInflictor)) != 0) {
            rec.hitPos = {pevInflictor->origin.x, pevInflictor->origin.y, pevInflictor->origin.z};
        } else if (isBlast && (victim->m_vBlastVector.x != 0.0f || victim->m_vBlastVector.y != 0.0f || victim->m_vBlastVector.z != 0.0f)) {
            rec.hitPos = vOrg - ragdoll::Vec3{victim->m_vBlastVector.x, victim->m_vBlastVector.y, victim->m_vBlastVector.z};
        } else {
            rec.hitPos = vOrg;
        }
        if (pevAttacker) {
            rec.attackerOrigin = {pevAttacker->origin.x, pevAttacker->origin.y, pevAttacker->origin.z};
        }
        const bool isC4Blast = victim->m_bKilledByBomb ||
            ((bitsDamageType & DMG_BLAST) != 0 && (bitsDamageType & (1 << 24)) == 0);
        if (isBlast) {
            if (ragdoll::LengthSq(vOrg - rec.hitPos) > 1.0f) {
                rec.shotDir = ragdoll::Normalize(vOrg - rec.hitPos);
            } else if (pevAttacker && ragdoll::LengthSq(vOrg - rec.attackerOrigin) > 1.0f) {
                rec.shotDir = ragdoll::Normalize(vOrg - rec.attackerOrigin);
            } else {
                rec.shotDir = {1.0f, 0.0f, 0.0f};
            }
        } else {
            rec.shotDir = ragdoll::Normalize(vOrg - rec.hitPos);
        }
        rec.hitgroup = (victim->m_LastHitGroup > 0) ? victim->m_LastHitGroup : 2;
        rec.weaponId = isBlast
            ? (isC4Blast ? ragdoll::kWpnC4 : ragdoll::kWpnHeGrenade)
            : GetAttackerWeaponId(pevAttacker);
        rec.pelletCount = 1;
        rec.numStoredPellets = 0;
        rec.primaryPelletDamage = flDamage;
        rec.damage = flDamage;
        rec.damageBits = bitsDamageType;
        rec.timestamp = gpGlobals->time;
    }
}

void RagdollServerPlugin::HandlePlayerKilledPre(CBasePlayer* victim, entvars_t* pevAttacker, int /*iGib*/) {
    if (!mapActive_ || !victim || !victim->pev) return;
    SyncCvarSettings();
    if (manager_.EffectiveMode() == ragdoll::PhysicsMode::Off) return;

    edict_t* ed = victim->edict();
    const int idx = g_engfuncs.pfnIndexOfEdict(ed);
    if (idx < 1 || idx > 32) return;

    auto& pending = pendingDeaths_[idx];
    pending.valid = false;

    // Resolve CS 1.6 player skin from infobuffer "model" key (matches SpawnClientSideCorpse in player.cpp:9296)
    char* infoBuf = g_engfuncs.pfnGetInfoKeyBuffer(ed);
    const char* modelKey = infoBuf ? g_engfuncs.pfnInfoKeyValue(infoBuf, const_cast<char*>("model")) : nullptr;
    std::string skinKey = modelKey ? ToLowerStr(modelKey) : "";

    auto it = slicedSkins_.find(skinKey);
    if (it == slicedSkins_.end()) {
        // Fallback to leet / gign if a player had an unprecached skin
        it = slicedSkins_.find("leet");
        if (it == slicedSkins_.end() && !slicedSkins_.empty()) {
            it = slicedSkins_.begin();
        }
    }
    if (it == slicedSkins_.end()) return;

    if (!CapturePlayerBones(victim, ed, it->second, pending.nowBones, pending.prevBones)) {
        return;
    }

    pending.skinKey = it->first;
    pending.playerSkin = ed->v.skin;

    const auto& rec = lastHits_[idx];
    ragdoll::RagdollHitInfo hit{};
    hit.victimVelocity = {ed->v.velocity.x, ed->v.velocity.y, ed->v.velocity.z};
    const float vSpd = ragdoll::Length(hit.victimVelocity);
    if (!std::isfinite(vSpd)) {
        hit.victimVelocity = {};
    } else if (vSpd > 600.0f) {
        hit.victimVelocity = (hit.victimVelocity / vSpd) * 600.0f;
    }
    hit.impulseScale = g_pImpulse ? g_pImpulse->value : 1.0f;
    hit.euphoriaStaggerSec = (g_pEuphoriaMs ? g_pEuphoriaMs->value : 2000.0f) * 0.001f;
    hit.allowSever = (g_pSever && g_pSever->value > 0.0f);

    if (gpGlobals->time - rec.timestamp <= 0.25f) {
        hit.hitPos = rec.hitPos;
        hit.shotDir = rec.shotDir;
        hit.attackerOrigin = rec.attackerOrigin;
        hit.hitgroup = (rec.hitgroup > 0) ? rec.hitgroup : victim->m_LastHitGroup;
        hit.weaponId = (rec.weaponId > 0) ? rec.weaponId : GetAttackerWeaponId(pevAttacker);
        hit.pelletCount = std::max(1, rec.pelletCount);
        hit.numStoredPellets = rec.numStoredPellets;
        hit.pellets = rec.pellets;
        hit.damage = rec.damage;
        hit.isExplosion = (rec.damageBits & kExplosionDamageMask) != 0 || victim->m_bKilledByGrenade || victim->m_bKilledByBomb;
        hit.isFire = (rec.damageBits & DMG_BURN) != 0;
        hit.isHeadshot = (hit.hitgroup == 1) || victim->m_bHeadshotKilled;
    } else {
        hit.hitPos = {ed->v.origin.x, ed->v.origin.y, ed->v.origin.z + 12.0f};
        if (pevAttacker) {
            hit.attackerOrigin = {pevAttacker->origin.x, pevAttacker->origin.y, pevAttacker->origin.z};
            hit.shotDir = ragdoll::Normalize(hit.hitPos - hit.attackerOrigin);
            hit.weaponId = GetAttackerWeaponId(pevAttacker);
        } else {
            hit.shotDir = {1.0f, 0.0f, 0.0f};
        }
        hit.hitgroup = (victim->m_LastHitGroup > 0) ? victim->m_LastHitGroup : 2;
        hit.damage = 50.0f;
        hit.isExplosion = victim->m_bKilledByGrenade || victim->m_bKilledByBomb;
        hit.isHeadshot = (hit.hitgroup == 1) || victim->m_bHeadshotKilled;
    }

    if (victim->m_bKilledByBomb) {
        hit.isExplosion = true;
        hit.weaponId = ragdoll::kWpnC4;
    }
    lastHits_[idx].timestamp = -100.0f;

    pending.hit = hit;
    pending.valid = true;
}

void RagdollServerPlugin::HandlePlayerKilledPost(CBasePlayer* victim, entvars_t* /*pevAttacker*/, int /*iGib*/) {
    if (!mapActive_ || !victim || !victim->pev) return;
    edict_t* ed = victim->edict();
    const int idx = g_engfuncs.pfnIndexOfEdict(ed);
    if (idx < 1 || idx > 32) return;

    auto& pending = pendingDeaths_[idx];
    if (!pending.valid) return;
    pending.valid = false;

    auto it = slicedSkins_.find(pending.skinKey);
    if (it == slicedSkins_.end()) return;

    // Suppress stock CS 1.6 death animation & SpawnClientSideCorpse() (player.cpp:9285 checks EF_NODRAW!)
    ed->v.effects |= EF_NODRAW;
    ed->v.solid = SOLID_NOT;

    SpawnCorpseEntities(pending, it->second);
}

edict_t* RagdollServerPlugin::AcquireLimbEdict() {
    const float now = gpGlobals ? gpGlobals->time : 0.0f;
    while (!freeLimbPool_.empty()) {
        edict_t* frontEd = freeLimbPool_.front().ed;
        if (!frontEd || frontEd->free) {
            freeLimbPool_.pop_front();
            continue;
        }
        const bool nearEdictCeiling = gpGlobals && g_engfuncs.pfnNumberOfEntities &&
            (g_engfuncs.pfnNumberOfEntities() >= gpGlobals->maxEntities - 64);
        if (freeLimbPool_.front().readyTime <= now || nearEdictCeiling) {
            freeLimbPool_.pop_front();
            return frontEd;
        }
        break;
    }

    edict_t* ed = g_engfuncs.pfnCreateNamedEntity(g_engfuncs.pfnAllocString("info_target"));
    if (!ed || ed->free) {
        while (!freeLimbPool_.empty()) {
            edict_t* fallbackEd = freeLimbPool_.front().ed;
            freeLimbPool_.pop_front();
            if (fallbackEd && !fallbackEd->free) {
                return fallbackEd;
            }
        }
        return nullptr;
    }

    ed->v.classname = g_engfuncs.pfnAllocString("ragdoll_limb");
    ed->v.solid = SOLID_NOT;
    ed->v.movetype = MOVETYPE_NONE;
    ed->v.takedamage = DAMAGE_NO;
    return ed;
}

void RagdollServerPlugin::ReleaseLimbEdict(edict_t* ed) {
    if (!ed) return;
    activeLimbSet_.erase(ed);
    if (!ed->free) {
        ed->v.effects = EF_NODRAW;
        ed->v.solid = SOLID_NOT;
        ed->v.movetype = MOVETYPE_NONE;
        ed->v.rendermode = kRenderNormal;
        ed->v.renderamt = 255.0f;
        const float readyAt = (gpGlobals ? gpGlobals->time : 0.0f) + 0.25f;
        freeLimbPool_.push_back({ed, readyAt});
    }
}

void RagdollServerPlugin::SpawnCorpseEntities(const PendingDeathPose& death, const SlicedSkinEntry& skinEntry) {
    int32_t evictedHandle = -1;
    const int32_t handle = manager_.SpawnRagdoll(
        skinEntry.skeletonId,
        death.nowBones,
        death.prevBones,
        1.0f / 60.0f,
        death.hit,
        &evictedHandle);
    if (handle < 0) return;

    if (evictedHandle > 0) {
        DestroyCorpseByHandle(evictedHandle);
    }

    ragdoll::RagdollPoseSnapshot snap;
    if (!manager_.GetRagdollPose(handle, snap) || !snap.valid) {
        manager_.DestroyRagdoll(handle);
        return;
    }

    ActiveCorpse corpse;
    corpse.handle = handle;
    corpse.spawnTime = gpGlobals->time;
    corpse.lifetime = g_pLifetime ? g_pLifetime->value : 30.0f;
    corpse.ticksAlive = 0;

    for (int32_t p = 0; p < ragdoll::kRagdollPartCount; ++p) {
        edict_t* ed = AcquireLimbEdict();
        if (!ed) continue;

        ed->v.modelindex = skinEntry.slicedModelIndex;
        ed->v.model = g_engfuncs.pfnAllocString(skinEntry.slicedRelPath.c_str());
        ed->v.body = p; // submodel 0..10 inside single sliced .mdl!
        ed->v.skin = death.playerSkin;
        ed->v.sequence = 0;
        ed->v.frame = 0.0f;
        ed->v.framerate = 0.0f;
        ed->v.solid = SOLID_NOT;
        ed->v.movetype = MOVETYPE_NONE; // Server SV_Physics skips it; AddToFullPack sends MOVETYPE_NOCLIP to client!
        ed->v.rendermode = kRenderNormal;
        ed->v.renderamt = 255.0f;
        // CRITICAL: EF_NOINTERP on tick 0 defeats Valve's CL_EntityTeleported missing-fabs() bug (cl_ents.cpp:1181)!
        ed->v.effects = EF_NOINTERP;

        const auto& pp = snap.parts[p];
        if (std::isfinite(pp.origin.x) && std::isfinite(pp.origin.y) && std::isfinite(pp.origin.z) &&
            std::isfinite(pp.studioAngles.x) && std::isfinite(pp.studioAngles.y) && std::isfinite(pp.studioAngles.z)) {
            float org[3] = {pp.origin.x, pp.origin.y, pp.origin.z};
            g_engfuncs.pfnSetOrigin(ed, org);
            ed->v.angles.x = pp.studioAngles.x;
            ed->v.angles.y = pp.studioAngles.y;
            ed->v.angles.z = pp.studioAngles.z;
        }

        corpse.limbEdicts[p] = ed;
        activeLimbSet_.insert(ed);
    }

    corpses_.push_back(corpse);

    if (g_pDebug && static_cast<int>(g_pDebug->value) >= 2) {
        ragdoll::RagdollDebugInfo dbg{};
        if (manager_.GetRagdollDebugInfo(handle, dbg, false) && dbg.valid) {
            char msg[320];
            std::snprintf(
                msg, sizeof(msg),
                "[RagdollDbg] SPAWN #%d mode=%d skin=%s CoM=(%.1f,%.1f,%.1f) hitGrp=%d wpn=%d pellets=%d dmg=%.0f imp=%.1fNs\n",
                handle, dbg.mode, death.skinKey.c_str(),
                dbg.comPos.x, dbg.comPos.y, dbg.comPos.z,
                death.hit.hitgroup, death.hit.weaponId, death.hit.pelletCount,
                death.hit.damage, dbg.lastImpulseNs);
            BroadcastConsoleLine(msg);
        }
    }
}

void RagdollServerPlugin::DestroyCorpseByHandle(int32_t handle) {
    manager_.DestroyRagdoll(handle);
    auto it = std::find_if(corpses_.begin(), corpses_.end(), [handle](const ActiveCorpse& c) { return c.handle == handle; });
    if (it == corpses_.end()) return;
    for (edict_t* ed : it->limbEdicts) {
        ReleaseLimbEdict(ed);
    }
    corpses_.erase(it);
}

void RagdollServerPlugin::ClearAllCorpses() {
    manager_.ClearAllRagdolls();
    for (auto& c : corpses_) {
        for (edict_t* ed : c.limbEdicts) {
            ReleaseLimbEdict(ed);
        }
    }
    corpses_.clear();
}

void RagdollServerPlugin::HandleRoundRestart() {
    ClearAllCorpses();
}

void RagdollServerPlugin::OnStartFrame() {
    if (!mapActive_) return;
    SyncCvarSettings();
    InitOrReloadDelirium();

    if (corpses_.empty()) return;

    manager_.Step(gpGlobals->frametime);

    const float now = gpGlobals->time;
    for (size_t i = 0; i < corpses_.size();) {
        ActiveCorpse& c = corpses_[i];
        c.ticksAlive++;

        // Lifetime & smooth 1.5s fadeout
        if (c.lifetime > 0.0f) {
            const float age = now - c.spawnTime;
            if (age >= c.lifetime) {
                const int32_t h = c.handle;
                DestroyCorpseByHandle(h);
                continue;
            }
            const float remaining = c.lifetime - age;
            if (remaining < 1.5f) {
                const float alpha = std::clamp((remaining / 1.5f) * 255.0f, 0.0f, 255.0f);
                for (edict_t* ed : c.limbEdicts) {
                    if (ed && !ed->free) {
                        ed->v.rendermode = kRenderTransTexture;
                        ed->v.renderamt = alpha;
                    }
                }
            }
        }

        ragdoll::RagdollPoseSnapshot snap;
        if (!manager_.GetRagdollPose(c.handle, snap) || !snap.valid) {
            ++i;
            continue;
        }

        // Skip redundant origin/angle updates once fully asleep (0 delta network bits!)
        const bool shouldWritePose = !snap.asleep || !c.wasAsleep || c.ticksAlive <= 2;
        c.wasAsleep = snap.asleep;

        if (shouldWritePose) {
            for (int32_t p = 0; p < ragdoll::kRagdollPartCount; ++p) {
                edict_t* ed = c.limbEdicts[p];
                if (!ed || ed->free) continue;

                // Clear spawn-tick EF_NOINTERP starting from tick 2
                if (c.ticksAlive >= 2) {
                    ed->v.effects &= ~EF_NOINTERP;
                }

                const auto& pp = snap.parts[p];
                if (std::isfinite(pp.origin.x) && std::isfinite(pp.origin.y) && std::isfinite(pp.origin.z) &&
                    std::isfinite(pp.studioAngles.x) && std::isfinite(pp.studioAngles.y) && std::isfinite(pp.studioAngles.z)) {
                    float org[3] = {pp.origin.x, pp.origin.y, pp.origin.z};
                    g_engfuncs.pfnSetOrigin(ed, org);
                    ed->v.angles.x = pp.studioAngles.x;
                    ed->v.angles.y = pp.studioAngles.y;
                    ed->v.angles.z = pp.studioAngles.z;
                }
            }
        }

        ++i;
    }

    EmitDebugOverlayAndLogs(now);
}

void RagdollServerPlugin::BroadcastConsoleLine(const char* line) {
    if (!line || !*line) return;
    g_engfuncs.pfnServerPrint(line);
    if (!gpGlobals) return;
    for (int i = 1; i <= gpGlobals->maxClients; ++i) {
        edict_t* cl = g_engfuncs.pfnPEntityOfEntIndex(i);
        if (!cl || cl->free) continue;
        if (!(cl->v.flags & FL_CLIENT) || (cl->v.flags & FL_FAKECLIENT)) continue;
        const char* name = STRING(cl->v.netname);
        if (!name || !*name) continue;
        g_engfuncs.pfnClientPrintf(cl, print_console, line);
    }
}

void RagdollServerPlugin::EmitDebugOverlayAndLogs(float now) {
    const int dbgLevel = g_pDebug ? static_cast<int>(g_pDebug->value) : 0;
    if (dbgLevel <= 0 || corpses_.empty() || !gpGlobals) return;

    const bool doDraw = (now >= nextDebugDrawTime_) && (laserSpriteModel_ > 0);
    const bool doLog = (dbgLevel >= 2) && (now >= nextDebugLogTime_);
    if (!doDraw && !doLog) return;

    if (doDraw) nextDebugDrawTime_ = now + 0.10f; // 10 Hz with life=1 (0.1s)
    if (doLog) nextDebugLogTime_ = now + 0.25f;   // 4 Hz console telemetry

    const bool includeSubmodels = (dbgLevel >= 3);
    std::vector<ragdoll::RagdollDebugLine> allLines;
    if (doDraw) allLines.reserve(96);

    for (const auto& c : corpses_) {
        ragdoll::RagdollDebugInfo dbg{};
        if (!manager_.GetRagdollDebugInfo(c.handle, dbg, includeSubmodels) || !dbg.valid) {
            continue;
        }

        if (doDraw && allLines.size() < 96) {
            for (const auto& ln : dbg.lines) {
                if (allLines.size() >= 96) break;
                allLines.push_back(ln);
            }
        }

        if (doLog && !dbg.isAsleep) {
            const float comSpeed = ragdoll::Length(dbg.comVel);
            const char* stateStr = dbg.isAsleep
                ? "SLEEP"
                : (dbg.isRelaxed ? "RELAX" : (dbg.isAgony ? "AGONY" : (dbg.isBalancing ? "BALANCE" : (dbg.hasFallen ? "FALLEN" : "STAGGER"))));
            char msg[320];
            std::snprintf(
                msg, sizeof(msg),
                "[RagdollDbg] #%d mode=%d t=%.2fs CoM=(%.1f,%.1f,%.1f) v=%.0fu/s(%.1fm/s) maxV=%.0f(p%d) maxJ=%.2f(p%d) touch=%d state=%s\n",
                c.handle, dbg.mode, dbg.elapsedSec,
                dbg.comPos.x, dbg.comPos.y, dbg.comPos.z,
                comSpeed, comSpeed * ragdoll::kHlToMeters,
                dbg.maxPartSpeed, dbg.fastestPartIndex,
                dbg.maxJointRatio, dbg.worstJointIndex,
                dbg.touchingParts, stateStr);
            BroadcastConsoleLine(msg);
        }
    }

    if (!doDraw || allLines.empty()) return;

    // Send TE_BEAMPOINTS via MSG_ONE_UNRELIABLE only to connected human players (never overflows reliable channel!)
    for (int i = 1; i <= gpGlobals->maxClients; ++i) {
        edict_t* cl = g_engfuncs.pfnPEntityOfEntIndex(i);
        if (!cl || cl->free) continue;
        if (!(cl->v.flags & FL_CLIENT) || (cl->v.flags & FL_FAKECLIENT)) continue;
        const char* name = STRING(cl->v.netname);
        if (!name || !*name) continue;

        for (const auto& ln : allLines) {
            g_engfuncs.pfnMessageBegin(MSG_ONE_UNRELIABLE, SVC_TEMPENTITY, nullptr, cl);
            g_engfuncs.pfnWriteByte(TE_BEAMPOINTS);
            g_engfuncs.pfnWriteCoord(ln.start.x);
            g_engfuncs.pfnWriteCoord(ln.start.y);
            g_engfuncs.pfnWriteCoord(ln.start.z);
            g_engfuncs.pfnWriteCoord(ln.end.x);
            g_engfuncs.pfnWriteCoord(ln.end.y);
            g_engfuncs.pfnWriteCoord(ln.end.z);
            g_engfuncs.pfnWriteShort(laserSpriteModel_);
            g_engfuncs.pfnWriteByte(0);              // start frame
            g_engfuncs.pfnWriteByte(0);              // framerate
            g_engfuncs.pfnWriteByte(1);              // life = 0.1s (matches 10 Hz refresh)
            g_engfuncs.pfnWriteByte(ln.widthTenths); // line width in 0.1 units
            g_engfuncs.pfnWriteByte(0);              // noise = 0 (straight debug line)
            g_engfuncs.pfnWriteByte(ln.r);
            g_engfuncs.pfnWriteByte(ln.g);
            g_engfuncs.pfnWriteByte(ln.b);
            g_engfuncs.pfnWriteByte(235);            // brightness
            g_engfuncs.pfnWriteByte(0);              // scroll speed
            g_engfuncs.pfnMessageEnd();
        }
    }
}

int RagdollServerPlugin::OnAddToFullPackPost(
    entity_state_t* state,
    int /*e*/,
    edict_t* ent,
    edict_t* /*host*/,
    int /*hostflags*/,
    int /*player*/,
    unsigned char* /*pSet*/) {
    if (!state || !ent) return 0;
    if (activeLimbSet_.count(ent) > 0) {
        // CRITICAL engine trick (cl_ents.cpp:1083-1098 & 1377-1394):
        // Server keeps pev->movetype = MOVETYPE_NONE (0 SV_Physics CPU cost),
        // while client receives MOVETYPE_NOCLIP -> unlocks smooth CL_InterpolateModel (ex_interp)
        // AND auto-timestamps animtime = msg_time on the client!
        // On spawn/reuse ticks while EF_NOINTERP is active, keep MOVETYPE_NONE on the wire so
        // cl_ents.cpp:1083 takes the nointerp path instead of running CL_InterpolateModel before line 1116.
        state->movetype = (ent->v.effects & EF_NOINTERP) ? MOVETYPE_NONE : MOVETYPE_NOCLIP;
    }
    return 0;
}

void RagdollServerPlugin::OnTraceLinePost(
    const float* v1,
    const float* v2,
    int fNoMonsters,
    edict_t* pentToSkip,
    TraceResult* ptr) {
    if (!mapActive_ || corpses_.empty() || !v1 || !v2 || !ptr) return;
    if (fNoMonsters != 0) return; // Only interactive traces (bullets)
    if (!pentToSkip || !(pentToSkip->v.flags & FL_CLIENT)) return;

    // Only react to weapon-like traces where player is pressing IN_ATTACK
    if (!(pentToSkip->v.button & IN_ATTACK)) return;

    const ragdoll::Vec3 from{v1[0], v1[1], v1[2]};
    const ragdoll::Vec3 end{ptr->vecEndPos.x, ptr->vecEndPos.y, ptr->vecEndPos.z};
    const int32_t shooterWpn = GetPlayerWeaponIdFromEdict(pentToSkip);
    const float imp = GetCorpseShotBaseImpulse(shooterWpn) * (g_pImpulse ? g_pImpulse->value : 1.0f);

    ragdoll::Vec3 hitPos{};
    int32_t hitHandle = -1;
    if (manager_.RaycastImpulse(from, end, imp, &hitPos, &hitHandle)) {
        // Mark hit corpse awake so pose updates resume immediately
        for (auto& c : corpses_) {
            if (c.handle == hitHandle) {
                c.wasAsleep = false;
                break;
            }
        }
        // Spawn a brief blood spray effect at the exact raycast hit point
        if (bloodSpriteModel_ > 0 && bloodSprayModel_ > 0) {
            float pos[3] = {hitPos.x, hitPos.y, hitPos.z};
            g_engfuncs.pfnMessageBegin(MSG_PVS, SVC_TEMPENTITY, pos, nullptr);
            g_engfuncs.pfnWriteByte(TE_BLOODSPRITE);
            g_engfuncs.pfnWriteCoord(hitPos.x);
            g_engfuncs.pfnWriteCoord(hitPos.y);
            g_engfuncs.pfnWriteCoord(hitPos.z);
            g_engfuncs.pfnWriteShort(bloodSprayModel_);
            g_engfuncs.pfnWriteShort(bloodSpriteModel_);
            g_engfuncs.pfnWriteByte(247); // blood color
            g_engfuncs.pfnWriteByte(6);   // scale
            g_engfuncs.pfnMessageEnd();
        }
    }
}

bool RagdollServerPlugin::OnMessageBeginPre(int /*msgDest*/, int msgType, const float* /*pOrigin*/, edict_t* /*ed*/) {
    if (mapActive_ && gmsgClCorpse_ > 0 && msgType == gmsgClCorpse_ &&
        manager_.EffectiveMode() != ragdoll::PhysicsMode::Off) {
        return true; // block stock client-side corpse message
    }
    return false;
}

void RagdollServerPlugin::CmdStatus() {
    std::string summary = manager_.StatusSummary();
    g_engfuncs.pfnServerPrint("=== CS 1.6 Server-Side Ragdolls Status ===\n");
    g_engfuncs.pfnServerPrint(summary.c_str());

    char buf[256];
    std::snprintf(buf, sizeof(buf), "Sliced skins cached: %zu | Active corpses: %zu | Limb pool free: %zu\n",
        slicedSkins_.size(), corpses_.size(), freeLimbPool_.size());
    g_engfuncs.pfnServerPrint(buf);
    for (const auto& [k, v] : slicedSkins_) {
        std::snprintf(buf, sizeof(buf), "  skin=%-16s -> %s (idx=%d)\n", k.c_str(), v.slicedRelPath.c_str(), v.slicedModelIndex);
        g_engfuncs.pfnServerPrint(buf);
    }
}

void RagdollServerPlugin::CmdDebugDump() {
    g_engfuncs.pfnServerPrint("=== CS 1.6 Ragdoll Debug Dump ===\n");
    std::string summary = manager_.StatusSummary();
    g_engfuncs.pfnServerPrint(summary.c_str());

    char buf[384];
    const int dbgLevel = g_pDebug ? static_cast<int>(g_pDebug->value) : 0;
    std::snprintf(buf, sizeof(buf), "sv_ragdoll_debug=%d | laserSpriteModel=%d | activeCorpses=%zu\n",
        dbgLevel, laserSpriteModel_, corpses_.size());
    g_engfuncs.pfnServerPrint(buf);

    for (const auto& c : corpses_) {
        ragdoll::RagdollDebugInfo dbg{};
        if (!manager_.GetRagdollDebugInfo(c.handle, dbg, true) || !dbg.valid) {
            std::snprintf(buf, sizeof(buf), "  #%d: <unavailable>\n", c.handle);
            g_engfuncs.pfnServerPrint(buf);
            continue;
        }
        const float comSpd = ragdoll::Length(dbg.comVel);
        std::snprintf(
            buf, sizeof(buf),
            "  #%d mode=%d t=%.2fs CoM=(%.1f,%.1f,%.1f) v=(%.1f,%.1f,%.1f)[%.1f u/s] maxPartV=%.1f(p%d) maxJoint=%.2f(p%d) touch=%d bal=%d fall=%d agony=%d relax=%d sleep=%d lines=%zu imp=%.1fNs\n",
            c.handle, dbg.mode, dbg.elapsedSec,
            dbg.comPos.x, dbg.comPos.y, dbg.comPos.z,
            dbg.comVel.x, dbg.comVel.y, dbg.comVel.z, comSpd,
            dbg.maxPartSpeed, dbg.fastestPartIndex,
            dbg.maxJointRatio, dbg.worstJointIndex,
            dbg.touchingParts,
            dbg.isBalancing ? 1 : 0, dbg.hasFallen ? 1 : 0,
            dbg.isAgony ? 1 : 0,
            dbg.isRelaxed ? 1 : 0, dbg.isAsleep ? 1 : 0,
            dbg.lines.size(), dbg.lastImpulseNs);
        g_engfuncs.pfnServerPrint(buf);
        if (!dbg.rigWarning.empty()) {
            std::snprintf(buf, sizeof(buf), "    rigWarning: %s\n", dbg.rigWarning.c_str());
            g_engfuncs.pfnServerPrint(buf);
        }
    }
}

} // namespace ragdoll_mm
