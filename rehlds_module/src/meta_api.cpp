#include "sdk_includes.h"
#include "ragdoll_plugin.h"

#include <cstring>

// Metamod required globals
enginefuncs_t g_engfuncs;
globalvars_t* gpGlobals = nullptr;
meta_globals_t* gpMetaGlobals = nullptr;
gamedll_funcs_t* gpGamedllFuncs = nullptr;
mutil_funcs_t* gpMetaUtilFuncs = nullptr;

plugin_info_t Plugin_info = {
    META_INTERFACE_VERSION,
    "CS 1.6 Server-Side Ragdolls",
    "0.1.0",
    "2026-12-14",
    "Antigravity Prototype",
    "https://github.com/lucsss86/Open-Delirium-PlusPlus",
    "RAGDOLLS",
    PT_ANYTIME,
    PT_ANYTIME,
};

#ifdef _WIN32
#define MM_EXPORT extern "C" __declspec(dllexport)
#else
#define MM_EXPORT extern "C" __attribute__((visibility("default")))
#endif

static bool g_blockCurrentMsg = false;

static int Hook_PrecacheModel(const char* s) {
    ragdoll_mm::RagdollServerPlugin::Instance().OnPrecacheModel(s);
    RETURN_META_VALUE(MRES_IGNORED, 0);
}

static void Hook_TraceLine_Post(const float* v1, const float* v2, int fNoMonsters, edict_t* pentToSkip, TraceResult* ptr) {
    ragdoll_mm::RagdollServerPlugin::Instance().OnTraceLinePost(v1, v2, fNoMonsters, pentToSkip, ptr);
    RETURN_META(MRES_IGNORED);
}

static void Hook_MessageBegin(int msg_dest, int msg_type, const float* pOrigin, edict_t* ed) {
    if (ragdoll_mm::RagdollServerPlugin::Instance().OnMessageBeginPre(msg_dest, msg_type, pOrigin, ed)) {
        g_blockCurrentMsg = true;
        RETURN_META(MRES_SUPERCEDE);
    }
    g_blockCurrentMsg = false;
    RETURN_META(MRES_IGNORED);
}

static void Hook_MessageEnd() {
    if (g_blockCurrentMsg) {
        g_blockCurrentMsg = false;
        RETURN_META(MRES_SUPERCEDE);
    }
    RETURN_META(MRES_IGNORED);
}

static void Hook_WriteByte(int) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }
static void Hook_WriteChar(int) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }
static void Hook_WriteShort(int) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }
static void Hook_WriteLong(int) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }
static void Hook_WriteAngle(float) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }
static void Hook_WriteCoord(float) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }
static void Hook_WriteString(const char*) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }
static void Hook_WriteEntity(int) { if (g_blockCurrentMsg) RETURN_META(MRES_SUPERCEDE); RETURN_META(MRES_IGNORED); }

static void Hook_ServerActivate_Pre(edict_t* pEdictList, int edictCount, int clientMax) {
    ragdoll_mm::RagdollServerPlugin::Instance().OnServerActivatePre(pEdictList, edictCount, clientMax);
    RETURN_META(MRES_IGNORED);
}

static void Hook_ServerActivate_Post(edict_t* pEdictList, int edictCount, int clientMax) {
    ragdoll_mm::RagdollServerPlugin::Instance().OnServerActivatePost(pEdictList, edictCount, clientMax);
    RETURN_META(MRES_IGNORED);
}

static void Hook_ServerDeactivate() {
    ragdoll_mm::RagdollServerPlugin::Instance().OnServerDeactivate();
    RETURN_META(MRES_IGNORED);
}

static void Hook_StartFrame() {
    ragdoll_mm::RagdollServerPlugin::Instance().OnStartFrame();
    RETURN_META(MRES_IGNORED);
}

static int Hook_AddToFullPack_Post(
    struct entity_state_s* state,
    int e,
    edict_t* ent,
    edict_t* host,
    int hostflags,
    int player,
    unsigned char* pSet) {
    ragdoll_mm::RagdollServerPlugin::Instance().OnAddToFullPackPost(state, e, ent, host, hostflags, player, pSet);
    RETURN_META_VALUE(MRES_IGNORED, 0);
}

MM_EXPORT void WINAPI GiveFnptrsToDll(enginefuncs_t* pengfuncsFromEngine, globalvars_t* pGlobals) {
    std::memcpy(&g_engfuncs, pengfuncsFromEngine, sizeof(enginefuncs_t));
    gpGlobals = pGlobals;
}

MM_EXPORT int GetEntityAPI2(DLL_FUNCTIONS* pFunctionTable, int* interfaceVersion) {
    if (!pFunctionTable || *interfaceVersion != INTERFACE_VERSION) {
        *interfaceVersion = INTERFACE_VERSION;
        return FALSE;
    }
    std::memset(pFunctionTable, 0, sizeof(DLL_FUNCTIONS));
    pFunctionTable->pfnServerActivate = Hook_ServerActivate_Pre;
    pFunctionTable->pfnServerDeactivate = Hook_ServerDeactivate;
    pFunctionTable->pfnStartFrame = Hook_StartFrame;
    return TRUE;
}

MM_EXPORT int GetEntityAPI2_Post(DLL_FUNCTIONS* pFunctionTable, int* interfaceVersion) {
    if (!pFunctionTable || *interfaceVersion != INTERFACE_VERSION) {
        *interfaceVersion = INTERFACE_VERSION;
        return FALSE;
    }
    std::memset(pFunctionTable, 0, sizeof(DLL_FUNCTIONS));
    pFunctionTable->pfnServerActivate = Hook_ServerActivate_Post;
    pFunctionTable->pfnAddToFullPack = Hook_AddToFullPack_Post;
    return TRUE;
}

MM_EXPORT int GetEngineFunctions(enginefuncs_t* pengfuncsFromEngine, int* interfaceVersion) {
    if (!pengfuncsFromEngine || *interfaceVersion != ENGINE_INTERFACE_VERSION) {
        *interfaceVersion = ENGINE_INTERFACE_VERSION;
        return FALSE;
    }
    std::memset(pengfuncsFromEngine, 0, sizeof(enginefuncs_t));
    pengfuncsFromEngine->pfnPrecacheModel = Hook_PrecacheModel;
    pengfuncsFromEngine->pfnMessageBegin = Hook_MessageBegin;
    pengfuncsFromEngine->pfnMessageEnd = Hook_MessageEnd;
    pengfuncsFromEngine->pfnWriteByte = Hook_WriteByte;
    pengfuncsFromEngine->pfnWriteChar = Hook_WriteChar;
    pengfuncsFromEngine->pfnWriteShort = Hook_WriteShort;
    pengfuncsFromEngine->pfnWriteLong = Hook_WriteLong;
    pengfuncsFromEngine->pfnWriteAngle = Hook_WriteAngle;
    pengfuncsFromEngine->pfnWriteCoord = Hook_WriteCoord;
    pengfuncsFromEngine->pfnWriteString = Hook_WriteString;
    pengfuncsFromEngine->pfnWriteEntity = Hook_WriteEntity;
    return TRUE;
}

MM_EXPORT int GetEngineFunctions_Post(enginefuncs_t* pengfuncsFromEngine, int* interfaceVersion) {
    if (!pengfuncsFromEngine || *interfaceVersion != ENGINE_INTERFACE_VERSION) {
        *interfaceVersion = ENGINE_INTERFACE_VERSION;
        return FALSE;
    }
    std::memset(pengfuncsFromEngine, 0, sizeof(enginefuncs_t));
    pengfuncsFromEngine->pfnTraceLine = Hook_TraceLine_Post;
    return TRUE;
}

MM_EXPORT int Meta_Query(char* /*interfaceVersion*/, plugin_info_t** pPlugInfo, mutil_funcs_t* pMetaUtilFuncs) {
    *pPlugInfo = &Plugin_info;
    gpMetaUtilFuncs = pMetaUtilFuncs;
    return TRUE;
}

static META_FUNCTIONS g_MetaFunctionTable = {
    nullptr,
    nullptr,
    GetEntityAPI2,
    GetEntityAPI2_Post,
    nullptr,
    nullptr,
    GetEngineFunctions,
    GetEngineFunctions_Post,
};

MM_EXPORT int Meta_Attach(
    PLUG_LOADTIME /*now*/,
    META_FUNCTIONS* pFunctionTable,
    meta_globals_t* pMGlobals,
    gamedll_funcs_t* pGamedllFuncs) {
    gpMetaGlobals = pMGlobals;
    gpGamedllFuncs = pGamedllFuncs;
    std::memcpy(pFunctionTable, &g_MetaFunctionTable, sizeof(META_FUNCTIONS));
    ragdoll_mm::RagdollServerPlugin::Instance().OnMetaAttach();
    return TRUE;
}

MM_EXPORT int Meta_Detach(PLUG_LOADTIME /*now*/, PL_UNLOAD_REASON /*reason*/) {
    ragdoll_mm::RagdollServerPlugin::Instance().OnMetaDetach();
    return TRUE;
}
