#pragma once

#include <cstdint>
#include <cstddef>

namespace ragdoll {

constexpr int32_t kStudioMagic = 0x54534449; // "IDST"
constexpr int32_t kStudioVersion = 10;
constexpr int32_t kMaxStudioBones = 128;
constexpr int32_t kMaxStudioVerts = 2048;
constexpr int32_t kMaxStudioBodyparts = 32;
constexpr int32_t kMaxStudioModels = 32;

constexpr int32_t kBspVersion = 30;

// GoldSrc MDL v10 binary structures (exact byte layout)
#pragma pack(push, 4)

struct StudioHdr {
    int32_t id;
    int32_t version;
    char name[64];
    int32_t length;

    float eyeposition[3];
    float min[3];
    float max[3];

    float bbmin[3];
    float bbmax[3];

    int32_t flags;

    int32_t numbones;
    int32_t boneindex;

    int32_t numbonecontrollers;
    int32_t bonecontrollerindex;

    int32_t numhitboxes;
    int32_t hitboxindex;

    int32_t numseq;
    int32_t seqindex;

    int32_t numseqgroups;
    int32_t seqgroupindex;

    int32_t numtextures;
    int32_t textureindex;
    int32_t texturedataindex;

    int32_t numskinref;
    int32_t numskinfamilies;
    int32_t skinindex;

    int32_t numbodyparts;
    int32_t bodypartindex;

    int32_t numattachments;
    int32_t attachmentindex;

    int32_t soundtable;
    int32_t soundindex;
    int32_t soundgroups;
    int32_t soundgroupindex;

    int32_t numtransitions;
    int32_t transitionindex;
};
static_assert(sizeof(StudioHdr) == 244, "StudioHdr size mismatch");

struct StudioBone {
    char name[32];
    int32_t parent;
    int32_t flags;
    int32_t bonecontroller[6];
    float value[6];
    float scale[6];
};
static_assert(sizeof(StudioBone) == 112, "StudioBone size mismatch");

struct StudioBBox {
    int32_t bone;
    int32_t group;
    float bbmin[3];
    float bbmax[3];
};
static_assert(sizeof(StudioBBox) == 32, "StudioBBox size mismatch");

struct StudioSeqGroup {
    char label[32];
    char name[64];
    int32_t unused1;
    int32_t unused2;
};
static_assert(sizeof(StudioSeqGroup) == 104, "StudioSeqGroup size mismatch");

struct StudioSeqDesc {
    char label[32];
    float fps;
    int32_t flags;
    int32_t activity;
    int32_t actweight;
    int32_t numevents;
    int32_t eventindex;
    int32_t numframes;
    int32_t numpivots;
    int32_t pivotindex;
    int32_t motiontype;
    int32_t motionbone;
    float linearmovement[3];
    int32_t automoveposindex;
    int32_t automoveangleindex;
    float bbmin[3];
    float bbmax[3];
    int32_t numblends;
    int32_t animindex;
    int32_t blendtype[2];
    float blendstart[2];
    float blendend[2];
    int32_t blendparent;
    int32_t seqgroup;
    int32_t entrynode;
    int32_t exitnode;
    int32_t nodeflags;
    int32_t nextseq;
};
static_assert(sizeof(StudioSeqDesc) == 176, "StudioSeqDesc size mismatch");

struct StudioAnim {
    uint16_t offset[6];
};
static_assert(sizeof(StudioAnim) == 12, "StudioAnim size mismatch");

union StudioAnimValue {
    struct {
        uint8_t valid;
        uint8_t total;
    } num;
    int16_t value;
};
static_assert(sizeof(StudioAnimValue) == 2, "StudioAnimValue size mismatch");

struct StudioBodyPart {
    char name[64];
    int32_t nummodels;
    int32_t base;
    int32_t modelindex;
};
static_assert(sizeof(StudioBodyPart) == 76, "StudioBodyPart size mismatch");

struct StudioTexture {
    char name[64];
    int32_t flags;
    int32_t width;
    int32_t height;
    int32_t index;
};
static_assert(sizeof(StudioTexture) == 80, "StudioTexture size mismatch");

struct StudioModel {
    char name[64];
    int32_t type;
    float boundingradius;
    int32_t nummesh;
    int32_t meshindex;
    int32_t numverts;
    int32_t vertinfoindex;
    int32_t vertindex;
    int32_t numnorms;
    int32_t norminfoindex;
    int32_t normindex;
    int32_t numgroups;
    int32_t groupindex;
};
static_assert(sizeof(StudioModel) == 112, "StudioModel size mismatch");

struct StudioMesh {
    int32_t numtris;
    int32_t triindex;
    int32_t skinref;
    int32_t numnorms;
    int32_t normindex;
};
static_assert(sizeof(StudioMesh) == 20, "StudioMesh size mismatch");

// GoldSrc BSP30 structures
enum BspLumpId : int32_t {
    kLumpEntities = 0,
    kLumpPlanes = 1,
    kLumpTextures = 2,
    kLumpVertexes = 3,
    kLumpVisibility = 4,
    kLumpNodes = 5,
    kLumpTexinfo = 6,
    kLumpFaces = 7,
    kLumpLighting = 8,
    kLumpClipnodes = 9,
    kLumpLeafs = 10,
    kLumpMarksurfaces = 11,
    kLumpEdges = 12,
    kLumpSurfedges = 13,
    kLumpModels = 14,
    kHeaderLumps = 15
};

struct BspLump {
    int32_t fileofs;
    int32_t filelen;
};

struct BspHeader {
    int32_t version;
    BspLump lumps[kHeaderLumps];
};
static_assert(sizeof(BspHeader) == 124, "BspHeader size mismatch");

struct BspPlane {
    float normal[3];
    float dist;
    int32_t type;
};
static_assert(sizeof(BspPlane) == 20, "BspPlane size mismatch");

struct BspEdge {
    uint16_t v[2];
};
static_assert(sizeof(BspEdge) == 4, "BspEdge size mismatch");

struct BspFace {
    int16_t planenum;
    int16_t side;
    int32_t firstedge;
    int16_t numedges;
    int16_t texinfo;
    uint8_t styles[4];
    int32_t lightofs;
};
static_assert(sizeof(BspFace) == 20, "BspFace size mismatch");

struct BspTexInfo {
    float vecs[2][4];
    int32_t miptex;
    int32_t flags;
};
static_assert(sizeof(BspTexInfo) == 40, "BspTexInfo size mismatch");

struct BspModel {
    float mins[3];
    float maxs[3];
    float origin[3];
    int32_t headnode[4];
    int32_t visleafs;
    int32_t firstface;
    int32_t numfaces;
};
static_assert(sizeof(BspModel) == 64, "BspModel size mismatch");

#pragma pack(pop)

} // namespace ragdoll
