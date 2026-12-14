#include "ragdoll_core/bsp_extractor.h"
#include "ragdoll_core/math_utils.h"
#include "ragdoll_core/studio_format.h"

#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <string>

namespace ragdoll {

namespace {

bool ValidateLump(size_t bspSize, const BspLump& lump, size_t elemSize, size_t& outCount) {
    if (lump.fileofs < 0 || lump.filelen < 0) return false;
    if (static_cast<size_t>(lump.fileofs) + static_cast<size_t>(lump.filelen) > bspSize) return false;
    outCount = static_cast<size_t>(lump.filelen) / elemSize;
    return true;
}

bool IsNonSolidBspTextureName(const char* rawName) {
    if (!rawName || !*rawName) return false;
    char lower[17] = {};
    for (int i = 0; i < 16 && rawName[i] != '\0'; ++i) {
        lower[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(rawName[i])));
    }
    if (lower[0] == '!') return true; // GoldSrc water / slime / lava turbulent surfaces
    if (std::strncmp(lower, "aaatrigger", 10) == 0) return true;
    if (std::strncmp(lower, "origin", 6) == 0) return true;
    if (std::strcmp(lower, "clip") == 0) return true;
    if (std::strcmp(lower, "null") == 0) return true;
    if (std::strncmp(lower, "{invisible", 10) == 0) return true;
    return false;
}

bool AppendModelFaces(
    const uint8_t* bspData,
    size_t bspSize,
    int32_t modelIndex,
    const Mat3x4& worldXform,
    BspCollisionMesh& ioMesh,
    std::string* outError) {
    if (!bspData || bspSize < sizeof(BspHeader)) {
        if (outError) *outError = "BSP buffer too small";
        return false;
    }
    const auto* hdr = reinterpret_cast<const BspHeader*>(bspData);
    if (hdr->version != kBspVersion) {
        if (outError) *outError = "Unsupported BSP version (expected 30)";
        return false;
    }

    size_t numVerts = 0, numEdges = 0, numSurfEdges = 0, numFaces = 0, numPlanes = 0, numModels = 0;
    if (!ValidateLump(bspSize, hdr->lumps[kLumpVertexes], sizeof(float) * 3, numVerts) ||
        !ValidateLump(bspSize, hdr->lumps[kLumpEdges], sizeof(BspEdge), numEdges) ||
        !ValidateLump(bspSize, hdr->lumps[kLumpSurfedges], sizeof(int32_t), numSurfEdges) ||
        !ValidateLump(bspSize, hdr->lumps[kLumpFaces], sizeof(BspFace), numFaces) ||
        !ValidateLump(bspSize, hdr->lumps[kLumpPlanes], sizeof(BspPlane), numPlanes) ||
        !ValidateLump(bspSize, hdr->lumps[kLumpModels], sizeof(BspModel), numModels)) {
        if (outError) *outError = "Corrupt BSP lump bounds";
        return false;
    }

    if (modelIndex < 0 || static_cast<size_t>(modelIndex) >= numModels) {
        if (outError) *outError = "BSP submodel index out of range";
        return false;
    }

    const auto* verts = reinterpret_cast<const Vec3*>(bspData + hdr->lumps[kLumpVertexes].fileofs);
    const auto* edges = reinterpret_cast<const BspEdge*>(bspData + hdr->lumps[kLumpEdges].fileofs);
    const auto* surfedges = reinterpret_cast<const int32_t*>(bspData + hdr->lumps[kLumpSurfedges].fileofs);
    const auto* faces = reinterpret_cast<const BspFace*>(bspData + hdr->lumps[kLumpFaces].fileofs);
    const auto* planes = reinterpret_cast<const BspPlane*>(bspData + hdr->lumps[kLumpPlanes].fileofs);
    const auto* models = reinterpret_cast<const BspModel*>(bspData + hdr->lumps[kLumpModels].fileofs);

    // Optional texture filtering (skip liquid '!*', aaatrigger, origin, clip, null faces)
    size_t numTexinfo = 0;
    const BspTexInfo* texinfos = nullptr;
    if (ValidateLump(bspSize, hdr->lumps[kLumpTexinfo], sizeof(BspTexInfo), numTexinfo) && numTexinfo > 0) {
        texinfos = reinterpret_cast<const BspTexInfo*>(bspData + hdr->lumps[kLumpTexinfo].fileofs);
    }

    const BspLump& texLump = hdr->lumps[kLumpTextures];
    const uint8_t* texBase = nullptr;
    size_t texLumpLen = 0;
    int32_t numMiptex = 0;
    const int32_t* miptexOfs = nullptr;
    if (texLump.fileofs >= 0 && texLump.filelen >= static_cast<int32_t>(sizeof(int32_t)) &&
        static_cast<size_t>(texLump.fileofs) + static_cast<size_t>(texLump.filelen) <= bspSize) {
        texBase = bspData + texLump.fileofs;
        texLumpLen = static_cast<size_t>(texLump.filelen);
        std::memcpy(&numMiptex, texBase, sizeof(int32_t));
        if (numMiptex > 0 &&
            sizeof(int32_t) + static_cast<size_t>(numMiptex) * sizeof(int32_t) <= texLumpLen) {
            miptexOfs = reinterpret_cast<const int32_t*>(texBase + sizeof(int32_t));
        } else {
            numMiptex = 0;
        }
    }

    auto isFaceNonSolid = [&](const BspFace& face) -> bool {
        if (!texinfos || !miptexOfs || face.texinfo < 0 || static_cast<size_t>(face.texinfo) >= numTexinfo) {
            return false;
        }
        const int32_t mtIdx = texinfos[face.texinfo].miptex;
        if (mtIdx < 0 || mtIdx >= numMiptex) return false;
        const int32_t ofs = miptexOfs[mtIdx];
        if (ofs < 0 || static_cast<size_t>(ofs) + 16 > texLumpLen) return false;
        const char* texName = reinterpret_cast<const char*>(texBase + ofs);
        return IsNonSolidBspTextureName(texName);
    };

    const BspModel& bm = models[modelIndex];
    if (bm.numfaces <= 0 || bm.firstface < 0 ||
        static_cast<size_t>(bm.firstface + bm.numfaces) > numFaces) {
        return true;
    }

    const uint32_t baseVertexOffset = static_cast<uint32_t>(ioMesh.vertices.size() / 3);
    if (modelIndex == 0 && baseVertexOffset == 0) {
        // Worldspawn: bulk copy all map vertices directly once
        ioMesh.vertices.reserve(numVerts * 3);
        for (size_t i = 0; i < numVerts; ++i) {
            const Vec3 p = TransformPoint(worldXform, verts[i]);
            ioMesh.vertices.push_back(p.x);
            ioMesh.vertices.push_back(p.y);
            ioMesh.vertices.push_back(p.z);
        }
    }

    auto resolveEdgeVertex = [&](int32_t surfEdgeIdx) -> int32_t {
        if (surfEdgeIdx < 0 || static_cast<size_t>(surfEdgeIdx) >= numSurfEdges) return -1;
        const int32_t se = surfedges[surfEdgeIdx];
        if (se >= 0) {
            if (static_cast<size_t>(se) >= numEdges) return -1;
            return static_cast<int32_t>(edges[se].v[0]);
        } else {
            const size_t eIdx = static_cast<size_t>(-se);
            if (eIdx >= numEdges) return -1;
            return static_cast<int32_t>(edges[eIdx].v[1]);
        }
    };

    const bool useDirectIndices = (modelIndex == 0 && baseVertexOffset == 0);

    for (int32_t fi = 0; fi < bm.numfaces; ++fi) {
        const BspFace& face = faces[bm.firstface + fi];
        if (face.numedges < 3) continue;
        if (face.planenum < 0 || static_cast<size_t>(face.planenum) >= numPlanes) continue;
        if (isFaceNonSolid(face)) continue;

        const BspPlane& plane = planes[face.planenum];
        Vec3 outwardNormal{plane.normal[0], plane.normal[1], plane.normal[2]};
        if (face.side != 0) {
            outwardNormal = -outwardNormal;
        }
        outwardNormal = Normalize(TransformVector(worldXform, outwardNormal));

        std::vector<uint32_t> polyIdx;
        polyIdx.reserve(static_cast<size_t>(face.numedges));

        bool validPoly = true;
        for (int32_t e = 0; e < face.numedges; ++e) {
            const int32_t vi = resolveEdgeVertex(face.firstedge + e);
            if (vi < 0 || static_cast<size_t>(vi) >= numVerts) {
                validPoly = false;
                break;
            }
            if (useDirectIndices) {
                polyIdx.push_back(static_cast<uint32_t>(vi));
            } else {
                const uint32_t newIdx = static_cast<uint32_t>(ioMesh.vertices.size() / 3);
                const Vec3 p = TransformPoint(worldXform, verts[vi]);
                ioMesh.vertices.push_back(p.x);
                ioMesh.vertices.push_back(p.y);
                ioMesh.vertices.push_back(p.z);
                polyIdx.push_back(newIdx);
            }
        }
        if (!validPoly || polyIdx.size() < 3) continue;

        // Fan-triangulate polygon, strictly enforcing CCW winding around outwardNormal
        // (required by Delirium's one-sided nm_world_add_mesh collision!).
        const uint32_t i0 = polyIdx[0];
        const Vec3 v0{ioMesh.vertices[i0 * 3 + 0], ioMesh.vertices[i0 * 3 + 1], ioMesh.vertices[i0 * 3 + 2]};
        for (size_t k = 1; k + 1 < polyIdx.size(); ++k) {
            uint32_t i1 = polyIdx[k];
            uint32_t i2 = polyIdx[k + 1];
            const Vec3 v1{ioMesh.vertices[i1 * 3 + 0], ioMesh.vertices[i1 * 3 + 1], ioMesh.vertices[i1 * 3 + 2]};
            const Vec3 v2{ioMesh.vertices[i2 * 3 + 0], ioMesh.vertices[i2 * 3 + 1], ioMesh.vertices[i2 * 3 + 2]};
            const Vec3 triCross = Cross(v1 - v0, v2 - v0);
            if (LengthSq(triCross) < 1e-6f) continue;

            if (Dot(triCross, outwardNormal) < 0.0f) {
                std::swap(i1, i2);
            }
            ioMesh.indices.push_back(i0);
            ioMesh.indices.push_back(i1);
            ioMesh.indices.push_back(i2);
        }
    }

    return true;
}

} // namespace

bool BspExtractor::ExtractFromMemory(
    const uint8_t* bspData,
    size_t bspSize,
    BspCollisionMesh& outMesh,
    bool includeAllSubmodels,
    std::string* outError) {
    outMesh.vertices.clear();
    outMesh.indices.clear();

    if (!AppendModelFaces(bspData, bspSize, 0, Mat3x4::Identity(), outMesh, outError)) {
        return false;
    }

    if (includeAllSubmodels) {
        const auto* hdr = reinterpret_cast<const BspHeader*>(bspData);
        const size_t numModels = static_cast<size_t>(hdr->lumps[kLumpModels].filelen) / sizeof(BspModel);
        const auto* models = reinterpret_cast<const BspModel*>(bspData + hdr->lumps[kLumpModels].fileofs);
        for (size_t m = 1; m < numModels; ++m) {
            Mat3x4 xform = Mat3x4::Identity();
            xform.m[0][3] = models[m].origin[0];
            xform.m[1][3] = models[m].origin[1];
            xform.m[2][3] = models[m].origin[2];
            AppendModelFaces(bspData, bspSize, static_cast<int32_t>(m), xform, outMesh, nullptr);
        }
    }

    return !outMesh.Empty();
}

bool BspExtractor::ExtractFromFile(
    const std::string& bspPath,
    BspCollisionMesh& outMesh,
    bool includeAllSubmodels,
    std::string* outError) {
    std::ifstream ifs(bspPath, std::ios::binary | std::ios::ate);
    if (!ifs) {
        if (outError) *outError = "Failed to open BSP file: " + bspPath;
        return false;
    }
    const auto sz = ifs.tellg();
    if (sz <= 0) {
        if (outError) *outError = "Empty BSP file: " + bspPath;
        return false;
    }
    std::vector<uint8_t> bytes(static_cast<size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    if (!ifs.read(reinterpret_cast<char*>(bytes.data()), sz)) {
        if (outError) *outError = "Failed to read BSP file: " + bspPath;
        return false;
    }
    return ExtractFromMemory(bytes.data(), bytes.size(), outMesh, includeAllSubmodels, outError);
}

bool BspExtractor::AppendBrushSubmodel(
    const uint8_t* bspData,
    size_t bspSize,
    int32_t submodelIndex,
    const Vec3& entityOrigin,
    const Vec3& entityAnglesDeg,
    BspCollisionMesh& ioMesh) {
    Mat3x4 xform = Mat3x4::Identity();
    const float ang[3] = {entityAnglesDeg.x, entityAnglesDeg.y, entityAnglesDeg.z};
    GoldSrcAngleMatrix(ang, xform);
    xform.m[0][3] = entityOrigin.x;
    xform.m[1][3] = entityOrigin.y;
    xform.m[2][3] = entityOrigin.z;
    return AppendModelFaces(bspData, bspSize, submodelIndex, xform, ioMesh, nullptr);
}

} // namespace ragdoll
