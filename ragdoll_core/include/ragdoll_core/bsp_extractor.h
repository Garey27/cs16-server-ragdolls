#pragma once

#include "ragdoll_core/types.h"
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ragdoll {

struct BspCollisionMesh {
    // Interleaved x, y, z positions in GoldSrc units (3 floats per vertex)
    std::vector<float> vertices;
    // Outward-facing CCW triangle indices (3 uint32_t per triangle)
    std::vector<uint32_t> indices;

    int32_t VertexCount() const { return static_cast<int32_t>(vertices.size() / 3); }
    int32_t TriangleCount() const { return static_cast<int32_t>(indices.size() / 3); }
    bool Empty() const { return indices.empty(); }
};

class BspExtractor {
public:
    // Extract worldspawn (model 0) triangle mesh from raw BSP30 bytes in memory.
    // Optionally appends all additional brush submodels at their default model origin.
    static bool ExtractFromMemory(
        const uint8_t* bspData,
        size_t bspSize,
        BspCollisionMesh& outMesh,
        bool includeAllSubmodels = false,
        std::string* outError = nullptr);

    // Convenience helper loading a .bsp from disk.
    static bool ExtractFromFile(
        const std::string& bspPath,
        BspCollisionMesh& outMesh,
        bool includeAllSubmodels = false,
        std::string* outError = nullptr);

    // Append a specific brush submodel (*1, *2, ...) transformed by an entity's world origin & angles.
    static bool AppendBrushSubmodel(
        const uint8_t* bspData,
        size_t bspSize,
        int32_t submodelIndex,
        const Vec3& entityOrigin,
        const Vec3& entityAnglesDeg,
        BspCollisionMesh& ioMesh);
};

} // namespace ragdoll
