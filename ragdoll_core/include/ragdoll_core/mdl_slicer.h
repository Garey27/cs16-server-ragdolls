#pragma once

#include "ragdoll_core/types.h"
#include <cstdint>
#include <string>
#include <vector>

namespace ragdoll {

struct MdlSliceResult {
    bool ok = false;
    std::string error;
    SlicedModelMeta meta;
    std::vector<uint8_t> outputMdlBytes;
    std::string suggestedFilename; // e.g. "leet_a1b2c3d4.mdl"
};

class MdlSlicer {
public:
    // Slice an MDL v10 buffer in memory.
    // externalTexBytes may be empty; if source MDL has numtextures == 0 and externalTexBytes is non-empty,
    // textures & skin tables are merged from externalTexBytes (e.g. "<stem>T.mdl").
    static MdlSliceResult SliceFromMemory(
        const uint8_t* srcData,
        size_t srcSize,
        const std::string& skinName,
        const uint8_t* externalTexData = nullptr,
        size_t externalTexSize = 0);

    // Convenience helper to read a .mdl (and optional sibling *T.mdl) from disk and slice it.
    static MdlSliceResult SliceFromFile(const std::string& srcMdlPath, const std::string& skinNameOverride = "");

    // Quick check if raw MDL buffer has a humanoid skeleton suitable for ragdoll slicing.
    static bool IsHumanoidMdl(const uint8_t* srcData, size_t srcSize);

    // Classify a single bone name into RagdollPartId, or -1 if unrecognized.
    static int32_t ClassifyBoneName(const std::string& boneName);

    // Evaluate world bone transforms for a given source MDL buffer and entity state.
    // Pass sequence < 0 to evaluate the raw StudioBone::value[0..5] neutral bind T-pose (anim = nullptr).
    // Pass gaitSequence >= 0 to override lower-body bones using CS 1.6 gait animation on 9-blend upper-body sequences.
    static bool EvaluatePose(
        const uint8_t* mdlData,
        size_t mdlSize,
        const Vec3& entityOrigin,
        const Vec3& entityNetAnglesDeg,
        int32_t sequence,
        float frame0to255,
        const uint8_t controller[4],
        const uint8_t blending[2],
        std::vector<Mat3x4>& outBoneWorld,
        int32_t gaitSequence = -1,
        float gaitFrame0to255 = 0.0f);

    // Verify a generated MDL binary obeys GoldSrc Mod_LoadStudioModel invariants.
    static bool ValidateGeneratedMdl(const uint8_t* data, size_t size, std::string* outError = nullptr);
};

} // namespace ragdoll
