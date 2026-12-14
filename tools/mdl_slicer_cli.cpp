#include "ragdoll_core/mdl_slicer.h"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("Usage: mdl_slicer_cli <input.mdl> [output_dir_or_file]\n");
        return 1;
    }

    const std::string inPath = argv[1];
    const auto t0 = std::chrono::steady_clock::now();
    auto res = ragdoll::MdlSlicer::SliceFromFile(inPath);
    const auto t1 = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (!res.ok) {
        std::fprintf(stderr, "ERROR slicing '%s': %s\n", inPath.c_str(), res.error.c_str());
        return 2;
    }

    const size_t srcSize = std::filesystem::file_size(inPath);
    std::printf("Sliced '%s' in %.2f ms\n", inPath.c_str(), ms);
    std::printf("  Source size: %zu bytes -> Output size: %zu bytes (%.1f%%)\n",
        srcSize, res.outputMdlBytes.size(),
        srcSize > 0 ? (100.0 * static_cast<double>(res.outputMdlBytes.size()) / static_cast<double>(srcSize)) : 0.0);
    std::printf("  Suggested filename: models/ragdolls/%s (CRC32=%08x, bones=%zu)\n",
        res.suggestedFilename.c_str(), res.meta.sourceCrc32, res.meta.bones.size());

    std::printf("  Parts (%d submodels in single $bodygroup):\n", ragdoll::kRagdollPartCount);
    for (int32_t p = 0; p < ragdoll::kRagdollPartCount; ++p) {
        const auto& spec = res.meta.parts[p];
        const char* anchorName = (spec.anchorBone >= 0 && static_cast<size_t>(spec.anchorBone) < res.meta.bones.size())
            ? res.meta.bones[spec.anchorBone].name.c_str()
            : "?";
        std::printf("    body=%2d %-11s anchor=%-20s verts=%4d tris=%4d cap=(r=%.1f, hl=%.1f)\n",
            p, ragdoll::GetRagdollPartName(p), anchorName,
            spec.vertexCount, spec.triangleCount, spec.capsuleRadius, spec.capsuleHalfLength);
    }

    if (argc >= 3) {
        std::filesystem::path outTarget(argv[2]);
        std::filesystem::path outFile = outTarget;
        if (outTarget.extension() != ".mdl") {
            std::filesystem::create_directories(outTarget);
            outFile = outTarget / res.suggestedFilename;
        } else if (outTarget.has_parent_path()) {
            std::filesystem::create_directories(outTarget.parent_path());
        }

        std::ofstream ofs(outFile, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            std::fprintf(stderr, "ERROR: could not write '%s'\n", outFile.string().c_str());
            return 3;
        }
        ofs.write(reinterpret_cast<const char*>(res.outputMdlBytes.data()),
            static_cast<std::streamsize>(res.outputMdlBytes.size()));
        ofs.close();
        std::printf("  Wrote '%s'\n", outFile.string().c_str());
    }

    return 0;
}
