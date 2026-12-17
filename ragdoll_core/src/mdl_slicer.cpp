#include "ragdoll_core/mdl_slicer.h"
#include "ragdoll_core/math_utils.h"
#include "ragdoll_core/studio_format.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <unordered_map>

namespace ragdoll {

namespace {

constexpr int32_t kStudioLooping = 0x0001;

struct RawTriCorner {
    Vec3 pos;
    Vec3 norm;
    int32_t bone = 0;
    int32_t part = kPartPelvis;
    int16_t s = 0;
    int16_t t = 0;
};

struct RawTri {
    RawTriCorner c[3];
    int32_t skinref = 0;
};

std::string ToLowerAscii(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::vector<std::string> TokenizeBoneName(const std::string& name) {
    std::vector<std::string> tokens;
    std::string cur;
    for (char ch : name) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch)) {
            cur.push_back(static_cast<char>(std::tolower(uch)));
        } else if (!cur.empty()) {
            tokens.push_back(cur);
            cur.clear();
        }
    }
    if (!cur.empty()) {
        tokens.push_back(cur);
    }
    return tokens;
}

bool HasToken(const std::vector<std::string>& toks, const char* needle) {
    for (const auto& t : toks) {
        if (t == needle) return true;
    }
    return false;
}

bool ContainsAny(const std::string& lower, const std::initializer_list<const char*>& needles) {
    for (const char* n : needles) {
        if (lower.find(n) != std::string::npos) return true;
    }
    return false;
}

void EvalAnimBone(
    const StudioBone& bone,
    const StudioAnim* anim,
    int32_t frame,
    float frac,
    Vec3& outPos,
    Quat& outQuat) {
    auto evalChannel = [&](int ch, float& v1, float& v2) {
        v1 = bone.value[ch];
        v2 = bone.value[ch];
        if (!anim || anim->offset[ch] == 0) {
            return;
        }
        const auto* pav = reinterpret_cast<const StudioAnimValue*>(
            reinterpret_cast<const uint8_t*>(anim) + anim->offset[ch]);
        int k = std::max(0, frame);
        int safety = 0;
        while (pav->num.total <= k && safety++ < 4096) {
            if (pav->num.total == 0) {
                k = 0;
                break;
            }
            k -= pav->num.total;
            pav += pav->num.valid + 1;
        }
        if (pav->num.valid == 0) {
            return;
        }
        if (pav->num.valid > k) {
            v1 = bone.value[ch] + static_cast<float>(pav[k + 1].value) * bone.scale[ch];
            if (pav->num.valid > k + 1) {
                v2 = bone.value[ch] + static_cast<float>(pav[k + 2].value) * bone.scale[ch];
            } else if (pav->num.total > k + 1) {
                v2 = v1;
            } else {
                v2 = bone.value[ch] + static_cast<float>(pav[pav->num.valid + 2].value) * bone.scale[ch];
            }
        } else {
            v1 = bone.value[ch] + static_cast<float>(pav[pav->num.valid].value) * bone.scale[ch];
            if (pav->num.total > k + 1) {
                v2 = v1;
            } else {
                v2 = bone.value[ch] + static_cast<float>(pav[pav->num.valid + 2].value) * bone.scale[ch];
            }
        }
    };

    for (int j = 0; j < 3; ++j) {
        float p1 = 0.0f, p2 = 0.0f;
        evalChannel(j, p1, p2);
        outPos[j] = p1 * (1.0f - frac) + p2 * frac;
    }

    float a1[3], a2[3];
    for (int j = 0; j < 3; ++j) {
        evalChannel(j + 3, a1[j], a2[j]);
    }
    Quat q1, q2;
    AngleQuaternionRad(a1, q1);
    if (std::fabs(a1[0] - a2[0]) > 1e-6f || std::fabs(a1[1] - a2[1]) > 1e-6f || std::fabs(a1[2] - a2[2]) > 1e-6f) {
        AngleQuaternionRad(a2, q2);
        outQuat = QuatSlerp(q1, q2, frac);
    } else {
        outQuat = q1;
    }
}

void Align4(std::vector<uint8_t>& buf) {
    while (buf.size() % 4 != 0) {
        buf.push_back(0);
    }
}

template <typename T>
int32_t AppendStruct(std::vector<uint8_t>& buf, const T& val) {
    Align4(buf);
    const int32_t ofs = static_cast<int32_t>(buf.size());
    const auto* p = reinterpret_cast<const uint8_t*>(&val);
    buf.insert(buf.end(), p, p + sizeof(T));
    return ofs;
}

template <typename T>
int32_t AppendArray(std::vector<uint8_t>& buf, const T* data, size_t count) {
    Align4(buf);
    const int32_t ofs = static_cast<int32_t>(buf.size());
    if (count > 0) {
        const auto* p = reinterpret_cast<const uint8_t*>(data);
        buf.insert(buf.end(), p, p + sizeof(T) * count);
    }
    return ofs;
}

struct PartWeightSpec {
    float massKg;
    float defaultRadius;
};

constexpr PartWeightSpec kDefaultPartSpecs[kRagdollPartCount] = {
    {12.0f, 5.5f}, // Pelvis
    {22.0f, 6.5f}, // Torso
    {5.0f,  4.2f}, // Head
    {3.5f,  3.0f}, // LUpperArm
    {2.5f,  2.5f}, // LForearm
    {3.5f,  3.0f}, // RUpperArm
    {2.5f,  2.5f}, // RForearm
    {9.0f,  4.0f}, // LThigh
    {5.0f,  3.2f}, // LCalf
    {9.0f,  4.0f}, // RThigh
    {5.0f,  3.2f}, // RCalf
};

bool ReadFileBytes(const std::filesystem::path& p, std::vector<uint8_t>& out) {
    std::ifstream ifs(p, std::ios::binary | std::ios::ate);
    if (!ifs) return false;
    const auto sz = ifs.tellg();
    if (sz <= 0) return false;
    out.resize(static_cast<size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    return static_cast<bool>(ifs.read(reinterpret_cast<char*>(out.data()), sz));
}

struct QuantKey3 {
    int32_t x, y, z;
    bool operator==(const QuantKey3& o) const {
        return x == o.x && y == o.y && z == o.z;
    }
};

struct QuantKey3Hash {
    size_t operator()(const QuantKey3& k) const {
        uint64_t h = static_cast<uint32_t>(k.x);
        h = (h * 0x9E3779B185EBCA87ULL) ^ static_cast<uint32_t>(k.y);
        h = (h * 0x9E3779B185EBCA87ULL) ^ static_cast<uint32_t>(k.z);
        return static_cast<size_t>(h ^ (h >> 32));
    }
};

struct BuiltSubmodel {
    std::string name;
    std::vector<Vec3> verts;
    std::vector<Vec3> norms;
    struct MeshData {
        int32_t skinref = 0;
        int32_t numtris = 0;
        int32_t numnorms = 0;
        int32_t normStart = 0;
        std::vector<int16_t> tricmds;
    };
    std::vector<MeshData> meshes;
    float boundingRadius = 16.0f;
};

BuiltSubmodel BuildSubmodelFromTriangles(
    const std::string& name,
    const std::vector<RawTri>& tris,
    const Mat3x4& worldToPart) {
    BuiltSubmodel out;
    out.name = name;

    // If a limb has no triangles at all (unusual custom model), emit a tiny degenerate placeholder triangle
    // so GoldSrc never sees a zero-mesh/zero-vertex submodel.
    std::vector<RawTri> localTris = tris;
    if (localTris.empty()) {
        RawTri dummy{};
        dummy.skinref = 0;
        dummy.c[0] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0, 0, 0, 0};
        dummy.c[1] = {{0.1f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0, 0, 0, 0};
        dummy.c[2] = {{0.0f, 0.1f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0, 0, 0, 0};
        localTris.push_back(dummy);
    }

    // Transform all corners into part-local space first and group by skinref so each mesh owns a
    // strictly contiguous slice of the submodel's normal table (required by GoldSrc R_GLStudioDrawPoints
    // and R_StudioDrawPoints, matching Valve studiomdl/write.c:429-518).
    std::map<int32_t, std::vector<RawTri>> trisBySkin;
    for (auto& tri : localTris) {
        for (int k = 0; k < 3; ++k) {
            tri.c[k].pos = TransformPoint(worldToPart, tri.c[k].pos);
            tri.c[k].norm = Normalize(TransformVector(worldToPart, tri.c[k].norm));
        }
        trisBySkin[tri.skinref].push_back(tri);
    }

    // Weld vertices (submodel-wide) & normals (per-mesh), increasing epsilon if needed to stay <= 2048
    const float vertEpsilons[] = {0.002f, 0.02f, 0.08f, 0.25f, 0.6f, 1.5f};
    const float normEpsilons[] = {0.01f, 0.04f, 0.1f, 0.25f, 0.5f, 1.0f};

    struct IndexedTri {
        int16_t v[3];
        int16_t n[3];
        int16_t s[3];
        int16_t t[3];
    };

    std::vector<Vec3> verts;
    std::vector<Vec3> norms;
    std::vector<BuiltSubmodel::MeshData> builtMeshes;

    for (size_t pass = 0; pass < std::size(vertEpsilons); ++pass) {
        const bool isLastPass = (pass + 1 == std::size(vertEpsilons));
        const float ve = vertEpsilons[pass];
        const float ne = normEpsilons[pass];
        verts.clear();
        norms.clear();
        builtMeshes.clear();

        std::unordered_map<QuantKey3, int16_t, QuantKey3Hash> vmap;
        vmap.reserve(localTris.size());

        auto makeKey = [](const Vec3& p, float eps) -> QuantKey3 {
            return {
                static_cast<int32_t>(std::lround(p.x / eps)),
                static_cast<int32_t>(std::lround(p.y / eps)),
                static_cast<int32_t>(std::lround(p.z / eps))
            };
        };

        auto addVert = [&](const QuantKey3& key, const Vec3& p) -> int16_t {
            auto it = vmap.find(key);
            if (it != vmap.end()) return it->second;
            int16_t idx = static_cast<int16_t>(verts.size());
            verts.push_back(p);
            vmap.emplace(key, idx);
            return idx;
        };

        bool overflow = false;
        for (const auto& [skinref, skinTris] : trisBySkin) {
            std::unordered_map<QuantKey3, int16_t, QuantKey3Hash> nmap;
            nmap.reserve(skinTris.size());
            const int32_t meshNormStart = static_cast<int32_t>(norms.size());

            auto addNorm = [&](const QuantKey3& key, const Vec3& n) -> int16_t {
                auto it = nmap.find(key);
                if (it != nmap.end()) return it->second;
                int16_t idx = static_cast<int16_t>(norms.size());
                norms.push_back(n);
                nmap.emplace(key, idx);
                return idx;
            };

            std::vector<IndexedTri> mtris;
            mtris.reserve(skinTris.size());

            for (const auto& tri : skinTris) {
                QuantKey3 vKeys[3];
                QuantKey3 nKeys[3];
                for (int k = 0; k < 3; ++k) {
                    vKeys[k] = makeKey(tri.c[k].pos, ve);
                    nKeys[k] = makeKey(tri.c[k].norm, ne);
                }

                if (isLastPass) {
                    size_t newV = 0;
                    size_t newN = 0;
                    for (int k = 0; k < 3; ++k) {
                        if (vmap.find(vKeys[k]) == vmap.end()) {
                            bool dupInTri = false;
                            for (int j = 0; j < k; ++j) {
                                if (vKeys[j] == vKeys[k]) { dupInTri = true; break; }
                            }
                            if (!dupInTri) ++newV;
                        }
                        if (nmap.find(nKeys[k]) == nmap.end()) {
                            bool dupInTri = false;
                            for (int j = 0; j < k; ++j) {
                                if (nKeys[j] == nKeys[k]) { dupInTri = true; break; }
                            }
                            if (!dupInTri) ++newN;
                        }
                    }
                    if (verts.size() + newV > static_cast<size_t>(kMaxStudioVerts) ||
                        norms.size() + newN > static_cast<size_t>(kMaxStudioVerts)) {
                        continue;
                    }
                }

                IndexedTri itri{};
                for (int k = 0; k < 3; ++k) {
                    itri.v[k] = addVert(vKeys[k], tri.c[k].pos);
                    itri.n[k] = addNorm(nKeys[k], tri.c[k].norm);
                    itri.s[k] = tri.c[k].s;
                    itri.t[k] = tri.c[k].t;
                }
                if (!isLastPass &&
                    (verts.size() > static_cast<size_t>(kMaxStudioVerts) ||
                     norms.size() > static_cast<size_t>(kMaxStudioVerts))) {
                    overflow = true;
                    break;
                }
                mtris.push_back(itri);
            }

            if (overflow) {
                break;
            }
            if (mtris.empty()) {
                continue;
            }

            BuiltSubmodel::MeshData md;
            md.skinref = skinref;
            md.numtris = static_cast<int32_t>(mtris.size());
            md.normStart = meshNormStart;
            md.numnorms = static_cast<int32_t>(norms.size()) - meshNormStart;
            md.tricmds.reserve(mtris.size() * 13 + 1);
            for (const auto& t : mtris) {
                // Emit as 3-vertex GL_TRIANGLE_STRIP (+3)
                md.tricmds.push_back(3);
                for (int k = 0; k < 3; ++k) {
                    md.tricmds.push_back(t.v[k]);
                    md.tricmds.push_back(t.n[k]);
                    md.tricmds.push_back(t.s[k]);
                    md.tricmds.push_back(t.t[k]);
                }
            }
            md.tricmds.push_back(0); // terminator
            builtMeshes.push_back(std::move(md));
        }

        if (!overflow) {
            break;
        }
    }

    // Safety fallback if every triangle was skipped (should never happen since first tri uses <=3 verts/norms)
    if (builtMeshes.empty() || verts.empty() || norms.empty()) {
        verts = {{0.0f, 0.0f, 0.0f}, {0.1f, 0.0f, 0.0f}, {0.0f, 0.1f, 0.0f}};
        norms = {{0.0f, 0.0f, 1.0f}};
        BuiltSubmodel::MeshData md;
        md.skinref = 0;
        md.numtris = 1;
        md.normStart = 0;
        md.numnorms = 1;
        md.tricmds = {3, 0, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 0};
        builtMeshes.clear();
        builtMeshes.push_back(std::move(md));
    }

    float maxRadiusSq = 1.0f;
    for (const auto& v : verts) {
        maxRadiusSq = std::max(maxRadiusSq, LengthSq(v));
    }
    out.boundingRadius = std::sqrt(maxRadiusSq);
    out.verts = std::move(verts);
    out.norms = std::move(norms);
    out.meshes = std::move(builtMeshes);

    return out;
}

} // namespace

int32_t MdlSlicer::ClassifyBoneName(const std::string& boneName) {
    // Trim leading whitespace before checking Valve/CS helper bone prefixes ("-- L Knee", "-- R Elbow", etc.)
    size_t firstNonSpace = 0;
    while (firstNonSpace < boneName.size() &&
           std::isspace(static_cast<unsigned char>(boneName[firstNonSpace]))) {
        ++firstNonSpace;
    }
    const std::string trimmed = boneName.substr(firstNonSpace);
    const std::string lower = ToLowerAscii(trimmed);
    const auto toks = TokenizeBoneName(trimmed);
    if (toks.empty()) {
        return -1;
    }

    // Smooth/helper/twist/butt bones inherit their true parent bone's partId in Pass 2
    if ((trimmed.size() >= 2 && trimmed[0] == '-' && trimmed[1] == '-') ||
        ContainsAny(lower, {"smooth", "twist", "roll", "helper"}) ||
        HasToken(toks, "butt")) {
        return -1;
    }

    // Determine side (left / right)
    bool isLeft = HasToken(toks, "l") || HasToken(toks, "left") ||
                  lower.find("_l_") != std::string::npos || lower.find(" l ") != std::string::npos ||
                  (lower.size() >= 2 && lower.compare(lower.size() - 2, 2, "_l") == 0) ||
                  (lower.size() >= 2 && lower.compare(0, 2, "l_") == 0);
    bool isRight = HasToken(toks, "r") || HasToken(toks, "right") ||
                   lower.find("_r_") != std::string::npos || lower.find(" r ") != std::string::npos ||
                   (lower.size() >= 2 && lower.compare(lower.size() - 2, 2, "_r") == 0) ||
                   (lower.size() >= 2 && lower.compare(0, 2, "r_") == 0);

    // Explicitly check head before torso (keep "neck" in kPartTorso because Valve's Bip01 Neck
    // is the collarbone parent of both Bip01 L/R Clavicle while head vertices live on Bip01 Head!)
    if (ContainsAny(lower, {"head", "skull", "jaw", "face", "helmet"})) {
        return kPartHead;
    }

    // Limbs with left/right side
    if (isLeft || isRight) {
        if (ContainsAny(lower, {"clavicle", "collar", "scapula"})) {
            return kPartTorso;
        }
        if (ContainsAny(lower, {"forearm", "lowarm", "arm2", "hand", "wrist", "finger", "thumb", "palm", "elbow"})) {
            return isLeft ? kPartLForearm : kPartRForearm;
        }
        if (ContainsAny(lower, {"upperarm", "uparm", "bicep", "arm1", "arm", "shoulder"})) {
            return isLeft ? kPartLUpperArm : kPartRUpperArm;
        }
        if (ContainsAny(lower, {"calf", "shin", "lowleg", "leg2", "foot", "ankle", "toe", "knee", "heel"})) {
            return isLeft ? kPartLCalf : kPartRCalf;
        }
        if (ContainsAny(lower, {"thigh", "upleg", "leg1", "leg", "hip"})) {
            return isLeft ? kPartLThigh : kPartRThigh;
        }
    }

    // Core spine, neck collar & pelvis
    if (ContainsAny(lower, {"spine", "chest", "torso", "rib", "sternum", "abdomen", "waist", "clavicle", "neck"})) {
        return kPartTorso;
    }
    if (ContainsAny(lower, {"pelvis", "hips", "buttocks", "root"}) || lower == "bip01" || lower == "bip02") {
        return kPartPelvis;
    }

    return -1;
}

bool MdlSlicer::IsHumanoidMdl(const uint8_t* srcData, size_t srcSize) {
    if (!srcData || srcSize < sizeof(StudioHdr)) return false;
    const auto* hdr = reinterpret_cast<const StudioHdr*>(srcData);
    if (hdr->id != kStudioMagic || hdr->version != kStudioVersion) return false;
    if (hdr->numbones <= 0 || hdr->numbones > kMaxStudioBones) return false;
    if (hdr->boneindex <= 0 ||
        static_cast<size_t>(hdr->boneindex) + static_cast<size_t>(hdr->numbones) * sizeof(StudioBone) > srcSize) {
        return false;
    }

    const auto* bones = reinterpret_cast<const StudioBone*>(srcData + hdr->boneindex);
    uint32_t mask = 0;
    for (int32_t i = 0; i < hdr->numbones; ++i) {
        std::string bname(bones[i].name, strnlen(bones[i].name, sizeof(bones[i].name)));
        const int32_t part = ClassifyBoneName(bname);
        if (part >= 0 && part < kRagdollPartCount) {
            mask |= (1u << part);
        }
    }
    const bool hasCore = (mask & (1u << kPartPelvis)) && (mask & (1u << kPartTorso)) && (mask & (1u << kPartHead));
    const bool hasArms = (mask & (1u << kPartLUpperArm)) && (mask & (1u << kPartRUpperArm));
    const bool hasLegs = (mask & (1u << kPartLThigh)) && (mask & (1u << kPartRThigh));
    return hasCore && hasArms && hasLegs;
}

bool MdlSlicer::EvaluatePose(
    const uint8_t* mdlData,
    size_t mdlSize,
    const Vec3& entityOrigin,
    const Vec3& entityNetAnglesDeg,
    int32_t sequence,
    float frame0to255,
    const uint8_t /*controller*/[4],
    const uint8_t blending[2],
    std::vector<Mat3x4>& outBoneWorld,
    int32_t gaitSequence,
    float gaitFrame0to255) {
    if (!mdlData || mdlSize < sizeof(StudioHdr)) return false;
    const auto* hdr = reinterpret_cast<const StudioHdr*>(mdlData);
    if (hdr->id != kStudioMagic || hdr->version != kStudioVersion) return false;
    if (hdr->numbones <= 0 || hdr->numbones > kMaxStudioBones) return false;
    if (static_cast<size_t>(hdr->boneindex) + static_cast<size_t>(hdr->numbones) * sizeof(StudioBone) > mdlSize) {
        return false;
    }

    const int32_t nBones = hdr->numbones;
    const auto* bones = reinterpret_cast<const StudioBone*>(mdlData + hdr->boneindex);

    auto calcFrameParams = [](const StudioSeqDesc* seq, float frame255, int32_t& outFrame, float& outFrac) {
        outFrame = 0;
        outFrac = 0.0f;
        if (seq && seq->numframes > 1) {
            float f = (std::clamp(frame255, 0.0f, 255.0f) * static_cast<float>(seq->numframes - 1)) / 256.0f;
            f = std::clamp(f, 0.0f, static_cast<float>(seq->numframes - 1) - 0.001f);
            outFrame = static_cast<int32_t>(f);
            outFrac = f - static_cast<float>(outFrame);
        }
    };

    auto evalSeqBlend = [&](
        const StudioSeqDesc* seq,
        int32_t blendIdx,
        int32_t frameInt,
        float frac,
        std::vector<Vec3>& outPos,
        std::vector<Quat>& outQ) {
        outPos.resize(static_cast<size_t>(nBones));
        outQ.resize(static_cast<size_t>(nBones));
        const StudioAnim* anim = nullptr;
        if (seq && seq->seqgroup == 0 && seq->animindex > 0 && blendIdx >= 0) {
            const size_t animOfs = static_cast<size_t>(seq->animindex) +
                static_cast<size_t>(blendIdx) * static_cast<size_t>(nBones) * sizeof(StudioAnim);
            if (animOfs + static_cast<size_t>(nBones) * sizeof(StudioAnim) <= mdlSize) {
                anim = reinterpret_cast<const StudioAnim*>(mdlData + animOfs);
            }
        }
        for (int32_t i = 0; i < nBones; ++i) {
            EvalAnimBone(bones[i], anim ? &anim[i] : nullptr, frameInt, frac, outPos[i], outQ[i]);
        }
    };

    auto slerpBoneArrays = [&](
        std::vector<Vec3>& posA,
        std::vector<Quat>& qA,
        const std::vector<Vec3>& posB,
        const std::vector<Quat>& qB,
        float t) {
        const float w = std::clamp(t, 0.0f, 1.0f);
        for (int32_t i = 0; i < nBones; ++i) {
            posA[i] = Lerp(posA[i], posB[i], w);
            qA[i] = QuatSlerp(qA[i], qB[i], w);
        }
    };

    std::vector<Vec3> bonePos;
    std::vector<Quat> boneQ;

    const StudioSeqDesc* primarySeq = nullptr;
    if (sequence < 0) {
        // Neutral bind T-pose from raw StudioBone::value[0..5] (anim = nullptr)
        evalSeqBlend(nullptr, 0, 0, 0.0f, bonePos, boneQ);
    } else if (hdr->numseq > 0 && hdr->seqindex > 0) {
        const int32_t clampedSeq = std::clamp(sequence, 0, hdr->numseq - 1);
        const size_t seqOfs = static_cast<size_t>(hdr->seqindex) + static_cast<size_t>(clampedSeq) * sizeof(StudioSeqDesc);
        if (seqOfs + sizeof(StudioSeqDesc) <= mdlSize) {
            primarySeq = reinterpret_cast<const StudioSeqDesc*>(mdlData + seqOfs);
        }
        int32_t frameInt = 0;
        float frac = 0.0f;
        calcFrameParams(primarySeq, frame0to255, frameInt, frac);

        if (primarySeq && primarySeq->numblends == 9) {
            // CS 1.6 9-way upper-body aim blending (matches ReGameDLL_CS animation.cpp:1049-1142)
            float s = blending ? static_cast<float>(blending[0]) : 127.0f;
            float t = blending ? static_cast<float>(blending[1]) : 127.0f;
            int32_t b00 = 0, b10 = 1, b01 = 3, b11 = 4;
            if (s <= 127.0f) {
                s = s * 2.0f;
                if (t <= 127.0f) {
                    t = t * 2.0f;
                    b00 = 0; b10 = 1; b01 = 3; b11 = 4;
                } else {
                    t = 2.0f * (t - 127.0f);
                    b00 = 3; b10 = 4; b01 = 6; b11 = 7;
                }
            } else {
                s = 2.0f * (s - 127.0f);
                if (t <= 127.0f) {
                    t = t * 2.0f;
                    b00 = 1; b10 = 2; b01 = 4; b11 = 5;
                } else {
                    t = 2.0f * (t - 127.0f);
                    b00 = 4; b10 = 5; b01 = 7; b11 = 8;
                }
            }
            s /= 255.0f;
            t /= 255.0f;

            std::vector<Vec3> pos2, pos3, pos4;
            std::vector<Quat> q2, q3, q4;
            evalSeqBlend(primarySeq, b00, frameInt, frac, bonePos, boneQ);
            evalSeqBlend(primarySeq, b10, frameInt, frac, pos2, q2);
            evalSeqBlend(primarySeq, b01, frameInt, frac, pos3, q3);
            evalSeqBlend(primarySeq, b11, frameInt, frac, pos4, q4);
            slerpBoneArrays(bonePos, boneQ, pos2, q2, s);
            slerpBoneArrays(pos3, q3, pos4, q4, s);
            slerpBoneArrays(bonePos, boneQ, pos3, q3, t);
        } else if (primarySeq && primarySeq->numblends > 1) {
            const float b = (blending ? static_cast<float>(blending[0]) : 0.0f) / 255.0f;
            std::vector<Vec3> pos2;
            std::vector<Quat> q2;
            evalSeqBlend(primarySeq, 0, frameInt, frac, bonePos, boneQ);
            evalSeqBlend(primarySeq, 1, frameInt, frac, pos2, q2);
            slerpBoneArrays(bonePos, boneQ, pos2, q2, b);
        } else {
            evalSeqBlend(primarySeq, 0, frameInt, frac, bonePos, boneQ);
        }

        // CS 1.6 lower-body gait override for 9-blend upper-body aim sequences (animation.cpp:1144-1173)
        if (primarySeq && primarySeq->numblends == 9 && gaitSequence >= 0 && gaitSequence < hdr->numseq) {
            const size_t gaitOfs = static_cast<size_t>(hdr->seqindex) +
                static_cast<size_t>(gaitSequence) * sizeof(StudioSeqDesc);
            if (gaitOfs + sizeof(StudioSeqDesc) <= mdlSize) {
                const auto* gaitSeq = reinterpret_cast<const StudioSeqDesc*>(mdlData + gaitOfs);
                int32_t gFrameInt = 0;
                float gFrac = 0.0f;
                calcFrameParams(gaitSeq, gaitFrame0to255, gFrameInt, gFrac);
                std::vector<Vec3> gaitPos;
                std::vector<Quat> gaitQ;
                evalSeqBlend(gaitSeq, 0, gFrameInt, gFrac, gaitPos, gaitQ);

                std::vector<bool> isUpper(static_cast<size_t>(nBones), false);
                for (int32_t i = 0; i < nBones; ++i) {
                    const std::string lowName = ToLowerAscii(std::string(bones[i].name, strnlen(bones[i].name, sizeof(bones[i].name))));
                    const int32_t par = bones[i].parent;
                    std::string parLow;
                    if (par >= 0 && par < nBones) {
                        parLow = ToLowerAscii(std::string(bones[par].name, strnlen(bones[par].name, sizeof(bones[par].name))));
                    }
                    if (lowName == "bip01 spine" || lowName == "bip02 spine") {
                        isUpper[i] = true;
                    } else if (parLow == "bip01 pelvis" || parLow == "bip02 pelvis") {
                        isUpper[i] = false;
                    } else if (par >= 0 && par < i) {
                        isUpper[i] = isUpper[par];
                    }
                    if (!isUpper[i]) {
                        bonePos[i] = gaitPos[i];
                        boneQ[i] = gaitQ[i];
                    }
                }
            }
        }
    } else {
        evalSeqBlend(nullptr, 0, 0, 0.0f, bonePos, boneQ);
    }

    Mat3x4 rootMat = Mat3x4::Identity();
    const float ang[3] = {entityNetAnglesDeg.x, entityNetAnglesDeg.y, entityNetAnglesDeg.z};
    StudioAnglesToMatrix(ang, rootMat);
    rootMat.m[0][3] = entityOrigin.x;
    rootMat.m[1][3] = entityOrigin.y;
    rootMat.m[2][3] = entityOrigin.z;

    outBoneWorld.resize(static_cast<size_t>(nBones));
    for (int32_t i = 0; i < nBones; ++i) {
        Mat3x4 localMat;
        QuaternionMatrix(boneQ[i], localMat);
        localMat.m[0][3] = bonePos[i].x;
        localMat.m[1][3] = bonePos[i].y;
        localMat.m[2][3] = bonePos[i].z;

        const int32_t parent = bones[i].parent;
        if (parent >= 0 && parent < i) {
            outBoneWorld[i] = ConcatTransforms(outBoneWorld[parent], localMat);
        } else {
            outBoneWorld[i] = ConcatTransforms(rootMat, localMat);
        }
    }
    return true;
}

MdlSliceResult MdlSlicer::SliceFromMemory(
    const uint8_t* srcData,
    size_t srcSize,
    const std::string& skinName,
    const uint8_t* externalTexData,
    size_t externalTexSize) {
    MdlSliceResult result;
    if (!srcData || srcSize < sizeof(StudioHdr)) {
        result.error = "Source MDL buffer too small";
        return result;
    }

    const auto* hdr = reinterpret_cast<const StudioHdr*>(srcData);
    if (hdr->id != kStudioMagic || hdr->version != kStudioVersion) {
        result.error = "Invalid GoldSrc MDL v10 header";
        return result;
    }
    if (!IsHumanoidMdl(srcData, srcSize)) {
        result.error = "Model does not appear to have a humanoid skeleton";
        return result;
    }

    const uint32_t crc = ComputeCrc32(srcData, srcSize);
    result.meta.sourceName = skinName;
    result.meta.sourceCrc32 = crc;
    result.meta.sourceMdlBytes.assign(srcData, srcData + srcSize);

    char fnameBuf[128];
    std::string cleanSkin = skinName.empty() ? "player" : skinName;
    for (char& ch : cleanSkin) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (!std::isalnum(uch) && ch != '_' && ch != '-') ch = '_';
    }
    std::snprintf(fnameBuf, sizeof(fnameBuf), "%s_v3_%08x.mdl", cleanSkin.c_str(), crc);
    result.suggestedFilename = fnameBuf;

    // 1. Evaluate neutral SMD bind T-pose (sequence = -1 -> raw StudioBone::value[0..5], anim = nullptr)
    //    Fall back to sequence 0 only if a custom model has collapsed/zero StudioBone::value offsets.
    std::vector<Mat3x4> refBones;
    const uint8_t zeroCtrl[4] = {127, 127, 127, 127};
    const uint8_t zeroBlend[2] = {127, 127};
    if (!EvaluatePose(srcData, srcSize, {0, 0, 0}, {0, 0, 0}, -1, 0.0f, zeroCtrl, zeroBlend, refBones)) {
        if (!EvaluatePose(srcData, srcSize, {0, 0, 0}, {0, 0, 0}, 0, 0.0f, zeroCtrl, zeroBlend, refBones)) {
            result.error = "Failed to evaluate reference bone pose";
            return result;
        }
    } else {
        Vec3 bMin{1e9f, 1e9f, 1e9f}, bMax{-1e9f, -1e9f, -1e9f};
        for (const auto& m : refBones) {
            const Vec3 t = m.Translation();
            bMin.x = std::min(bMin.x, t.x); bMin.y = std::min(bMin.y, t.y); bMin.z = std::min(bMin.z, t.z);
            bMax.x = std::max(bMax.x, t.x); bMax.y = std::max(bMax.y, t.y); bMax.z = std::max(bMax.z, t.z);
        }
        if (Length(bMax - bMin) < 20.0f) {
            EvaluatePose(srcData, srcSize, {0, 0, 0}, {0, 0, 0}, 0, 0.0f, zeroCtrl, zeroBlend, refBones);
        }
    }

    // 2. Classify every bone into one of the 11 parts + parent inheritance
    const auto* srcBones = reinterpret_cast<const StudioBone*>(srcData + hdr->boneindex);
    result.meta.bones.resize(hdr->numbones);
    for (int32_t i = 0; i < hdr->numbones; ++i) {
        BoneMeta& bm = result.meta.bones[i];
        bm.name = std::string(srcBones[i].name, strnlen(srcBones[i].name, sizeof(srcBones[i].name)));
        bm.parent = srcBones[i].parent;
        bm.refWorld = refBones[i];
        bm.partId = ClassifyBoneName(bm.name);
    }
    // Pass 2: propagate from parent for unrecognized accessory/helper bones
    for (int32_t i = 0; i < hdr->numbones; ++i) {
        if (result.meta.bones[i].partId < 0) {
            int32_t p = result.meta.bones[i].parent;
            int guard = 0;
            while (p >= 0 && p < hdr->numbones && guard++ < 128) {
                if (result.meta.bones[p].partId >= 0) {
                    result.meta.bones[i].partId = result.meta.bones[p].partId;
                    break;
                }
                p = result.meta.bones[p].parent;
            }
            if (result.meta.bones[i].partId < 0) {
                result.meta.bones[i].partId = kPartPelvis;
            }
        }
    }

    // 3. Pick primary anchor bone for each of the 11 parts
    std::array<int32_t, kRagdollPartCount> anchorBones;
    anchorBones.fill(-1);

    auto pickAnchor = [&](int32_t part, const std::initializer_list<const char*>& preferredSubstrings) {
        for (const char* sub : preferredSubstrings) {
            for (int32_t i = 0; i < hdr->numbones; ++i) {
                if (result.meta.bones[i].partId == part) {
                    const std::string low = ToLowerAscii(result.meta.bones[i].name);
                    if (low.find(sub) != std::string::npos) {
                        anchorBones[part] = i;
                        return;
                    }
                }
            }
        }
        // Fallback: shallowest bone in that part
        for (int32_t i = 0; i < hdr->numbones; ++i) {
            if (result.meta.bones[i].partId == part) {
                anchorBones[part] = i;
                return;
            }
        }
    };

    pickAnchor(kPartPelvis, {"pelvis", "hips", "buttocks", "bip01"});
    pickAnchor(kPartTorso, {"spine2", "spine3", "spine1", "spine", "chest", "torso"});
    pickAnchor(kPartHead, {"head", "neck"});
    pickAnchor(kPartLUpperArm, {"upperarm", "uparm", "bicep", "arm"});
    pickAnchor(kPartLForearm, {"forearm", "lowarm", "hand"});
    pickAnchor(kPartRUpperArm, {"upperarm", "uparm", "bicep", "arm"});
    pickAnchor(kPartRForearm, {"forearm", "lowarm", "hand"});
    pickAnchor(kPartLThigh, {"thigh", "upleg", "leg"});
    pickAnchor(kPartLCalf, {"calf", "shin", "lowleg", "foot"});
    pickAnchor(kPartRThigh, {"thigh", "upleg", "leg"});
    pickAnchor(kPartRCalf, {"calf", "shin", "lowleg", "foot"});

    for (int32_t p = 0; p < kRagdollPartCount; ++p) {
        if (anchorBones[p] < 0) {
            const int32_t par = GetRagdollPartParent(p);
            anchorBones[p] = (par >= 0 && anchorBones[par] >= 0) ? anchorBones[par] : 0;
        }
    }

    // 3b. Pick true transition jointBone for each child part (shallowest non-helper bone in part p
    //     whose parent bone belongs to parentPart / outside part p, e.g. Spine, Neck, UpperArm, Thigh)
    std::array<int32_t, kRagdollPartCount> jointBones = anchorBones;
    for (int32_t p = 1; p < kRagdollPartCount; ++p) {
        const int32_t parPart = GetRagdollPartParent(p);
        int32_t foundExact = -1;
        int32_t foundAny = -1;
        for (int32_t i = 0; i < hdr->numbones; ++i) {
            if (result.meta.bones[i].partId != p) continue;
            if (ClassifyBoneName(result.meta.bones[i].name) != p) continue; // skip helper bones
            const int32_t parBone = result.meta.bones[i].parent;
            if (parBone >= 0 && parBone < hdr->numbones) {
                const int32_t parBonePart = result.meta.bones[parBone].partId;
                if (parBonePart == parPart && foundExact < 0) {
                    foundExact = i;
                    break;
                }
                if (parBonePart != p && foundAny < 0) {
                    foundAny = i;
                }
            }
        }
        if (foundExact >= 0) jointBones[p] = foundExact;
        else if (foundAny >= 0) jointBones[p] = foundAny;
    }

    // Use the anatomical base-of-neck bone (e.g. "Bip01 Neck", parent of "Bip01 Head") as kPartHead's
    // joint pivot while keeping "neck" classified in kPartTorso so clavicles stay contiguous.
    if (jointBones[kPartHead] >= 0 && jointBones[kPartHead] < hdr->numbones) {
        const int32_t headParent = result.meta.bones[jointBones[kPartHead]].parent;
        if (headParent >= 0 && headParent < hdr->numbones) {
            const std::string hpLow = ToLowerAscii(result.meta.bones[headParent].name);
            if (hpLow.find("neck") != std::string::npos && hpLow.find("smooth") == std::string::npos) {
                jointBones[kPartHead] = headParent;
            }
        }
    }

    // 4. Decode all triangles from all bodyparts (submodel 0 of each bodypart)
    std::vector<RawTri> allTris;
    if (hdr->numbodyparts <= 0 || hdr->bodypartindex <= 0) {
        result.error = "Source MDL has no bodyparts";
        return result;
    }

    const auto* bodyparts = reinterpret_cast<const StudioBodyPart*>(srcData + hdr->bodypartindex);
    for (int32_t bp = 0; bp < hdr->numbodyparts; ++bp) {
        if (bodyparts[bp].nummodels <= 0 || bodyparts[bp].modelindex <= 0) continue;
        if (static_cast<size_t>(bodyparts[bp].modelindex) + sizeof(StudioModel) > srcSize) continue;

        // Pick first non-empty submodel (normally 0)
        const auto* models = reinterpret_cast<const StudioModel*>(srcData + bodyparts[bp].modelindex);
        const StudioModel* sub = &models[0];
        if (sub->nummesh <= 0 || sub->numverts <= 0) continue;

        const auto* verts = reinterpret_cast<const Vec3*>(srcData + sub->vertindex);
        const auto* vertBones = srcData + sub->vertinfoindex;
        const auto* norms = reinterpret_cast<const Vec3*>(srcData + sub->normindex);
        const auto* normBones = srcData + sub->norminfoindex;
        const auto* meshes = reinterpret_cast<const StudioMesh*>(srcData + sub->meshindex);

        auto makeCorner = [&](int16_t vi, int16_t ni, int16_t s, int16_t t) -> RawTriCorner {
            RawTriCorner c{};
            const int32_t vIdx = std::clamp<int32_t>(vi, 0, std::max(0, sub->numverts - 1));
            const int32_t nIdx = std::clamp<int32_t>(ni, 0, std::max(0, sub->numnorms - 1));
            const int32_t vb = std::clamp<int32_t>(vertBones[vIdx], 0, hdr->numbones - 1);
            const int32_t nb = std::clamp<int32_t>(normBones[nIdx], 0, hdr->numbones - 1);
            c.pos = TransformPoint(refBones[vb], verts[vIdx]);
            c.norm = Normalize(TransformVector(refBones[nb], norms[nIdx]));
            c.bone = vb;
            c.part = result.meta.bones[vb].partId;
            c.s = s;
            c.t = t;
            return c;
        };

        for (int32_t m = 0; m < sub->nummesh; ++m) {
            if (meshes[m].triindex <= 0 || static_cast<size_t>(meshes[m].triindex) >= srcSize) continue;
            const auto* ptricmds = reinterpret_cast<const int16_t*>(srcData + meshes[m].triindex);
            const auto* endPtr = reinterpret_cast<const int16_t*>(srcData + srcSize);

            while (ptricmds < endPtr) {
                int16_t cmd = *ptricmds++;
                if (cmd == 0) break;

                if (cmd < 0) {
                    const int count = -cmd;
                    if (ptricmds + count * 4 > endPtr) break;
                    if (count >= 3) {
                        RawTriCorner c0 = makeCorner(ptricmds[0], ptricmds[1], ptricmds[2], ptricmds[3]);
                        ptricmds += 4;
                        RawTriCorner c1 = makeCorner(ptricmds[0], ptricmds[1], ptricmds[2], ptricmds[3]);
                        ptricmds += 4;
                        for (int k = 2; k < count; ++k) {
                            RawTriCorner c2 = makeCorner(ptricmds[0], ptricmds[1], ptricmds[2], ptricmds[3]);
                            ptricmds += 4;
                            RawTri tri{};
                            tri.c[0] = c0;
                            tri.c[1] = c1;
                            tri.c[2] = c2;
                            tri.skinref = meshes[m].skinref;
                            allTris.push_back(tri);
                            c1 = c2;
                        }
                    } else {
                        ptricmds += count * 4;
                    }
                } else {
                    const int count = cmd;
                    if (ptricmds + count * 4 > endPtr) break;
                    if (count >= 3) {
                        RawTriCorner c0 = makeCorner(ptricmds[0], ptricmds[1], ptricmds[2], ptricmds[3]);
                        ptricmds += 4;
                        RawTriCorner c1 = makeCorner(ptricmds[0], ptricmds[1], ptricmds[2], ptricmds[3]);
                        ptricmds += 4;
                        bool odd = false;
                        for (int k = 2; k < count; ++k) {
                            RawTriCorner c2 = makeCorner(ptricmds[0], ptricmds[1], ptricmds[2], ptricmds[3]);
                            ptricmds += 4;
                            RawTri tri{};
                            tri.c[0] = c0;
                            tri.c[1] = c1;
                            tri.c[2] = c2;
                            tri.skinref = meshes[m].skinref;
                            allTris.push_back(tri);
                            if (odd) c1 = c2;
                            else c0 = c2;
                            odd = !odd;
                        }
                    } else {
                        ptricmds += count * 4;
                    }
                }
            }
        }
    }

    if (allTris.empty()) {
        result.error = "Source MDL decoded 0 triangles";
        return result;
    }

    // 5. Partition triangles into the 11 parts via watertight t=0.5 midpoint clipping
    //    and collect oriented cut boundary edges for 2-stage spherical ball-joint domes
    std::array<std::vector<RawTri>, kRagdollPartCount> partTris;
    struct CutEdge {
        RawTriCorner a;
        RawTriCorner b;
        int32_t skinref;
        float windingSign;
    };
    std::map<std::pair<int32_t, int32_t>, std::vector<CutEdge>> cutBoundaries;

    auto getJointPivotBetween = [&](int32_t pa, int32_t pb) -> Vec3 {
        if (GetRagdollPartParent(pa) == pb) return refBones[jointBones[pa]].Translation();
        if (GetRagdollPartParent(pb) == pa) return refBones[jointBones[pb]].Translation();
        return (refBones[jointBones[pa]].Translation() + refBones[jointBones[pb]].Translation()) * 0.5f;
    };

    auto lerpCorner = [](const RawTriCorner& a, const RawTriCorner& b, float t, int32_t partOverride) -> RawTriCorner {
        RawTriCorner out{};
        out.pos = Lerp(a.pos, b.pos, t);
        Vec3 n = Lerp(a.norm, b.norm, t);
        out.norm = (LengthSq(n) > 1e-6f) ? Normalize(n) : a.norm;
        out.bone = (t < 0.5f) ? a.bone : b.bone;
        out.part = partOverride;
        out.s = static_cast<int16_t>(std::lround(static_cast<float>(a.s) * (1.0f - t) + static_cast<float>(b.s) * t));
        out.t = static_cast<int16_t>(std::lround(static_cast<float>(a.t) * (1.0f - t) + static_cast<float>(b.t) * t));
        return out;
    };

    auto computeTriWindingSign = [](const RawTri& tri) -> float {
        const Vec3 crossN = Cross(tri.c[1].pos - tri.c[0].pos, tri.c[2].pos - tri.c[0].pos);
        const Vec3 avgN = tri.c[0].norm + tri.c[1].norm + tri.c[2].norm;
        return (Dot(crossN, avgN) >= 0.0f) ? 1.0f : -1.0f;
    };

    for (const auto& tri : allTris) {
        const int32_t p0 = tri.c[0].part;
        const int32_t p1 = tri.c[1].part;
        const int32_t p2 = tri.c[2].part;

        if (p0 == p1 && p1 == p2) {
            partTris[p0].push_back(tri);
            continue;
        }

        const float wSign = computeTriWindingSign(tri);

        if (p0 == p1 || p1 == p2 || p0 == p2) {
            // 2 corners in maj, 1 corner in min: rotate indices cyclically to preserve exact winding!
            int minIdx = 2;
            if (p1 == p2) minIdx = 0;
            else if (p0 == p2) minIdx = 1;

            const int i0 = (minIdx + 1) % 3;
            const int i1 = (minIdx + 2) % 3;
            const int i2 = minIdx;

            const RawTriCorner& c0 = tri.c[i0];
            const RawTriCorner& c1 = tri.c[i1];
            const RawTriCorner& c2 = tri.c[i2];
            const int32_t maj = c0.part;
            const int32_t minP = c2.part;

            const RawTriCorner m12Maj = lerpCorner(c1, c2, 0.5f, maj);
            const RawTriCorner m20Maj = lerpCorner(c2, c0, 0.5f, maj);
            RawTriCorner m12Min = m12Maj; m12Min.part = minP; m12Min.bone = c2.bone;
            RawTriCorner m20Min = m20Maj; m20Min.part = minP; m20Min.bone = c2.bone;

            RawTri tMaj1{{c0, c1, m12Maj}, tri.skinref};
            RawTri tMaj2{{c0, m12Maj, m20Maj}, tri.skinref};
            RawTri tMin{{m20Min, m12Min, c2}, tri.skinref};
            partTris[maj].push_back(tMaj1);
            partTris[maj].push_back(tMaj2);
            partTris[minP].push_back(tMin);

            cutBoundaries[{maj, minP}].push_back({m20Maj, m12Maj, tri.skinref, wSign});
            cutBoundaries[{minP, maj}].push_back({m12Min, m20Min, tri.skinref, wSign});
        } else {
            // All 3 corners belong to distinct parts: split via edge midpoints & centroid
            const RawTriCorner& c0 = tri.c[0];
            const RawTriCorner& c1 = tri.c[1];
            const RawTriCorner& c2 = tri.c[2];

            RawTriCorner cen{};
            cen.pos = (c0.pos + c1.pos + c2.pos) / 3.0f;
            Vec3 cn = c0.norm + c1.norm + c2.norm;
            cen.norm = (LengthSq(cn) > 1e-6f) ? Normalize(cn) : c0.norm;
            cen.s = static_cast<int16_t>(std::lround((c0.s + c1.s + c2.s) / 3.0f));
            cen.t = static_cast<int16_t>(std::lround((c0.t + c1.t + c2.t) / 3.0f));

            const RawTriCorner m01_0 = lerpCorner(c0, c1, 0.5f, p0);
            const RawTriCorner m20_0 = lerpCorner(c2, c0, 0.5f, p0);
            RawTriCorner cen0 = cen; cen0.part = p0; cen0.bone = c0.bone;
            partTris[p0].push_back({{c0, m01_0, cen0}, tri.skinref});
            partTris[p0].push_back({{c0, cen0, m20_0}, tri.skinref});
            cutBoundaries[{p0, p1}].push_back({m01_0, cen0, tri.skinref, wSign});
            cutBoundaries[{p0, p2}].push_back({cen0, m20_0, tri.skinref, wSign});

            const RawTriCorner m12_1 = lerpCorner(c1, c2, 0.5f, p1);
            const RawTriCorner m01_1 = lerpCorner(c0, c1, 0.5f, p1);
            RawTriCorner cen1 = cen; cen1.part = p1; cen1.bone = c1.bone;
            partTris[p1].push_back({{c1, m12_1, cen1}, tri.skinref});
            partTris[p1].push_back({{c1, cen1, m01_1}, tri.skinref});
            cutBoundaries[{p1, p2}].push_back({m12_1, cen1, tri.skinref, wSign});
            cutBoundaries[{p1, p0}].push_back({cen1, m01_1, tri.skinref, wSign});

            const RawTriCorner m20_2 = lerpCorner(c2, c0, 0.5f, p2);
            const RawTriCorner m12_2 = lerpCorner(c1, c2, 0.5f, p2);
            RawTriCorner cen2 = cen; cen2.part = p2; cen2.bone = c2.bone;
            partTris[p2].push_back({{c2, m20_2, cen2}, tri.skinref});
            partTris[p2].push_back({{c2, cen2, m12_2}, tri.skinref});
            cutBoundaries[{p2, p0}].push_back({m20_2, cen2, tri.skinref, wSign});
            cutBoundaries[{p2, p1}].push_back({cen2, m12_2, tri.skinref, wSign});
        }
    }

    // 6. Compute per-part reference frames & tight Bullet capsule bounds BEFORE adding ball-joint domes
    //    so dome overlaps do not inflate capsule lengths or shift part AABB centers
    result.meta.presentPartsMask = 0;
    for (int32_t p = 0; p < kRagdollPartCount; ++p) {
        PartSpec& spec = result.meta.parts[p];
        spec.partId = p;
        spec.parentPart = GetRagdollPartParent(p);
        spec.anchorBone = anchorBones[p];
        spec.jointBone = jointBones[p];
        spec.massKg = kDefaultPartSpecs[p].massKg;
        spec.jointPivotWorld = refBones[spec.jointBone].Translation();

        // Compute AABB of vertices belonging to this part in reference model space
        Vec3 bbMin{1e9f, 1e9f, 1e9f};
        Vec3 bbMax{-1e9f, -1e9f, -1e9f};
        if (!partTris[p].empty()) {
            result.meta.presentPartsMask |= (1u << p);
            for (const auto& tri : partTris[p]) {
                for (int k = 0; k < 3; ++k) {
                    const Vec3& v = tri.c[k].pos;
                    bbMin.x = std::min(bbMin.x, v.x);
                    bbMin.y = std::min(bbMin.y, v.y);
                    bbMin.z = std::min(bbMin.z, v.z);
                    bbMax.x = std::max(bbMax.x, v.x);
                    bbMax.y = std::max(bbMax.y, v.y);
                    bbMax.z = std::max(bbMax.z, v.z);
                }
            }
        } else {
            const Vec3 c = spec.jointPivotWorld;
            bbMin = c - Vec3{3.0f, 3.0f, 3.0f};
            bbMax = c + Vec3{3.0f, 3.0f, 3.0f};
        }

        const Vec3 centerWorld = (bbMin + bbMax) * 0.5f;

        // Part reference world frame: anchor bone rotation + geometric center translation
        spec.refPartWorld = refBones[spec.anchorBone];
        spec.refPartWorld.m[0][3] = centerWorld.x;
        spec.refPartWorld.m[1][3] = centerWorld.y;
        spec.refPartWorld.m[2][3] = centerWorld.z;

        // Precompute anchorToPartLocal = Inverse(refBone[anchor]) * refPartWorld
        spec.anchorToPartLocal = ConcatTransforms(InverseRigid(refBones[spec.anchorBone]), spec.refPartWorld);

        // Compute tight local extents in part-local coordinates for capsule sizing
        const Mat3x4 worldToPart = InverseRigid(spec.refPartWorld);
        Vec3 lMin{1e9f, 1e9f, 1e9f};
        Vec3 lMax{-1e9f, -1e9f, -1e9f};
        if (!partTris[p].empty()) {
            for (const auto& tri : partTris[p]) {
                for (int k = 0; k < 3; ++k) {
                    const Vec3 lp = TransformPoint(worldToPart, tri.c[k].pos);
                    lMin.x = std::min(lMin.x, lp.x);
                    lMin.y = std::min(lMin.y, lp.y);
                    lMin.z = std::min(lMin.z, lp.z);
                    lMax.x = std::max(lMax.x, lp.x);
                    lMax.y = std::max(lMax.y, lp.y);
                    lMax.z = std::max(lMax.z, lp.z);
                }
            }
        } else {
            lMin = {-3.0f, -3.0f, -3.0f};
            lMax = {3.0f, 3.0f, 3.0f};
        }

        const Vec3 halfExt = (lMax - lMin) * 0.5f;
        int majorAxis = 0;
        if (halfExt.y > halfExt[majorAxis]) majorAxis = 1;
        if (halfExt.z > halfExt[majorAxis]) majorAxis = 2;

        spec.capsuleAxisLocal = {0.0f, 0.0f, 0.0f};
        spec.capsuleAxisLocal[majorAxis] = 1.0f;

        const float minorA = halfExt[(majorAxis + 1) % 3];
        const float minorB = halfExt[(majorAxis + 2) % 3];
        spec.capsuleRadius = std::clamp((minorA + minorB) * 0.45f, 2.2f, 7.5f);
        spec.capsuleHalfLength = std::max(1.0f, halfExt[majorAxis] - spec.capsuleRadius * 0.5f);
    }

    // 6b. Compute exact parent/child local socket vectors for 0.000-gap kinematic pinning
    for (int32_t p = 1; p < kRagdollPartCount; ++p) {
        PartSpec& spec = result.meta.parts[p];
        if (spec.parentPart >= 0 && spec.parentPart < kRagdollPartCount) {
            const Mat3x4 invParent = InverseRigid(result.meta.parts[spec.parentPart].refPartWorld);
            const Mat3x4 invChild = InverseRigid(spec.refPartWorld);
            spec.socketInParentLocal = TransformPoint(invParent, spec.jointPivotWorld);
            spec.pivotInChildLocal = TransformPoint(invChild, spec.jointPivotWorld);
        }
    }

    // 6c. Extrude 2-stage overlapping spherical ball-joint domes on every cut boundary ring
    //     so joints stay watertight at 0 deg and overlap smoothly like ball-and-socket joints up to 90 deg
    for (const auto& [pairKey, edges] : cutBoundaries) {
        if (edges.size() < 3) continue;
        const int32_t partOwn = pairKey.first;
        const int32_t partOther = pairKey.second;
        const Vec3 pivot = getJointPivotBetween(partOwn, partOther);

        Vec3 ringCenter{};
        double sumS = 0.0, sumT = 0.0;
        float sumWinding = 0.0f;
        for (const auto& e : edges) {
            ringCenter += e.a.pos;
            ringCenter += e.b.pos;
            sumS += static_cast<double>(e.a.s) + static_cast<double>(e.b.s);
            sumT += static_cast<double>(e.a.t) + static_cast<double>(e.b.t);
            sumWinding += e.windingSign;
        }
        const float denom = static_cast<float>(edges.size() * 2);
        ringCenter = ringCenter / denom;
        const int16_t avgS = static_cast<int16_t>(std::lround(sumS / denom));
        const int16_t avgT = static_cast<int16_t>(std::lround(sumT / denom));
        const float domWinding = (sumWinding >= 0.0f) ? 1.0f : -1.0f;

        float sumRadius = 0.0f;
        for (const auto& e : edges) {
            sumRadius += Length(e.a.pos - ringCenter);
            sumRadius += Length(e.b.pos - ringCenter);
        }
        const float R = std::clamp(sumRadius / denom, 1.0f, 5.5f);

        const Vec3 ownToOther = refBones[anchorBones[partOther]].Translation() - refBones[anchorBones[partOwn]].Translation();
        Vec3 axial = pivot - ringCenter;
        if (LengthSq(axial) < 0.04f) {
            axial = ownToOther;
        }
        Vec3 dirOut = (LengthSq(axial) > 1e-6f) ? Normalize(axial) : Vec3{0.0f, 0.0f, 1.0f};
        if (LengthSq(ownToOther) > 1e-4f && Dot(dirOut, ownToOther) < 0.0f) {
            dirOut = -dirOut;
        }

        const Vec3 domeSphereCenter = Lerp(ringCenter, pivot, 0.35f);

        auto makeCollarCorner = [&](const RawTriCorner& src) -> RawTriCorner {
            RawTriCorner c = src;
            c.pos = ringCenter + (src.pos - ringCenter) * 0.80f + dirOut * (0.40f * R);
            Vec3 n = (c.pos - domeSphereCenter) + dirOut * (0.25f * R);
            c.norm = (LengthSq(n) > 1e-6f) ? Normalize(n) : dirOut;
            c.bone = anchorBones[partOwn];
            c.part = partOwn;
            return c;
        };

        RawTriCorner apex{};
        apex.pos = Lerp(ringCenter, pivot, 0.45f) + dirOut * (0.68f * R);
        apex.norm = dirOut;
        apex.bone = anchorBones[partOwn];
        apex.part = partOwn;
        apex.s = avgS;
        apex.t = avgT;

        auto emitOrientedTri = [&](RawTriCorner v0, RawTriCorner v1, RawTriCorner v2, int32_t skinref, float wSign) {
            const Vec3 triCenter = (v0.pos + v1.pos + v2.pos) / 3.0f;
            Vec3 outRef = (triCenter - domeSphereCenter) + dirOut * (0.35f * R);
            if (LengthSq(outRef) < 1e-6f) outRef = dirOut;
            const Vec3 crossN = Cross(v1.pos - v0.pos, v2.pos - v0.pos);
            if (LengthSq(crossN) < 1e-8f) return;
            if (Dot(crossN, outRef) * wSign < 0.0f) {
                std::swap(v0, v1);
            }
            RawTri out{};
            out.c[0] = v0;
            out.c[1] = v1;
            out.c[2] = v2;
            out.skinref = skinref;
            partTris[partOwn].push_back(out);
        };

        for (const auto& e : edges) {
            const float wSign = (e.windingSign != 0.0f) ? e.windingSign : domWinding;
            const RawTriCorner colA = makeCollarCorner(e.a);
            const RawTriCorner colB = makeCollarCorner(e.b);
            emitOrientedTri(e.a, e.b, colB, e.skinref, wSign);
            emitOrientedTri(e.a, colB, colA, e.skinref, wSign);
            emitOrientedTri(colA, colB, apex, e.skinref, wSign);
        }
    }

    // 7. Resolve textures (from main MDL or external *T.mdl) BEFORE building submodels so skinref
    //    clamping happens prior to per-skinref mesh/normal partitioning.
    const uint8_t* texBase = srcData;
    size_t texBaseSize = srcSize;
    const StudioHdr* texHdr = hdr;

    if (hdr->numtextures == 0 && externalTexData && externalTexSize >= sizeof(StudioHdr)) {
        const auto* extHdr = reinterpret_cast<const StudioHdr*>(externalTexData);
        if (extHdr->id == kStudioMagic && extHdr->version == kStudioVersion && extHdr->numtextures > 0) {
            texBase = externalTexData;
            texBaseSize = externalTexSize;
            texHdr = extHdr;
        }
    }

    struct RawTex {
        StudioTexture header{};
        std::vector<uint8_t> pixelsAndPalette;
    };
    std::vector<RawTex> textures;
    std::vector<int16_t> skinTable;
    int32_t numSkinRef = 1;
    int32_t numSkinFamilies = 1;

    if (texHdr->numtextures > 0 && texHdr->textureindex > 0 &&
        static_cast<size_t>(texHdr->textureindex) + static_cast<size_t>(texHdr->numtextures) * sizeof(StudioTexture) <= texBaseSize) {
        const auto* srcTex = reinterpret_cast<const StudioTexture*>(texBase + texHdr->textureindex);
        textures.reserve(texHdr->numtextures);
        for (int32_t i = 0; i < texHdr->numtextures; ++i) {
            RawTex rt;
            rt.header = srcTex[i];
            const size_t dataSize = static_cast<size_t>(srcTex[i].width) * static_cast<size_t>(srcTex[i].height) + 768u;
            if (srcTex[i].index > 0 && static_cast<size_t>(srcTex[i].index) + dataSize <= texBaseSize) {
                rt.pixelsAndPalette.assign(
                    texBase + srcTex[i].index,
                    texBase + srcTex[i].index + dataSize);
            } else {
                rt.header.width = 8;
                rt.header.height = 8;
                rt.pixelsAndPalette.assign(8 * 8 + 768, 128);
            }
            textures.push_back(std::move(rt));
        }

        numSkinRef = std::max(1, texHdr->numskinref);
        numSkinFamilies = std::max(1, texHdr->numskinfamilies);
        const size_t skinCount = static_cast<size_t>(numSkinRef) * static_cast<size_t>(numSkinFamilies);
        if (texHdr->skinindex > 0 && static_cast<size_t>(texHdr->skinindex) + skinCount * sizeof(int16_t) <= texBaseSize) {
            const auto* srcSkins = reinterpret_cast<const int16_t*>(texBase + texHdr->skinindex);
            skinTable.assign(srcSkins, srcSkins + skinCount);
        } else {
            numSkinRef = static_cast<int32_t>(textures.size());
            numSkinFamilies = 1;
            skinTable.resize(textures.size());
            for (size_t i = 0; i < textures.size(); ++i) skinTable[i] = static_cast<int16_t>(i);
        }
    } else {
        // Synthesize a minimal 8x8 gray fallback texture
        RawTex rt;
        std::strncpy(rt.header.name, "fallback.bmp", sizeof(rt.header.name) - 1);
        rt.header.flags = 0;
        rt.header.width = 8;
        rt.header.height = 8;
        rt.pixelsAndPalette.assign(8 * 8 + 768, 140);
        textures.push_back(std::move(rt));
        numSkinRef = 1;
        numSkinFamilies = 1;
        skinTable = {0};
    }

    // 8. Clamp every triangle's skinref into valid range and build the 11 submodels
    std::array<BuiltSubmodel, kRagdollPartCount> submodels;
    for (int32_t p = 0; p < kRagdollPartCount; ++p) {
        for (auto& tri : partTris[p]) {
            if (tri.skinref < 0 || tri.skinref >= numSkinRef) {
                tri.skinref = 0;
            }
        }
        const Mat3x4 worldToPart = InverseRigid(result.meta.parts[p].refPartWorld);
        submodels[p] = BuildSubmodelFromTriangles(GetRagdollPartName(p), partTris[p], worldToPart);
        result.meta.parts[p].vertexCount = static_cast<int32_t>(submodels[p].verts.size());
        int32_t totalTris = 0;
        for (const auto& m : submodels[p].meshes) totalTris += m.numtris;
        result.meta.parts[p].triangleCount = totalTris;
    }

    // 9. Serialize valid MDL v10 binary strictly respecting Mod_LoadStudioModel invariants:
    //    ALL structs & geometry MUST come BEFORE texturedataindex!
    std::vector<uint8_t> out;
    out.reserve(srcSize);

    StudioHdr outHdr{};
    outHdr.id = kStudioMagic;
    outHdr.version = kStudioVersion;
    std::snprintf(outHdr.name, sizeof(outHdr.name), "models/ragdolls/%s", result.suggestedFilename.c_str());
    outHdr.eyeposition[0] = outHdr.eyeposition[1] = outHdr.eyeposition[2] = 0.0f;
    for (int i = 0; i < 3; ++i) {
        outHdr.min[i] = -36.0f;
        outHdr.max[i] = 36.0f;
        outHdr.bbmin[i] = -36.0f;
        outHdr.bbmax[i] = 36.0f;
    }
    outHdr.flags = 0;

    // Reserve header bytes
    out.resize(sizeof(StudioHdr), 0);

    // Bone [1]
    StudioBone rootBone{};
    std::strncpy(rootBone.name, "root", sizeof(rootBone.name) - 1);
    rootBone.parent = -1;
    rootBone.flags = 0;
    for (int i = 0; i < 6; ++i) {
        rootBone.bonecontroller[i] = -1;
        rootBone.value[i] = 0.0f;
        rootBone.scale[i] = 1.0f;
    }
    outHdr.numbones = 1;
    outHdr.boneindex = AppendStruct(out, rootBone);

    // Hitbox [1]
    StudioBBox hitbox{};
    hitbox.bone = 0;
    hitbox.group = 0;
    for (int i = 0; i < 3; ++i) {
        hitbox.bbmin[i] = -12.0f;
        hitbox.bbmax[i] = 12.0f;
    }
    outHdr.numhitboxes = 1;
    outHdr.hitboxindex = AppendStruct(out, hitbox);

    // SeqGroup [1]
    StudioSeqGroup seqGroup{};
    std::strncpy(seqGroup.label, "default", sizeof(seqGroup.label) - 1);
    outHdr.numseqgroups = 1;
    outHdr.seqgroupindex = AppendStruct(out, seqGroup);

    // Anim [1] (all offsets 0 -> uses bone default value = identity)
    StudioAnim idleAnim{};
    const int32_t animOfs = AppendStruct(out, idleAnim);

    // SeqDesc [1]
    StudioSeqDesc idleSeq{};
    std::strncpy(idleSeq.label, "idle", sizeof(idleSeq.label) - 1);
    idleSeq.fps = 1.0f;
    idleSeq.flags = kStudioLooping;
    idleSeq.numframes = 1;
    idleSeq.numblends = 1;
    idleSeq.animindex = animOfs;
    idleSeq.seqgroup = 0;
    for (int i = 0; i < 3; ++i) {
        idleSeq.bbmin[i] = -36.0f;
        idleSeq.bbmax[i] = 36.0f;
    }
    outHdr.numseq = 1;
    outHdr.seqindex = AppendStruct(out, idleSeq);

    // Bodypart [1] containing 11 submodels (pev->body = 0..10)
    StudioBodyPart bp{};
    std::strncpy(bp.name, "parts", sizeof(bp.name) - 1);
    bp.nummodels = kRagdollPartCount;
    bp.base = 1;
    outHdr.numbodyparts = 1;
    const int32_t bpOfs = AppendStruct(out, bp);
    outHdr.bodypartindex = bpOfs;

    // Reserve array of 11 StudioModel structs right after bodypart
    std::array<StudioModel, kRagdollPartCount> modelHeaders{};
    const int32_t modelsArrayOfs = AppendArray(out, modelHeaders.data(), modelHeaders.size());
    reinterpret_cast<StudioBodyPart*>(out.data() + bpOfs)->modelindex = modelsArrayOfs;

    // Write each submodel's vertex/normal/mesh/tricmd payloads
    for (int32_t p = 0; p < kRagdollPartCount; ++p) {
        const auto& sm = submodels[p];
        StudioModel mh{};
        std::strncpy(mh.name, sm.name.c_str(), sizeof(mh.name) - 1);
        mh.type = 0;
        mh.boundingradius = sm.boundingRadius;
        mh.numverts = static_cast<int32_t>(sm.verts.size());
        mh.numnorms = static_cast<int32_t>(sm.norms.size());
        mh.nummesh = static_cast<int32_t>(sm.meshes.size());

        std::vector<uint8_t> vertBonesZero(sm.verts.size(), 0);
        std::vector<uint8_t> normBonesZero(sm.norms.size(), 0);

        mh.vertinfoindex = AppendArray(out, vertBonesZero.data(), vertBonesZero.size());
        mh.norminfoindex = AppendArray(out, normBonesZero.data(), normBonesZero.size());
        mh.vertindex = AppendArray(out, sm.verts.data(), sm.verts.size());
        mh.normindex = AppendArray(out, sm.norms.data(), sm.norms.size());

        std::vector<StudioMesh> meshHeaders(sm.meshes.size());
        mh.meshindex = AppendArray(out, meshHeaders.data(), meshHeaders.size());

        for (size_t mi = 0; mi < sm.meshes.size(); ++mi) {
            meshHeaders[mi].numtris = sm.meshes[mi].numtris;
            meshHeaders[mi].skinref = sm.meshes[mi].skinref;
            meshHeaders[mi].numnorms = sm.meshes[mi].numnorms;
            meshHeaders[mi].normindex = 0; // Matches studiomdl write.c; engine iterates contiguously from mh.normindex
            meshHeaders[mi].triindex = AppendArray(out, sm.meshes[mi].tricmds.data(), sm.meshes[mi].tricmds.size());
        }

        // Patch mesh headers and model header in output buffer
        std::memcpy(out.data() + mh.meshindex, meshHeaders.data(), meshHeaders.size() * sizeof(StudioMesh));
        modelHeaders[p] = mh;
    }
    std::memcpy(out.data() + modelsArrayOfs, modelHeaders.data(), modelHeaders.size() * sizeof(StudioModel));

    // Texture headers + skin reference table (MUST precede texturedataindex!)
    std::vector<StudioTexture> texHeaders(textures.size());
    for (size_t i = 0; i < textures.size(); ++i) {
        texHeaders[i] = textures[i].header;
    }
    outHdr.numtextures = static_cast<int32_t>(texHeaders.size());
    outHdr.textureindex = AppendArray(out, texHeaders.data(), texHeaders.size());

    outHdr.numskinref = numSkinRef;
    outHdr.numskinfamilies = numSkinFamilies;
    outHdr.skinindex = AppendArray(out, skinTable.data(), skinTable.size());

    // Raw texture pixels + palettes start here!
    Align4(out);
    outHdr.texturedataindex = static_cast<int32_t>(out.size());

    for (size_t i = 0; i < textures.size(); ++i) {
        texHeaders[i].index = static_cast<int32_t>(out.size());
        out.insert(out.end(), textures[i].pixelsAndPalette.begin(), textures[i].pixelsAndPalette.end());
    }

    // Patch final texture offsets and header
    std::memcpy(out.data() + outHdr.textureindex, texHeaders.data(), texHeaders.size() * sizeof(StudioTexture));
    outHdr.length = static_cast<int32_t>(out.size());
    std::memcpy(out.data(), &outHdr, sizeof(StudioHdr));

    std::string valErr;
    if (!ValidateGeneratedMdl(out.data(), out.size(), &valErr)) {
        result.error = "Generated MDL failed self-validation: " + valErr;
        return result;
    }

    result.outputMdlBytes = std::move(out);
    result.ok = true;
    return result;
}

MdlSliceResult MdlSlicer::SliceFromFile(const std::string& srcMdlPath, const std::string& skinNameOverride) {
    MdlSliceResult res;
    std::filesystem::path p(srcMdlPath);
    std::vector<uint8_t> srcBytes;
    if (!ReadFileBytes(p, srcBytes)) {
        res.error = "Could not read MDL file: " + srcMdlPath;
        return res;
    }

    std::string skin = skinNameOverride.empty() ? p.stem().string() : skinNameOverride;

    // Check for optional sibling *T.mdl external texture file
    std::vector<uint8_t> texBytes;
    if (srcBytes.size() >= sizeof(StudioHdr)) {
        const auto* hdr = reinterpret_cast<const StudioHdr*>(srcBytes.data());
        if (hdr->numtextures == 0) {
            const std::filesystem::path tUpper = p.parent_path() / (p.stem().string() + "T.mdl");
            const std::filesystem::path tLower = p.parent_path() / (p.stem().string() + "t.mdl");
            if (!ReadFileBytes(tUpper, texBytes)) {
                ReadFileBytes(tLower, texBytes);
            }
        }
    }

    return SliceFromMemory(
        srcBytes.data(), srcBytes.size(),
        skin,
        texBytes.empty() ? nullptr : texBytes.data(),
        texBytes.size());
}

bool MdlSlicer::ValidateGeneratedMdl(const uint8_t* data, size_t size, std::string* outError) {
    auto fail = [&](const char* msg) {
        if (outError) *outError = msg;
        return false;
    };

    if (!data || size < sizeof(StudioHdr)) return fail("Buffer smaller than StudioHdr");
    const auto* hdr = reinterpret_cast<const StudioHdr*>(data);
    if (hdr->id != kStudioMagic) return fail("Invalid magic (not IDST)");
    if (hdr->version != kStudioVersion) return fail("Invalid version (not 10)");
    if (static_cast<size_t>(hdr->length) != size) return fail("hdr->length does not match byte size");
    if (hdr->numbones != 1) return fail("Expected 1 root bone");
    if (hdr->numbodyparts != 1) return fail("Expected 1 bodypart");
    if (hdr->numtextures <= 0) return fail("Expected >= 1 embedded texture");
    if (hdr->texturedataindex <= 0 || static_cast<size_t>(hdr->texturedataindex) >= size) {
        return fail("Invalid texturedataindex");
    }

    // Critical Mod_LoadStudioModel invariant: ALL structural tables must precede texturedataindex
    const int32_t limit = hdr->texturedataindex;
    if (hdr->boneindex >= limit || hdr->seqindex >= limit || hdr->bodypartindex >= limit ||
        hdr->textureindex >= limit || hdr->skinindex >= limit) {
        return fail("Structural table placed at/after texturedataindex");
    }

    const auto* bp = reinterpret_cast<const StudioBodyPart*>(data + hdr->bodypartindex);
    if (bp->nummodels != kRagdollPartCount || bp->base != 1) return fail("Bodypart must have 11 submodels with base=1");
    if (bp->modelindex + static_cast<int32_t>(sizeof(StudioModel)) * bp->nummodels > limit) {
        return fail("StudioModel array exceeds texturedataindex");
    }

    const auto* models = reinterpret_cast<const StudioModel*>(data + bp->modelindex);
    for (int32_t i = 0; i < bp->nummodels; ++i) {
        const auto& m = models[i];
        if (m.numverts <= 0 || m.numverts > kMaxStudioVerts) {
            return fail("Submodel numverts out of range [1..2048]");
        }
        if (m.numnorms <= 0 || m.numnorms > kMaxStudioVerts) {
            return fail("Submodel numnorms out of range [1..2048]");
        }
        if (m.nummesh <= 0) return fail("Submodel has 0 meshes");
        if (m.vertinfoindex <= 0 || m.vertinfoindex + m.numverts > limit ||
            m.norminfoindex <= 0 || m.norminfoindex + m.numnorms > limit ||
            m.vertindex <= 0 || m.vertindex + m.numverts * static_cast<int32_t>(sizeof(Vec3)) > limit ||
            m.normindex <= 0 || m.normindex + m.numnorms * static_cast<int32_t>(sizeof(Vec3)) > limit ||
            m.meshindex <= 0 || m.meshindex + m.nummesh * static_cast<int32_t>(sizeof(StudioMesh)) > limit) {
            return fail("Submodel geometry placed at/after texturedataindex");
        }

        const uint8_t* vBones = data + m.vertinfoindex;
        for (int32_t v = 0; v < m.numverts; ++v) {
            if (vBones[v] >= hdr->numbones) {
                return fail("Submodel vertinfo bone index out of range");
            }
        }
        const uint8_t* nBones = data + m.norminfoindex;
        for (int32_t n = 0; n < m.numnorms; ++n) {
            if (nBones[n] >= hdr->numbones) {
                return fail("Submodel norminfo bone index out of range");
            }
        }

        const auto* meshes = reinterpret_cast<const StudioMesh*>(data + m.meshindex);
        int32_t runningNorms = 0;
        for (int32_t j = 0; j < m.nummesh; ++j) {
            const auto& mesh = meshes[j];
            if (mesh.numtris <= 0) return fail("Mesh has <= 0 triangles");
            if (mesh.numnorms <= 0) return fail("Mesh has <= 0 normals");
            if (mesh.skinref < 0 || mesh.skinref >= hdr->numskinref) {
                return fail("Mesh skinref out of range");
            }
            if (mesh.triindex <= 0 || mesh.triindex >= limit) {
                return fail("Mesh triindex out of range");
            }

            const int32_t meshNormStart = runningNorms;
            const int32_t meshNormEnd = runningNorms + mesh.numnorms;
            runningNorms = meshNormEnd;

            const auto* ptricmds = reinterpret_cast<const int16_t*>(data + mesh.triindex);
            const auto* endPtr = reinterpret_cast<const int16_t*>(data + limit);
            bool sawTerminator = false;
            while (ptricmds < endPtr) {
                const int16_t cmd = *ptricmds++;
                if (cmd == 0) {
                    sawTerminator = true;
                    break;
                }
                const int32_t count = (cmd < 0) ? -cmd : cmd;
                if (ptricmds + count * 4 > endPtr) {
                    return fail("Mesh tricmds overflow texturedataindex");
                }
                for (int32_t k = 0; k < count; ++k, ptricmds += 4) {
                    const int16_t vi = ptricmds[0];
                    const int16_t ni = ptricmds[1];
                    if (vi < 0 || vi >= m.numverts) {
                        return fail("Mesh tricmd vertex index out of range");
                    }
                    if (ni < meshNormStart || ni >= meshNormEnd) {
                        return fail("Mesh tricmd normal index outside mesh contiguous normal partition");
                    }
                }
            }
            if (!sawTerminator) {
                return fail("Mesh tricmds missing 0 terminator");
            }
        }
        if (runningNorms != m.numnorms) {
            return fail("Sum of mesh numnorms does not equal submodel numnorms");
        }
    }

    // Check textures lie contiguously from texturedataindex to length (required by SW renderer in l_studio.cpp:57-77)
    const auto* texs = reinterpret_cast<const StudioTexture*>(data + hdr->textureindex);
    size_t cursor = static_cast<size_t>(hdr->texturedataindex);
    for (int32_t i = 0; i < hdr->numtextures; ++i) {
        if (static_cast<size_t>(texs[i].index) != cursor) {
            return fail("Texture pixel data not contiguous from texturedataindex");
        }
        cursor += static_cast<size_t>(texs[i].width) * static_cast<size_t>(texs[i].height) + 768u;
        if (cursor > size) return fail("Texture data overflows file length");
    }
    if (cursor != size) return fail("Trailing bytes after last texture");

    return true;
}

} // namespace ragdoll
