#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ragdoll {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    float& operator[](int i) { return (&x)[i]; }
    const float& operator[](int i) const { return (&x)[i]; }

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
};

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

struct Mat3x4 {
    float m[3][4] = {
        {1.0f, 0.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f, 0.0f}
    };

    static Mat3x4 Identity() { return Mat3x4{}; }
    Vec3 Translation() const { return {m[0][3], m[1][3], m[2][3]}; }
};

// 11 anatomical ragdoll parts matching submodels 0..10 (pev->body = 0..10)
enum RagdollPartId : int32_t {
    kPartPelvis = 0,
    kPartTorso = 1,
    kPartHead = 2,
    kPartLUpperArm = 3,
    kPartLForearm = 4,
    kPartRUpperArm = 5,
    kPartRForearm = 6,
    kPartLThigh = 7,
    kPartLCalf = 8,
    kPartRThigh = 9,
    kPartRCalf = 10,
    kRagdollPartCount = 11
};

inline int32_t GetRagdollPartParent(int32_t part) {
    static constexpr int32_t kParents[kRagdollPartCount] = {
        -1,             // Pelvis
        kPartPelvis,    // Torso
        kPartTorso,     // Head
        kPartTorso,     // LUpperArm
        kPartLUpperArm, // LForearm
        kPartTorso,     // RUpperArm
        kPartRUpperArm, // RForearm
        kPartPelvis,    // LThigh
        kPartLThigh,    // LCalf
        kPartPelvis,    // RThigh
        kPartRThigh     // RCalf
    };
    return (part >= 0 && part < kRagdollPartCount) ? kParents[part] : -1;
}

inline const char* GetRagdollPartName(int32_t part) {
    static constexpr const char* kNames[kRagdollPartCount] = {
        "pelvis", "torso", "head",
        "l_upperarm", "l_forearm",
        "r_upperarm", "r_forearm",
        "l_thigh", "l_calf",
        "r_thigh", "r_calf"
    };
    return (part >= 0 && part < kRagdollPartCount) ? kNames[part] : "unknown";
}

struct BoneMeta {
    std::string name;
    int32_t parent = -1;
    int32_t partId = kPartPelvis;
    Mat3x4 refWorld = Mat3x4::Identity();
};

struct PartSpec {
    int32_t partId = 0;
    int32_t parentPart = -1;
    int32_t anchorBone = 0;
    int32_t jointBone = 0;           // Transition bone connecting parentPart -> this part
    Mat3x4 refPartWorld = Mat3x4::Identity();
    Mat3x4 anchorToPartLocal = Mat3x4::Identity();
    Vec3 jointPivotWorld{};          // Parent-child joint pivot in ref model space
    Vec3 socketInParentLocal{};      // Joint pivot in parentPart's refPartWorld local frame
    Vec3 pivotInChildLocal{};        // Joint pivot in this part's refPartWorld local frame
    Vec3 capsuleAxisLocal{0.0f, 0.0f, 1.0f}; // Unit axis in part-local space
    float capsuleRadius = 3.5f;
    float capsuleHalfLength = 4.0f;
    float massKg = 5.0f;
    int32_t vertexCount = 0;
    int32_t triangleCount = 0;
};

struct SlicedModelMeta {
    std::string sourceName;
    uint32_t sourceCrc32 = 0;
    std::vector<BoneMeta> bones;
    std::array<PartSpec, kRagdollPartCount> parts{};
    uint32_t presentPartsMask = 0;
    // Raw source mdl bytes retained optionally for MdlPoseEvaluator fallback
    std::vector<uint8_t> sourceMdlBytes;
};

// CS 1.6 WeaponIdType values (kept SDK-independent in ragdoll_core)
enum CsWeaponId : int32_t {
    kWpnNone = 0,
    kWpnP228 = 1,
    kWpnGlock = 2,
    kWpnScout = 3,
    kWpnHeGrenade = 4,
    kWpnXm1014 = 5,
    kWpnC4 = 6,
    kWpnMac10 = 7,
    kWpnAug = 8,
    kWpnElite = 10,
    kWpnFiveSeven = 11,
    kWpnUmp45 = 12,
    kWpnSg550 = 13,
    kWpnGalil = 14,
    kWpnFamas = 15,
    kWpnUsp = 16,
    kWpnGlock18 = 17,
    kWpnAwp = 18,
    kWpnMp5N = 19,
    kWpnM249 = 20,
    kWpnM3 = 21,
    kWpnM4A1 = 22,
    kWpnTmp = 23,
    kWpnG3Sg1 = 24,
    kWpnDeagle = 26,
    kWpnSg552 = 27,
    kWpnAk47 = 28,
    kWpnKnife = 29,
    kWpnP90 = 30
};

struct RagdollHitInfo {
    struct PelletHit {
        Vec3 hitPos{};
        Vec3 shotDir{};
        int32_t hitgroup = 0;
        float damage = 0.0f;
    };

    Vec3 hitPos{};
    Vec3 shotDir{};
    Vec3 attackerOrigin{};
    Vec3 victimVelocity{};
    int32_t hitgroup = 0;     // CS 1.6 HITGROUP_HEAD = 1, CHEST = 2, STOMACH = 3, LARM = 4, RARM = 5, LLEG = 6, RLEG = 7
    int32_t weaponId = 0;     // CsWeaponId / CS 1.6 WeaponIdType
    int32_t pelletCount = 1;
    int32_t numStoredPellets = 0;
    std::array<PelletHit, 8> pellets{};
    float damage = 50.0f;
    float impulseScale = 1.0f;
    bool isExplosion = false;
    bool isFire = false;
    bool isHeadshot = false;
    bool allowSever = false;
    float euphoriaStaggerSec = 1.6f;
};

struct RagdollPartPose {
    Vec3 origin{};
    Mat3x4 worldTransform = Mat3x4::Identity();
    Vec3 studioAngles{}; // GoldSrc net pev->angles (pitch negated for StudioSetUpTransform)
    bool active = true;
    bool severed = false;
};

struct RagdollPoseSnapshot {
    std::array<RagdollPartPose, kRagdollPartCount> parts{};
    bool asleep = false;
    bool valid = false;
};

struct DynamicCollisionBox {
    Vec3 center{};
    Quat rotation{};
    Vec3 halfExtents{};
    Vec3 velocity{};
    int32_t kind = 1; // 0 = car, 1 = object/door
};

enum class DebugLineKind : uint8_t {
    BoneNormal = 0,
    BoneLimit = 1,
    BoneAsleep = 2,
    Velocity = 3,
    Impulse = 4,
    Contact = 5,
    SubmodelLink = 6
};

struct RagdollDebugLine {
    Vec3 start{};
    Vec3 end{};
    uint8_t r = 0;
    uint8_t g = 255;
    uint8_t b = 80;
    uint8_t widthTenths = 10; // TE_BEAMPOINTS width in 0.1 units
    DebugLineKind kind = DebugLineKind::BoneNormal;
};

struct RagdollDebugInfo {
    bool valid = false;
    int32_t mode = 0; // 1 = Bullet, 2 = Delirium
    Vec3 comPos{};
    Vec3 comVel{};
    float maxPartSpeed = 0.0f;      // GoldSrc units/s
    int32_t fastestPartIndex = -1;
    float maxJointRatio = 0.0f;     // Delirium joint limit ratio (>1.0 = past limit)
    int32_t worstJointIndex = -1;
    int32_t touchingParts = 0;
    bool isBalancing = false;
    bool hasFallen = false;
    bool isAgony = false;
    bool isRelaxed = false;
    bool isAsleep = false;
    float elapsedSec = 0.0f;
    float lastImpulseNs = 0.0f;
    std::string rigWarning;
    std::vector<RagdollDebugLine> lines;
};

} // namespace ragdoll
