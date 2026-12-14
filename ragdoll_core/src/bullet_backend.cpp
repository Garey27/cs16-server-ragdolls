#include "ragdoll_core/physics_backend.h"
#include "ragdoll_core/math_utils.h"
#include "ragdoll_core/weapon_ballistics.h"

#include <btBulletDynamicsCommon.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <unordered_map>
#include <vector>

namespace ragdoll {

namespace {

constexpr int16_t kColWorld = 1 << 0;
constexpr int16_t kColRagdoll = 1 << 1;

btVector3 ToBt(const Vec3& v) { return btVector3(v.x, v.y, v.z); }
Vec3 FromBt(const btVector3& v) { return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())}; }

btTransform ToBtTransform(const Mat3x4& m) {
    btMatrix3x3 basis(
        m.m[0][0], m.m[0][1], m.m[0][2],
        m.m[1][0], m.m[1][1], m.m[1][2],
        m.m[2][0], m.m[2][1], m.m[2][2]);
    return btTransform(basis, btVector3(m.m[0][3], m.m[1][3], m.m[2][3]));
}

Mat3x4 FromBtTransform(const btTransform& t) {
    Mat3x4 m;
    const btMatrix3x3& b = t.getBasis();
    const btVector3& o = t.getOrigin();
    for (int r = 0; r < 3; ++r) {
        m.m[r][0] = static_cast<float>(b[r][0]);
        m.m[r][1] = static_cast<float>(b[r][1]);
        m.m[r][2] = static_cast<float>(b[r][2]);
    }
    m.m[0][3] = static_cast<float>(o.x());
    m.m[1][3] = static_cast<float>(o.y());
    m.m[2][3] = static_cast<float>(o.z());
    return m;
}

int32_t HitgroupToPart(int32_t hitgroup) {
    switch (hitgroup) {
        case 1: return kPartHead;
        case 2: return kPartTorso;
        case 3: return kPartPelvis;
        case 4: return kPartLUpperArm;
        case 5: return kPartRUpperArm;
        case 6: return kPartLThigh;
        case 7: return kPartRThigh;
        default: return kPartTorso;
    }
}

struct BodyUserTag {
    int32_t ragdollId = -1;
    int32_t partId = 0;
};

struct BulletRagdollInstance {
    int32_t id = -1;
    int32_t skeletonId = -1;
    std::array<std::unique_ptr<btCollisionShape>, kRagdollPartCount> shapes;
    std::array<std::unique_ptr<btDefaultMotionState>, kRagdollPartCount> motionStates;
    std::array<std::unique_ptr<btRigidBody>, kRagdollPartCount> bodies;
    std::array<BodyUserTag, kRagdollPartCount> tags{};
    std::vector<std::unique_ptr<btTypedConstraint>> constraints;
    float elapsedSec = 0.0f;
    Vec3 lastHitPosHl{};
    Vec3 lastImpulseDir{1.0f, 0.0f, 0.0f};
    float lastImpulseMag = 0.0f;
    float lastImpulseTimeSec = -10.0f;
    mutable std::array<Vec3, kRagdollPartCount> prevAngles{};
    mutable bool hasPrevAngles = false;
};

class BulletRagdollBackend final : public IRagdollBackend {
public:
    BulletRagdollBackend() {
        InitWorld();
    }

    ~BulletRagdollBackend() override {
        ClearAllRagdolls();
        ClearDynamicBoxes();
        ClearWorldMesh();
        world_.reset();
        solver_.reset();
        dispatcher_.reset();
        collisionCfg_.reset();
        broadphase_.reset();
    }

    bool IsAvailable() const override { return world_ != nullptr; }
    const char* BackendName() const override { return "Bullet (Classic Passive Ragdoll)"; }

    std::string StatusSummary() const override {
        char buf[256];
        std::snprintf(
            buf, sizeof(buf),
            "Bullet 3.25 active | world tris=%d | skeletons=%zu | active ragdolls=%zu",
            worldTriCount_, skeletons_.size(), ragdolls_.size());
        return buf;
    }

    void ResetWorld() override {
        ClearAllRagdolls();
        ClearDynamicBoxes();
        ClearWorldMesh();
    }

    bool SetWorldMesh(const BspCollisionMesh& mesh) override {
        ClearWorldMesh();
        if (mesh.Empty()) return false;

        worldVerts_ = mesh.vertices;
        worldIndices_.assign(mesh.indices.begin(), mesh.indices.end());
        worldTriCount_ = mesh.TriangleCount();

        btIndexedMesh indexed{};
        indexed.m_numTriangles = worldTriCount_;
        indexed.m_triangleIndexBase = reinterpret_cast<const unsigned char*>(worldIndices_.data());
        indexed.m_triangleIndexStride = 3 * sizeof(int32_t);
        indexed.m_numVertices = mesh.VertexCount();
        indexed.m_vertexBase = reinterpret_cast<const unsigned char*>(worldVerts_.data());
        indexed.m_vertexStride = 3 * sizeof(float);
        indexed.m_indexType = PHY_INTEGER;
        indexed.m_vertexType = PHY_FLOAT;

        worldMeshInterface_ = std::make_unique<btTriangleIndexVertexArray>();
        worldMeshInterface_->addIndexedMesh(indexed, PHY_INTEGER);
        worldShape_ = std::make_unique<btBvhTriangleMeshShape>(worldMeshInterface_.get(), true, true);
        worldShape_->setMargin(0.25f);

        btTransform xform;
        xform.setIdentity();
        worldMotion_ = std::make_unique<btDefaultMotionState>(xform);
        btRigidBody::btRigidBodyConstructionInfo ci(0.0f, worldMotion_.get(), worldShape_.get());
        ci.m_friction = 0.8f;
        ci.m_restitution = 0.05f;
        worldBody_ = std::make_unique<btRigidBody>(ci);
        world_->addRigidBody(worldBody_.get(), kColWorld, kColRagdoll);
        return true;
    }

    void SetDynamicBoxes(const DynamicCollisionBox* boxes, int32_t count) override {
        ClearDynamicBoxes();
        if (!boxes || count <= 0) return;

        for (int32_t i = 0; i < count; ++i) {
            const auto& b = boxes[i];
            auto shape = std::make_unique<btBoxShape>(ToBt(b.halfExtents));
            btTransform xf(btQuaternion(b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w), ToBt(b.center));
            auto ms = std::make_unique<btDefaultMotionState>(xf);
            btRigidBody::btRigidBodyConstructionInfo ci(0.0f, ms.get(), shape.get());
            ci.m_friction = 0.5f;
            auto body = std::make_unique<btRigidBody>(ci);
            body->setCollisionFlags(body->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
            body->setActivationState(DISABLE_DEACTIVATION);
            body->setLinearVelocity(ToBt(b.velocity));
            world_->addRigidBody(body.get(), kColWorld, kColRagdoll);

            dynBoxShapes_.push_back(std::move(shape));
            dynBoxMotions_.push_back(std::move(ms));
            dynBoxBodies_.push_back(std::move(body));
        }
    }

    int32_t RegisterSkeleton(const SlicedModelMeta& meta) override {
        const int32_t id = static_cast<int32_t>(skeletons_.size());
        skeletons_.push_back(meta);
        return id;
    }

    int32_t SpawnRagdoll(
        int32_t skeletonId,
        const std::vector<Mat3x4>& nowBones,
        const std::vector<Mat3x4>& /*prevBones*/,
        float /*poseDt*/,
        const RagdollHitInfo& hit) override {
        if (skeletonId < 0 || static_cast<size_t>(skeletonId) >= skeletons_.size()) {
            return -1;
        }
        const SlicedModelMeta& meta = skeletons_[skeletonId];

        auto inst = std::make_unique<BulletRagdollInstance>();
        inst->id = nextRagdollId_++;
        inst->skeletonId = skeletonId;

        std::array<Mat3x4, kRagdollPartCount> partWorld;
        std::array<Vec3, kRagdollPartCount> jointPivots;

        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            const PartSpec& spec = meta.parts[p];
            Mat3x4 anchorWorld = Mat3x4::Identity();
            if (spec.anchorBone >= 0 && static_cast<size_t>(spec.anchorBone) < nowBones.size()) {
                anchorWorld = nowBones[spec.anchorBone];
            } else if (!nowBones.empty()) {
                anchorWorld = nowBones[0];
            } else {
                anchorWorld = spec.refPartWorld;
            }

            partWorld[p] = ConcatTransforms(anchorWorld, spec.anchorToPartLocal);
            if (spec.parentPart >= 0 && spec.parentPart < p) {
                const Vec3 parentSocketW = TransformPoint(partWorld[spec.parentPart], spec.socketInParentLocal);
                const Vec3 childPivotVecW = TransformVector(partWorld[p], spec.pivotInChildLocal);
                const Vec3 pinnedOrigin = parentSocketW - childPivotVecW;
                partWorld[p].m[0][3] = pinnedOrigin.x;
                partWorld[p].m[1][3] = pinnedOrigin.y;
                partWorld[p].m[2][3] = pinnedOrigin.z;
                jointPivots[p] = parentSocketW;
            } else {
                jointPivots[p] = anchorWorld.Translation();
            }

            // Create capsule aligned to the part's local major axis
            const float radius = std::max(2.0f, spec.capsuleRadius);
            const float cylHeight = std::max(1.5f, spec.capsuleHalfLength * 2.0f);
            if (spec.capsuleAxisLocal.x > 0.5f) {
                inst->shapes[p] = std::make_unique<btCapsuleShapeX>(radius, cylHeight);
            } else if (spec.capsuleAxisLocal.y > 0.5f) {
                inst->shapes[p] = std::make_unique<btCapsuleShape>(radius, cylHeight);
            } else {
                inst->shapes[p] = std::make_unique<btCapsuleShapeZ>(radius, cylHeight);
            }
            inst->shapes[p]->setMargin(0.25f);

            const btScalar mass = std::max(1.0f, spec.massKg);
            btVector3 inertia(0, 0, 0);
            inst->shapes[p]->calculateLocalInertia(mass, inertia);

            const btTransform startXf = ToBtTransform(partWorld[p]);
            inst->motionStates[p] = std::make_unique<btDefaultMotionState>(startXf);

            btRigidBody::btRigidBodyConstructionInfo ci(mass, inst->motionStates[p].get(), inst->shapes[p].get(), inertia);
            ci.m_friction = 0.75f;
            ci.m_rollingFriction = 0.15f;
            ci.m_spinningFriction = 0.15f;
            ci.m_restitution = 0.05f;
            ci.m_linearDamping = 0.10f;
            ci.m_angularDamping = 0.85f;
            ci.m_additionalDamping = true;

            inst->bodies[p] = std::make_unique<btRigidBody>(ci);
            inst->bodies[p]->setSleepingThresholds(12.0f, 1.5f);
            inst->bodies[p]->setDeactivationTime(0.6f);
            inst->bodies[p]->setLinearVelocity(ToBt(hit.victimVelocity));

            inst->tags[p] = {inst->id, p};
            inst->bodies[p]->setUserPointer(&inst->tags[p]);

            // Collide with static world + dynamic boxes (and other ragdolls; parent-child disabled via constraint)
            world_->addRigidBody(inst->bodies[p].get(), kColRagdoll, kColWorld);
        }

        // Connect parent-child pairs with anatomically bounded btConeTwistConstraint
        auto addJoint = [&](int32_t parentPart, int32_t childPart, float swing1, float swing2, float twist) {
            btRigidBody* bodyA = inst->bodies[parentPart].get();
            btRigidBody* bodyB = inst->bodies[childPart].get();

            btTransform worldPivot = bodyB->getWorldTransform();
            worldPivot.setOrigin(ToBt(jointPivots[childPart]));

            const btTransform frameA = bodyA->getWorldTransform().inverse() * worldPivot;
            const btTransform frameB = bodyB->getWorldTransform().inverse() * worldPivot;

            auto joint = std::make_unique<btConeTwistConstraint>(*bodyA, *bodyB, frameA, frameB);
            joint->setLimit(swing1, swing2, twist, 0.85f, 0.3f, 0.8f);
            joint->setDamping(0.25f);
            world_->addConstraint(joint.get(), true);
            inst->constraints.push_back(std::move(joint));
        };

        addJoint(kPartPelvis, kPartTorso, 0.45f, 0.40f, 0.35f);
        addJoint(kPartTorso, kPartHead, 0.60f, 0.60f, 0.70f);
        addJoint(kPartTorso, kPartLUpperArm, 1.30f, 1.20f, 0.70f);
        addJoint(kPartLUpperArm, kPartLForearm, 1.15f, 0.15f, 0.20f);
        addJoint(kPartTorso, kPartRUpperArm, 1.30f, 1.20f, 0.70f);
        addJoint(kPartRUpperArm, kPartRForearm, 1.15f, 0.15f, 0.20f);
        addJoint(kPartPelvis, kPartLThigh, 1.15f, 0.70f, 0.40f);
        addJoint(kPartLThigh, kPartLCalf, 1.15f, 0.12f, 0.15f);
        addJoint(kPartPelvis, kPartRThigh, 1.15f, 0.70f, 0.40f);
        addJoint(kPartRThigh, kPartRCalf, 1.15f, 0.12f, 0.15f);

        // Apply lethal hit impulse scaled by weapon ballistics & exact hitbox limb
        auto selectHitBulletPart = [&](int32_t hitgroup, const Vec3& hitPosHl) -> int32_t {
            auto closerOf = [&](int32_t a, int32_t b) -> int32_t {
                const float dA = LengthSq(hitPosHl - FromBt(inst->bodies[a]->getCenterOfMassPosition()));
                const float dB = LengthSq(hitPosHl - FromBt(inst->bodies[b]->getCenterOfMassPosition()));
                return (dA <= dB) ? a : b;
            };
            switch (hitgroup) {
                case 1: return kPartHead;
                case 2: return kPartTorso;
                case 3: return kPartPelvis;
                case 4: return closerOf(kPartLUpperArm, kPartLForearm);
                case 5: return closerOf(kPartRUpperArm, kPartRForearm);
                case 6: return closerOf(kPartLThigh, kPartLCalf);
                case 7: return closerOf(kPartRThigh, kPartRCalf);
                default: return HitgroupToPart(hitgroup);
            }
        };

        auto applyBulletHit = [&](int32_t hitPart, const Vec3& hitPosHl, Vec3 dir, float speedDelta, float carryRatio, int32_t hitgroup) {
            if (LengthSq(dir) < 1e-4f) {
                dir = FromBt(inst->bodies[hitPart]->getCenterOfMassPosition()) - hit.attackerOrigin;
            }
            dir = Normalize(dir);
            dir.z = std::clamp(dir.z, -0.45f, 0.25f);
            dir = Normalize(dir);

            const float directFrac = std::clamp(1.0f - carryRatio, 0.0f, 1.0f);
            const float partMass = static_cast<float>(inst->bodies[hitPart]->getMass());
            const btVector3 directImp = ToBt(dir * (speedDelta * directFrac * partMass));
            const btVector3 relPos = ToBt(hitPosHl) - inst->bodies[hitPart]->getCenterOfMassPosition();
            if (relPos.length2() < 32.0f * 32.0f) {
                inst->bodies[hitPart]->applyImpulse(directImp, relPos);
            } else {
                inst->bodies[hitPart]->applyCentralImpulse(directImp);
            }

            if (carryRatio > 0.01f) {
                const int32_t corePart = (hitgroup == 3 || hitgroup == 6 || hitgroup == 7) ? kPartPelvis : kPartTorso;
                const float coreMass = static_cast<float>(inst->bodies[corePart]->getMass());
                inst->bodies[corePart]->applyCentralImpulse(ToBt(dir * (speedDelta * carryRatio * coreMass)));
            }
        };

        const WeaponBallistics wb = ComputeWeaponBallistics(hit);
        const float scale = std::clamp(hit.impulseScale, 0.0f, 10.0f);
        inst->elapsedSec = 0.0f;
        inst->lastImpulseTimeSec = 0.0f;
        if (hit.isExplosion) {
            const Vec3 torsoCom = FromBt(inst->bodies[kPartTorso]->getCenterOfMassPosition());
            const Vec3 torsoDelta = torsoCom - hit.hitPos;
            const Vec3 torsoDeltaXY{torsoDelta.x, torsoDelta.y, 0.0f};
            const Vec3 shotDirXY{hit.shotDir.x, hit.shotDir.y, 0.0f};
            Vec3 horizDir{1.0f, 0.0f, 0.0f};
            if (Length(torsoDeltaXY) > 8.0f) {
                horizDir = Normalize(torsoDeltaXY);
            } else if (Length(shotDirXY) > 1e-3f) {
                horizDir = Normalize(shotDirXY);
            }

            const bool isC4 = (hit.weaponId == kWpnC4);
            const float nominalRadiusHl = isC4 ? 1750.0f : 375.0f;
            const float effectiveRadiusHl = std::max(nominalRadiusHl, Length(torsoDelta) + 96.0f);
            const float peakSpeed = (isC4
                ? (240.0f + std::clamp(hit.damage, 5.0f, 220.0f) * 1.4f)
                : (185.0f + std::clamp(hit.damage, 5.0f, 120.0f) * 1.65f)) * scale;

            inst->lastHitPosHl = hit.hitPos;
            inst->lastImpulseDir = Normalize(Vec3{horizDir.x, horizDir.y, 0.38f});
            inst->lastImpulseMag = peakSpeed * 0.15f;

            for (int32_t p = 0; p < kRagdollPartCount; ++p) {
                const Vec3 com = FromBt(inst->bodies[p]->getCenterOfMassPosition());
                const Vec3 radial = com - hit.hitPos;
                const float falloff = std::clamp(1.0f - Length(radial) / effectiveRadiusHl, 0.25f, 1.0f);
                const Vec3 radialXY{radial.x, radial.y, 0.0f};
                const Vec3 dirXY = (Length(radialXY) > 8.0f) ? Normalize(radialXY) : horizDir;
                const float zLift = (radial.z < -10.0f) ? 0.14f : (0.34f + 0.12f * falloff);
                const Vec3 pushDir = Normalize(Vec3{dirXY.x, dirXY.y, zLift});
                const float minKnockSpeed = 95.0f * std::min(scale, 1.0f);
                const float partSpeed = (scale > 0.0f) ? std::max(minKnockSpeed, peakSpeed * falloff) : 0.0f;
                const float partMass = static_cast<float>(inst->bodies[p]->getMass());
                inst->bodies[p]->applyCentralImpulse(ToBt(pushDir * (partSpeed * partMass)));
            }
        } else if (hit.numStoredPellets > 1) {
            const int32_t nStored = std::min<int32_t>(hit.numStoredPellets, static_cast<int32_t>(hit.pellets.size()));
            const float perSpeed = wb.bulletSpeedDeltaHl / static_cast<float>(nStored);
            for (int32_t pi = 0; pi < nStored; ++pi) {
                const auto& pel = hit.pellets[static_cast<size_t>(pi)];
                const int32_t pelHg = (pel.hitgroup > 0) ? pel.hitgroup : hit.hitgroup;
                const int32_t pelPart = selectHitBulletPart(pelHg, pel.hitPos);
                const Vec3 pelDir = (LengthSq(pel.shotDir) > 1e-4f) ? pel.shotDir : hit.shotDir;
                applyBulletHit(pelPart, pel.hitPos, pelDir, perSpeed, wb.torsoCarryRatio, pelHg);
            }
            inst->lastHitPosHl = hit.hitPos;
            inst->lastImpulseDir = (LengthSq(hit.shotDir) > 1e-4f) ? Normalize(hit.shotDir) : Vec3{1.0f, 0.0f, 0.0f};
            inst->lastImpulseMag = wb.totalImpulseNs;
        } else {
            const int32_t hitPart = selectHitBulletPart(hit.hitgroup, hit.hitPos);
            applyBulletHit(hitPart, hit.hitPos, hit.shotDir, wb.bulletSpeedDeltaHl, wb.torsoCarryRatio, hit.hitgroup);
            inst->lastHitPosHl = hit.hitPos;
            inst->lastImpulseDir = (LengthSq(hit.shotDir) > 1e-4f) ? Normalize(hit.shotDir) : Vec3{1.0f, 0.0f, 0.0f};
            inst->lastImpulseMag = wb.totalImpulseNs;
        }

        const int32_t id = inst->id;
        ragdolls_.emplace(id, std::move(inst));
        return id;
    }

    void DestroyRagdoll(int32_t ragdollId) override {
        auto it = ragdolls_.find(ragdollId);
        if (it == ragdolls_.end()) return;
        RemoveInstanceFromWorld(*it->second);
        ragdolls_.erase(it);
    }

    void ClearAllRagdolls() override {
        for (auto& [id, inst] : ragdolls_) {
            RemoveInstanceFromWorld(*inst);
        }
        ragdolls_.clear();
    }

    void Step(float dt) override {
        if (!world_ || ragdolls_.empty() || dt <= 0.0f) return;
        const float clampedDt = std::min(dt, 0.05f);
        world_->stepSimulation(clampedDt, 4, 1.0f / 120.0f);
        for (auto& [id, inst] : ragdolls_) {
            inst->elapsedSec += clampedDt;
        }
    }

    bool GetRagdollPose(int32_t ragdollId, RagdollPoseSnapshot& outPose) const override {
        auto it = ragdolls_.find(ragdollId);
        if (it == ragdolls_.end()) {
            outPose.valid = false;
            return false;
        }
        const auto& inst = *it->second;
        bool allAsleep = true;
        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            const btRigidBody* body = inst.bodies[p].get();
            if (body->isActive()) {
                allAsleep = false;
            }
            const Mat3x4 xf = FromBtTransform(body->getWorldTransform());
            auto& dst = outPose.parts[p];
            dst.worldTransform = xf;
            dst.origin = xf.Translation();
            const Vec3* prevPtr = inst.hasPrevAngles ? &inst.prevAngles[p] : nullptr;
            MatrixToStudioAngles(xf, prevPtr, dst.studioAngles);
            inst.prevAngles[p] = dst.studioAngles;
            dst.active = true;
            dst.severed = false;
        }
        inst.hasPrevAngles = true;
        outPose.asleep = allAsleep;
        outPose.valid = true;
        return true;
    }

    bool GetRagdollDebugInfo(
        int32_t ragdollId,
        RagdollDebugInfo& outDebug,
        bool /*includeSubmodelLinks*/) const override {
        outDebug = RagdollDebugInfo{};
        auto it = ragdolls_.find(ragdollId);
        if (it == ragdolls_.end()) return false;

        const auto& inst = *it->second;
        const SlicedModelMeta& meta = skeletons_[inst.skeletonId];

        outDebug.valid = true;
        outDebug.mode = 1;
        outDebug.elapsedSec = inst.elapsedSec;
        outDebug.lastImpulseNs = inst.lastImpulseMag;

        float totalMass = 0.0f;
        Vec3 weightedPos{};
        Vec3 weightedVel{};
        bool allAsleep = true;

        std::array<Vec3, kRagdollPartCount> origins{};
        std::array<float, kRagdollPartCount> speeds{};

        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            const btRigidBody* body = inst.bodies[p].get();
            if (body->isActive()) allAsleep = false;

            const float m = static_cast<float>(body->getMass());
            const Vec3 pos = FromBt(body->getCenterOfMassPosition());
            const Vec3 vel = FromBt(body->getLinearVelocity());
            const float spd = Length(vel);

            origins[p] = pos;
            speeds[p] = spd;
            totalMass += m;
            weightedPos += pos * m;
            weightedVel += vel * m;

            if (spd > outDebug.maxPartSpeed) {
                outDebug.maxPartSpeed = spd;
                outDebug.fastestPartIndex = p;
            }
        }

        if (totalMass > 1e-4f) {
            outDebug.comPos = weightedPos / totalMass;
            outDebug.comVel = weightedVel / totalMass;
        }
        outDebug.isAsleep = allAsleep;
        outDebug.isRelaxed = true;
        outDebug.lines.reserve(24);

        // 10 parent->child joint skeleton links
        for (int32_t p = 1; p < kRagdollPartCount; ++p) {
            const int32_t par = GetRagdollPartParent(p);
            if (par < 0 || par >= kRagdollPartCount) continue;
            RagdollDebugLine line{};
            line.start = origins[par];
            line.end = origins[p];
            if (allAsleep) {
                line.r = 90; line.g = 140; line.b = 180; line.widthTenths = 8;
                line.kind = DebugLineKind::BoneAsleep;
            } else if (speeds[p] > 400.0f) {
                line.r = 255; line.g = 55; line.b = 55; line.widthTenths = 12;
                line.kind = DebugLineKind::BoneLimit;
            } else {
                line.r = 40; line.g = 255; line.b = 90; line.widthTenths = 10;
                line.kind = DebugLineKind::BoneNormal;
            }
            outDebug.lines.push_back(line);
        }

        // 11 capsule axis segments
        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            const Mat3x4 xf = FromBtTransform(inst.bodies[p]->getWorldTransform());
            const Vec3 axisW = Normalize(TransformVector(xf, meta.parts[p].capsuleAxisLocal));
            const float halfLen = std::max(2.0f, meta.parts[p].capsuleHalfLength);
            RagdollDebugLine capLine{};
            capLine.start = origins[p] - axisW * halfLen;
            capLine.end = origins[p] + axisW * halfLen;
            if (allAsleep) {
                capLine.r = 75; capLine.g = 115; capLine.b = 155; capLine.widthTenths = 6;
                capLine.kind = DebugLineKind::BoneAsleep;
            } else {
                capLine.r = 120; capLine.g = 255; capLine.b = 140; capLine.widthTenths = 8;
                capLine.kind = DebugLineKind::BoneNormal;
            }
            outDebug.lines.push_back(capLine);
        }

        if (Length(outDebug.comVel) > 12.0f) {
            RagdollDebugLine velLine{};
            velLine.start = outDebug.comPos;
            velLine.end = outDebug.comPos + outDebug.comVel * 0.25f;
            velLine.r = 0; velLine.g = 220; velLine.b = 255; velLine.widthTenths = 12;
            velLine.kind = DebugLineKind::Velocity;
            outDebug.lines.push_back(velLine);
        }

        if (inst.elapsedSec - inst.lastImpulseTimeSec <= 2.5f && inst.lastImpulseMag > 0.1f) {
            const float halfLen = std::clamp(inst.lastImpulseMag * 0.5f, 6.0f, 36.0f);
            RagdollDebugLine impLine{};
            impLine.start = inst.lastHitPosHl - inst.lastImpulseDir * halfLen;
            impLine.end = inst.lastHitPosHl + inst.lastImpulseDir * halfLen;
            impLine.r = 255; impLine.g = 50; impLine.b = 220; impLine.widthTenths = 14;
            impLine.kind = DebugLineKind::Impulse;
            outDebug.lines.push_back(impLine);
        }

        return true;
    }

    bool RaycastImpulse(
        const Vec3& from,
        const Vec3& to,
        float impulseMag,
        Vec3* outHitPos,
        int32_t* outHitRagdollId) override {
        if (!world_ || ragdolls_.empty()) return false;

        btCollisionWorld::ClosestRayResultCallback cb(ToBt(from), ToBt(to));
        cb.m_collisionFilterGroup = kColWorld;
        cb.m_collisionFilterMask = kColRagdoll;
        world_->rayTest(ToBt(from), ToBt(to), cb);

        if (!cb.hasHit() || !cb.m_collisionObject) return false;
        auto* tag = static_cast<BodyUserTag*>(cb.m_collisionObject->getUserPointer());
        if (!tag) return false;

        auto it = ragdolls_.find(tag->ragdollId);
        if (it == ragdolls_.end()) return false;

        // Wake entire ragdoll
        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            it->second->bodies[p]->activate(true);
        }

        btRigidBody* body = it->second->bodies[tag->partId].get();
        const Vec3 dir = Normalize(to - from);
        const float mass = static_cast<float>(body->getMass());
        const btVector3 relPos = cb.m_hitPointWorld - body->getCenterOfMassPosition();
        body->applyImpulse(ToBt(dir * (impulseMag * mass)), relPos);
        it->second->lastHitPosHl = FromBt(cb.m_hitPointWorld);
        it->second->lastImpulseDir = dir;
        it->second->lastImpulseMag = impulseMag * 0.15f;
        it->second->lastImpulseTimeSec = it->second->elapsedSec;

        if (outHitPos) *outHitPos = FromBt(cb.m_hitPointWorld);
        if (outHitRagdollId) *outHitRagdollId = tag->ragdollId;
        return true;
    }

private:
    void InitWorld() {
        broadphase_ = std::make_unique<btDbvtBroadphase>();
        collisionCfg_ = std::make_unique<btDefaultCollisionConfiguration>();
        dispatcher_ = std::make_unique<btCollisionDispatcher>(collisionCfg_.get());
        solver_ = std::make_unique<btSequentialImpulseConstraintSolver>();
        world_ = std::make_unique<btDiscreteDynamicsWorld>(
            dispatcher_.get(), broadphase_.get(), solver_.get(), collisionCfg_.get());
        // CS 1.6 gravity in GoldSrc units/s^2 (Z-down)
        world_->setGravity(btVector3(0.0f, 0.0f, -720.0f));
        world_->getSolverInfo().m_numIterations = 12;
    }

    void RemoveInstanceFromWorld(BulletRagdollInstance& inst) {
        if (!world_) return;
        for (auto& c : inst.constraints) {
            world_->removeConstraint(c.get());
        }
        inst.constraints.clear();
        for (int32_t p = 0; p < kRagdollPartCount; ++p) {
            if (inst.bodies[p]) {
                world_->removeRigidBody(inst.bodies[p].get());
            }
        }
    }

    void ClearWorldMesh() {
        if (world_ && worldBody_) {
            world_->removeRigidBody(worldBody_.get());
        }
        worldBody_.reset();
        worldMotion_.reset();
        worldShape_.reset();
        worldMeshInterface_.reset();
        worldVerts_.clear();
        worldIndices_.clear();
        worldTriCount_ = 0;
    }

    void ClearDynamicBoxes() {
        if (world_) {
            for (auto& b : dynBoxBodies_) {
                world_->removeRigidBody(b.get());
            }
        }
        dynBoxBodies_.clear();
        dynBoxMotions_.clear();
        dynBoxShapes_.clear();
    }

    std::unique_ptr<btBroadphaseInterface> broadphase_;
    std::unique_ptr<btDefaultCollisionConfiguration> collisionCfg_;
    std::unique_ptr<btCollisionDispatcher> dispatcher_;
    std::unique_ptr<btSequentialImpulseConstraintSolver> solver_;
    std::unique_ptr<btDiscreteDynamicsWorld> world_;

    std::vector<float> worldVerts_;
    std::vector<int32_t> worldIndices_;
    int32_t worldTriCount_ = 0;
    std::unique_ptr<btTriangleIndexVertexArray> worldMeshInterface_;
    std::unique_ptr<btBvhTriangleMeshShape> worldShape_;
    std::unique_ptr<btDefaultMotionState> worldMotion_;
    std::unique_ptr<btRigidBody> worldBody_;

    std::vector<std::unique_ptr<btCollisionShape>> dynBoxShapes_;
    std::vector<std::unique_ptr<btDefaultMotionState>> dynBoxMotions_;
    std::vector<std::unique_ptr<btRigidBody>> dynBoxBodies_;

    std::vector<SlicedModelMeta> skeletons_;
    std::unordered_map<int32_t, std::unique_ptr<BulletRagdollInstance>> ragdolls_;
    int32_t nextRagdollId_ = 1;
};

} // namespace

std::unique_ptr<IRagdollBackend> CreateBulletBackend() {
    return std::make_unique<BulletRagdollBackend>();
}

} // namespace ragdoll
