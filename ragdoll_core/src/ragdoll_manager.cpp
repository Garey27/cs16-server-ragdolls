#include "ragdoll_core/physics_backend.h"
#include "ragdoll_core/math_utils.h"

#include <algorithm>
#include <sstream>

namespace ragdoll {

RagdollManager::RagdollManager() {
    bullet_ = CreateBulletBackend();
}

RagdollManager::~RagdollManager() {
    ClearAllRagdolls();
}

bool RagdollManager::InitDelirium(const DeliriumConfig& cfg) {
    // Destroy any active Delirium ragdolls before replacing backend
    for (auto it = active_.begin(); it != active_.end();) {
        if (it->mode == PhysicsMode::Delirium) {
            if (delirium_) delirium_->DestroyRagdoll(it->backendId);
            it = active_.erase(it);
        } else {
            ++it;
        }
    }

    delirium_ = CreateDeliriumBackend(cfg);
    deliriumSkelIds_.assign(skeletons_.size(), -1);

    if (delirium_ && delirium_->IsAvailable()) {
        if (hasWorldMesh_) {
            delirium_->SetWorldMesh(cachedWorldMesh_);
        }
        for (size_t i = 0; i < skeletons_.size(); ++i) {
            deliriumSkelIds_[i] = delirium_->RegisterSkeleton(skeletons_[i]);
        }
        return true;
    }
    return false;
}

void RagdollManager::SetRequestedMode(PhysicsMode mode) {
    requestedMode_ = mode;
}

PhysicsMode RagdollManager::EffectiveMode() const {
    if (requestedMode_ == PhysicsMode::Off) return PhysicsMode::Off;
    if (requestedMode_ == PhysicsMode::Delirium) {
        if (delirium_ && delirium_->IsAvailable()) return PhysicsMode::Delirium;
        return PhysicsMode::Bullet; // graceful fallback
    }
    return PhysicsMode::Bullet;
}

void RagdollManager::SetMaxActiveRagdolls(int32_t maxCount) {
    maxActive_ = std::clamp(maxCount, 1, 20);
    while (static_cast<int32_t>(active_.size()) > maxActive_) {
        DestroyRagdoll(active_.front().handle);
    }
}

bool RagdollManager::IsDeliriumAvailable() const {
    return delirium_ && delirium_->IsAvailable();
}

std::string RagdollManager::StatusSummary() const {
    std::ostringstream ss;
    ss << "RequestedMode=" << static_cast<int>(requestedMode_)
       << " EffectiveMode=" << static_cast<int>(EffectiveMode())
       << " Active=" << active_.size() << "/" << maxActive_ << "\n";
    if (bullet_) ss << "  [Bullet]   " << bullet_->StatusSummary() << "\n";
    if (delirium_) ss << "  [Delirium] " << delirium_->StatusSummary() << "\n";
    else ss << "  [Delirium] not initialized\n";
    return ss.str();
}

void RagdollManager::ResetWorld() {
    ClearAllRagdolls();
    cachedWorldMesh_.vertices.clear();
    cachedWorldMesh_.indices.clear();
    hasWorldMesh_ = false;
    skeletons_.clear();
    bulletSkelIds_.clear();
    deliriumSkelIds_.clear();
    if (bullet_) bullet_->ResetWorld();
    if (delirium_) delirium_->ResetWorld();
}

bool RagdollManager::SetWorldMesh(const BspCollisionMesh& mesh) {
    cachedWorldMesh_ = mesh;
    hasWorldMesh_ = !mesh.Empty();
    bool ok = false;
    if (bullet_) ok |= bullet_->SetWorldMesh(mesh);
    if (delirium_ && delirium_->IsAvailable()) delirium_->SetWorldMesh(mesh);
    return ok;
}

void RagdollManager::SetDynamicBoxes(const DynamicCollisionBox* boxes, int32_t count) {
    if (bullet_) bullet_->SetDynamicBoxes(boxes, count);
    if (delirium_ && delirium_->IsAvailable()) delirium_->SetDynamicBoxes(boxes, count);
}

int32_t RagdollManager::RegisterSkeleton(const SlicedModelMeta& meta) {
    const int32_t id = static_cast<int32_t>(skeletons_.size());
    skeletons_.push_back(meta);
    bulletSkelIds_.push_back(bullet_ ? bullet_->RegisterSkeleton(meta) : -1);
    deliriumSkelIds_.push_back((delirium_ && delirium_->IsAvailable()) ? delirium_->RegisterSkeleton(meta) : -1);
    return id;
}

const SlicedModelMeta* RagdollManager::GetSkeletonMeta(int32_t skeletonId) const {
    if (skeletonId < 0 || static_cast<size_t>(skeletonId) >= skeletons_.size()) return nullptr;
    return &skeletons_[skeletonId];
}

int32_t RagdollManager::SpawnRagdoll(
    int32_t skeletonId,
    const std::vector<Mat3x4>& nowBones,
    const std::vector<Mat3x4>& prevBones,
    float poseDt,
    const RagdollHitInfo& hit,
    int32_t* outEvictedHandle) {
    if (outEvictedHandle) *outEvictedHandle = -1;
    const PhysicsMode mode = EffectiveMode();
    if (mode == PhysicsMode::Off) return -1;
    if (skeletonId < 0 || static_cast<size_t>(skeletonId) >= skeletons_.size()) return -1;

    // Evict oldest ragdoll if pool is full
    if (static_cast<int32_t>(active_.size()) >= maxActive_ && !active_.empty()) {
        const int32_t oldest = active_.front().handle;
        DestroyRagdoll(oldest);
        if (outEvictedHandle) *outEvictedHandle = oldest;
    }

    int32_t backendId = -1;
    PhysicsMode actualMode = mode;

    if (mode == PhysicsMode::Delirium && delirium_ && delirium_->IsAvailable() && deliriumSkelIds_[skeletonId] >= 0) {
        backendId = delirium_->SpawnRagdoll(deliriumSkelIds_[skeletonId], nowBones, prevBones, poseDt, hit);
    }
    // Fallback to Bullet if Delirium failed to spawn for a weird custom rig
    if (backendId < 0 && bullet_ && bulletSkelIds_[skeletonId] >= 0) {
        actualMode = PhysicsMode::Bullet;
        backendId = bullet_->SpawnRagdoll(bulletSkelIds_[skeletonId], nowBones, prevBones, poseDt, hit);
    }
    if (backendId < 0) return -1;

    const int32_t handle = nextHandle_++;
    active_.push_back({handle, actualMode, backendId});
    return handle;
}

void RagdollManager::DestroyRagdoll(int32_t handle) {
    auto it = std::find_if(active_.begin(), active_.end(), [handle](const Entry& e) { return e.handle == handle; });
    if (it == active_.end()) return;
    if (it->mode == PhysicsMode::Bullet && bullet_) {
        bullet_->DestroyRagdoll(it->backendId);
    } else if (it->mode == PhysicsMode::Delirium && delirium_) {
        delirium_->DestroyRagdoll(it->backendId);
    }
    active_.erase(it);
}

void RagdollManager::ClearAllRagdolls() {
    if (bullet_) bullet_->ClearAllRagdolls();
    if (delirium_) delirium_->ClearAllRagdolls();
    active_.clear();
}

void RagdollManager::Step(float dt) {
    bool hasBullet = false;
    bool hasDelirium = false;
    for (const auto& e : active_) {
        if (e.mode == PhysicsMode::Bullet) hasBullet = true;
        else if (e.mode == PhysicsMode::Delirium) hasDelirium = true;
    }
    if (hasBullet && bullet_) bullet_->Step(dt);
    if (hasDelirium && delirium_) delirium_->Step(dt);
}

bool RagdollManager::GetRagdollPose(int32_t handle, RagdollPoseSnapshot& outPose) const {
    auto it = std::find_if(active_.begin(), active_.end(), [handle](const Entry& e) { return e.handle == handle; });
    if (it == active_.end()) {
        outPose.valid = false;
        return false;
    }
    if (it->mode == PhysicsMode::Bullet && bullet_) {
        return bullet_->GetRagdollPose(it->backendId, outPose);
    }
    if (it->mode == PhysicsMode::Delirium && delirium_) {
        return delirium_->GetRagdollPose(it->backendId, outPose);
    }
    outPose.valid = false;
    return false;
}

bool RagdollManager::GetRagdollDebugInfo(
    int32_t handle,
    RagdollDebugInfo& outDebug,
    bool includeSubmodelLinks) const {
    auto it = std::find_if(active_.begin(), active_.end(), [handle](const Entry& e) { return e.handle == handle; });
    if (it == active_.end()) {
        outDebug.valid = false;
        return false;
    }
    if (it->mode == PhysicsMode::Bullet && bullet_) {
        return bullet_->GetRagdollDebugInfo(it->backendId, outDebug, includeSubmodelLinks);
    }
    if (it->mode == PhysicsMode::Delirium && delirium_) {
        return delirium_->GetRagdollDebugInfo(it->backendId, outDebug, includeSubmodelLinks);
    }
    outDebug.valid = false;
    return false;
}

bool RagdollManager::RaycastImpulse(
    const Vec3& from,
    const Vec3& to,
    float impulseMag,
    Vec3* outHitPos,
    int32_t* outHitHandle) {
    Vec3 bestPos{};
    float bestDistSq = 1e18f;
    int32_t bestHandle = -1;

    auto tryBackend = [&](IRagdollBackend* backend, PhysicsMode mode) {
        if (!backend || !backend->IsAvailable()) return;
        Vec3 hitPos{};
        int32_t backendId = -1;
        if (backend->RaycastImpulse(from, to, impulseMag, &hitPos, &backendId)) {
            const float d2 = LengthSq(hitPos - from);
            if (d2 < bestDistSq) {
                for (const auto& e : active_) {
                    if (e.mode == mode && e.backendId == backendId) {
                        bestDistSq = d2;
                        bestPos = hitPos;
                        bestHandle = e.handle;
                        break;
                    }
                }
            }
        }
    };

    tryBackend(delirium_.get(), PhysicsMode::Delirium);
    tryBackend(bullet_.get(), PhysicsMode::Bullet);

    if (bestHandle < 0) return false;
    if (outHitPos) *outHitPos = bestPos;
    if (outHitHandle) *outHitHandle = bestHandle;
    return true;
}

} // namespace ragdoll
