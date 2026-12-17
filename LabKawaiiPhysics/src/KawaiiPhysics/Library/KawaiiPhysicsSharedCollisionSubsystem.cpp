#include "KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionSubsystem.h"

#include <algorithm>

namespace KawaiiPhysics {
namespace {

void appendCollisionData(SharedCollisionData& out, const SharedCollisionData& source) {
    out.sphericalLimits.insert(out.sphericalLimits.end(), source.sphericalLimits.begin(), source.sphericalLimits.end());
    out.capsuleLimits.insert(out.capsuleLimits.end(), source.capsuleLimits.begin(), source.capsuleLimits.end());
    out.taperedCapsuleLimits.insert(out.taperedCapsuleLimits.end(), source.taperedCapsuleLimits.begin(), source.taperedCapsuleLimits.end());
    out.boxLimits.insert(out.boxLimits.end(), source.boxLimits.begin(), source.boxLimits.end());
    out.planarLimits.insert(out.planarLimits.end(), source.planarLimits.begin(), source.planarLimits.end());
    out.convexLimits.insert(out.convexLimits.end(), source.convexLimits.begin(), source.convexLimits.end());
}

} // namespace

SharedCollisionRegistry::SharedCollisionRegistry(uint64_t maxAgeFrames) : maxAgeFrames_(maxAgeFrames) {}

SharedCollisionRegistry::GroupEntry* SharedCollisionRegistry::findGroup(SharedGroupKey group) {
    const auto it = groups_.find(makeStorageKey(group));
    return it == groups_.end() ? nullptr : &it->second;
}

const SharedCollisionRegistry::GroupEntry* SharedCollisionRegistry::findGroup(SharedGroupKey group) const {
    const auto it = groups_.find(makeStorageKey(group));
    return it == groups_.end() ? nullptr : &it->second;
}

SharedCollisionRegistry::GroupEntry& SharedCollisionRegistry::findOrCreateGroup(SharedGroupKey group) {
    return groups_[makeStorageKey(group)];
}

void SharedCollisionRegistry::removeExpiredSlots(GroupEntry& entry) const {
    if (maxAgeFrames_ == 0 || latestFrame_ < maxAgeFrames_) {
        return;
    }
    const uint64_t oldestAllowed = latestFrame_ - maxAgeFrames_;
    for (auto it = entry.collisionSlots.begin(); it != entry.collisionSlots.end();) {
        if (it->second.frame < oldestAllowed) {
            it = entry.collisionSlots.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = entry.descSlots.begin(); it != entry.descSlots.end();) {
        if (it->second.frame < oldestAllowed) {
            it = entry.descSlots.erase(it);
        } else {
            ++it;
        }
    }
    for (auto it = entry.publisherSlots.begin(); it != entry.publisherSlots.end();) {
        if (it->second.frame < oldestAllowed) {
            it = entry.publisherSlots.erase(it);
        } else {
            ++it;
        }
    }
}

void SharedCollisionRegistry::publishCollision(SharedGroupKey group, uint64_t sourceId,
                                               const SharedCollisionData& data, uint64_t frame) {
    if (sourceId == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latestFrame_ = std::max(latestFrame_, frame);
    GroupEntry& entry = findOrCreateGroup(group);
    entry.collisionSlots[sourceId] = CollisionSlot{data, frame};
    removeExpiredSlots(entry);
}

void SharedCollisionRegistry::removeCollisionSource(SharedGroupKey group, uint64_t sourceId) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (GroupEntry* entry = findGroup(group)) {
        entry->collisionSlots.erase(sourceId);
    }
}

bool SharedCollisionRegistry::readMergedCollision(SharedGroupKey group, SharedCollisionData& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    out.reset();
    const GroupEntry* entry = findGroup(group);
    if (!entry) {
        return false;
    }
    // Remove expired slots via mutable scope on non-const view helper: recompute alive set.
    const uint64_t oldestAllowed = (maxAgeFrames_ > 0 && latestFrame_ >= maxAgeFrames_)
                                       ? latestFrame_ - maxAgeFrames_
                                       : 0;
    bool found = false;
    for (const auto& [sourceId, slot] : entry->collisionSlots) {
        (void)sourceId;
        if (maxAgeFrames_ > 0 && slot.frame < oldestAllowed) {
            continue;
        }
        appendCollisionData(out, slot.data);
        found = true;
    }
    return found;
}

bool SharedCollisionRegistry::publishSimpleWorldDesc(SharedGroupKey group, uint64_t sourceId,
                                                   const SimpleWorldCollisionDesc& desc, uint64_t frame) {
    if (sourceId == 0) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latestFrame_ = std::max(latestFrame_, frame);
    GroupEntry& entry = findOrCreateGroup(group);
    entry.descSlots[sourceId] = DescSlot{desc, frame};
    removeExpiredSlots(entry);
    return true;
}

void SharedCollisionRegistry::removeSimpleWorldDesc(SharedGroupKey group, uint64_t sourceId) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (GroupEntry* entry = findGroup(group)) {
        entry->descSlots.erase(sourceId);
    }
}

bool SharedCollisionRegistry::readMergedSimpleWorldDesc(SharedGroupKey group,
                                                       SimpleWorldCollisionDesc& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    out = SimpleWorldCollisionDesc{};
    const GroupEntry* entry = findGroup(group);
    if (!entry || entry->descSlots.empty()) {
        return false;
    }
    const uint64_t oldestAllowed = (maxAgeFrames_ > 0 && latestFrame_ >= maxAgeFrames_)
                                       ? latestFrame_ - maxAgeFrames_
                                       : 0;
    std::vector<SimpleWorldCollisionDesc> descs;
    for (const auto& [sourceId, slot] : entry->descSlots) {
        (void)sourceId;
        if (maxAgeFrames_ > 0 && slot.frame < oldestAllowed) {
            continue;
        }
        descs.push_back(slot.desc);
    }
    if (descs.empty()) {
        return false;
    }
    out = SimpleWorldCollisionDesc::merge(descs);
    return true;
}

bool SharedCollisionRegistry::publishPublisherState(SharedGroupKey group, uint64_t providerId,
                                                    const SharedPublisherState& state, uint64_t frame) {
    if (providerId == 0) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latestFrame_ = std::max(latestFrame_, frame);
    GroupEntry& entry = findOrCreateGroup(group);
    entry.publisherSlots[providerId] = PublisherSlot{providerId, state, frame};
    removeExpiredSlots(entry);
    return true;
}

bool SharedCollisionRegistry::readPublisherState(SharedGroupKey group, SharedPublisherState& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const GroupEntry* entry = findGroup(group);
    if (!entry || entry->publisherSlots.empty()) {
        return false;
    }
    const PublisherSlot& slot = entry->publisherSlots.begin()->second;
    out = slot.state;
    return true;
}

void SharedCollisionRegistry::requestGust(SharedGroupKey group, const GustRequest& request) {
    std::lock_guard<std::mutex> lock(mutex_);
    findOrCreateGroup(group).gustRequests.push_back(request);
}

bool SharedCollisionRegistry::takeGustRequests(SharedGroupKey group, std::vector<GustRequest>& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    GroupEntry* entry = findGroup(group);
    if (!entry || entry->gustRequests.empty()) {
        out.clear();
        return false;
    }
    out = std::move(entry->gustRequests);
    entry->gustRequests.clear();
    return true;
}

void SharedCollisionRegistry::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    groups_.clear();
    latestFrame_ = 0;
}

void SharedCollisionRegistry::setMaxAgeFrames(uint64_t maxAgeFrames) {
    std::lock_guard<std::mutex> lock(mutex_);
    maxAgeFrames_ = maxAgeFrames;
}

} // namespace KawaiiPhysics
