#pragma once

#include <KawaiiPhysics/Integration/SharedCollision.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSharedPublisherTypes.h>

#include <cstdint>
#include <map>
#include <mutex>
#include <utility>
#include <vector>

namespace KawaiiPhysics {

// Thread-safe portable replacement for the non-engine storage/protocol portion of
// UKawaiiPhysicsSharedCollisionSubsystem. Host adapters gather collision
// shapes/ground/descs and publish them here; PhysicsNodes read merged data.
class SharedCollisionRegistry : public SharedCollisionService {
public:
    explicit SharedCollisionRegistry(uint64_t maxAgeFrames = 60);

    void publishCollision(SharedGroupKey group, uint64_t sourceId,
                          const SharedCollisionData& data, uint64_t frame) override;
    void removeCollisionSource(SharedGroupKey group, uint64_t sourceId) override;
    bool readMergedCollision(SharedGroupKey group, SharedCollisionData& out) const override;

    bool publishSimpleWorldDesc(SharedGroupKey group, uint64_t sourceId,
                                const SimpleWorldCollisionDesc& desc, uint64_t frame) override;
    void removeSimpleWorldDesc(SharedGroupKey group, uint64_t sourceId) override;
    bool readMergedSimpleWorldDesc(SharedGroupKey group, SimpleWorldCollisionDesc& out) const override;

    bool publishPublisherState(SharedGroupKey group, uint64_t providerId,
                               const SharedPublisherState& state, uint64_t frame) override;
    bool readPublisherState(SharedGroupKey group, SharedPublisherState& out) const override;
    void requestGust(SharedGroupKey group, const GustRequest& request) override;

    // Test/host helpers.
    bool takeGustRequests(SharedGroupKey group, std::vector<GustRequest>& out);
    void clear();
    void setMaxAgeFrames(uint64_t maxAgeFrames);

private:
    struct CollisionSlot {
        SharedCollisionData data;
        uint64_t frame = 0;
    };
    struct DescSlot {
        SimpleWorldCollisionDesc desc;
        uint64_t frame = 0;
    };
    struct PublisherSlot {
        uint64_t providerId = 0;
        SharedPublisherState state;
        uint64_t frame = 0;
    };
    struct GroupEntry {
        std::map<uint64_t, CollisionSlot> collisionSlots;
        std::map<uint64_t, DescSlot> descSlots;
        std::map<uint64_t, PublisherSlot> publisherSlots;
        std::vector<GustRequest> gustRequests;
    };

    using StorageKey = std::pair<uint64_t, uint64_t>;
    static StorageKey makeStorageKey(SharedGroupKey group) { return {group.space, group.id}; }

    GroupEntry* findGroup(SharedGroupKey group);
    const GroupEntry* findGroup(SharedGroupKey group) const;
    GroupEntry& findOrCreateGroup(SharedGroupKey group);
    void removeExpiredSlots(GroupEntry& entry) const;

    mutable std::mutex mutex_;
    std::map<StorageKey, GroupEntry> groups_;
    uint64_t maxAgeFrames_ = 60;
    uint64_t latestFrame_ = 0;
};

} // namespace KawaiiPhysics
