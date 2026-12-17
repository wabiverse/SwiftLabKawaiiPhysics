#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.h>

#include <cstdint>

namespace KawaiiPhysics {

struct SharedCollisionData;
struct SharedPublisherState;
struct GustRequest;

// Opaque host/group key replacing (actor family root + gameplay tag). The engine
// sidecar derives it from actor family and mapped gameplay tag; LabGL/tests use
// any pair. Core registry protocol never inspects the contents.
struct SharedGroupKey {
    uint64_t space = 0;
    uint64_t id = 0;

    constexpr bool operator==(const SharedGroupKey& other) const {
        return space == other.space && id == other.id;
    }
    constexpr bool operator!=(const SharedGroupKey& other) const { return !(*this == other); }
};

// Portable protocol replacing the non-engine portion of upstream
// UKawaiiPhysicsSharedCollisionSubsystem. Core provides a concrete
// SharedCollisionRegistry implementation; host adapters gather shapes, assign
// group/source ids, and tick/publish entries.
class SharedCollisionService {
public:
    virtual ~SharedCollisionService() = default;

    virtual void publishCollision(SharedGroupKey group, uint64_t sourceId,
                                  const SharedCollisionData& data, uint64_t frame) = 0;
    virtual void removeCollisionSource(SharedGroupKey group, uint64_t sourceId) = 0;
    virtual bool readMergedCollision(SharedGroupKey group, SharedCollisionData& out) const = 0;

    virtual bool publishSimpleWorldDesc(SharedGroupKey group, uint64_t sourceId,
                                        const SimpleWorldCollisionDesc& desc, uint64_t frame) = 0;
    virtual void removeSimpleWorldDesc(SharedGroupKey group, uint64_t sourceId) = 0;
    virtual bool readMergedSimpleWorldDesc(SharedGroupKey group, SimpleWorldCollisionDesc& out) const = 0;

    virtual bool publishPublisherState(SharedGroupKey group, uint64_t providerId,
                                       const SharedPublisherState& state, uint64_t frame) = 0;
    virtual bool readPublisherState(SharedGroupKey group, SharedPublisherState& out) const = 0;
    virtual void requestGust(SharedGroupKey group, const GustRequest& request) = 0;
};

} // namespace KawaiiPhysics
