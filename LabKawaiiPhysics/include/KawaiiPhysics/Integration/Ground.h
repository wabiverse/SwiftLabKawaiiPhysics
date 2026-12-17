#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <cstdint>

namespace KawaiiPhysics {

struct GroundHit {
    bool hit = false;
    bool noGround = false; // explicit no-ground; ignores hit and disables fallback
    Vec3 location{0.0, 0.0, 0.0};
    Vec3 normal{0.0, 0.0, 1.0};
    uint64_t componentId = 0; // optional host identity for tracking moving floors
};

// Replaces upstream IKawaiiPhysicsGroundProvider / CharacterMovement CurrentFloor
// / downward trace. Called from preUpdate on the allowed host thread.
class GroundProvider {
public:
    virtual ~GroundProvider() = default;
    virtual GroundHit sampleGround(uint64_t queryingEntity, const Transform& componentToWorld) const = 0;
};

} // namespace KawaiiPhysics
