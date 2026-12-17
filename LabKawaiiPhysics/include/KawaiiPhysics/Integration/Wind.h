#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

namespace KawaiiPhysics {

struct WindSample {
    Vec3 direction{0.0, 0.0, 0.0}; // world-space direction
    double speed = 0.0;
    double minGust = 0.0;
    double maxGust = 0.0;
};

// Replaces engine scene wind-source queries. Called during the host-preUpdate
// sampling phase at cached node/bone world positions; null disables scene wind.
class WindProvider {
public:
    virtual ~WindProvider() = default;
    virtual WindSample sampleWind(const Vec3& worldPosition) const = 0;
};

} // namespace KawaiiPhysics
