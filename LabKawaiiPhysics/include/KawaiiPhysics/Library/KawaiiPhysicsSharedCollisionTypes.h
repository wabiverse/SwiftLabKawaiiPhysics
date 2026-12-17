#pragma once

#include <KawaiiPhysics/Library/KawaiiPhysicsCollisionLimits.h>

#include <vector>

namespace KawaiiPhysics {

// Pre-computed collision data shared between PhysicsNodes (in the documented
// component/world space of the publishing/reading side).
struct SharedCollisionData {
    std::vector<SphericalLimit> sphericalLimits;
    std::vector<CapsuleLimit> capsuleLimits;
    std::vector<TaperedCapsuleLimit> taperedCapsuleLimits;
    std::vector<BoxLimit> boxLimits;
    std::vector<PlanarLimit> planarLimits;
    std::vector<ConvexLimit> convexLimits;

    void reset() {
        sphericalLimits.clear();
        capsuleLimits.clear();
        taperedCapsuleLimits.clear();
        boxLimits.clear();
        planarLimits.clear();
        convexLimits.clear();
    }

    bool isEmpty() const {
        return sphericalLimits.empty() && capsuleLimits.empty() && taperedCapsuleLimits.empty() &&
               boxLimits.empty() && planarLimits.empty() && convexLimits.empty();
    }
};

} // namespace KawaiiPhysics
