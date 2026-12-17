#pragma once

#include <KawaiiPhysics/Integration/Skeleton.h>

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace KawaiiPhysics {

// Portable replacement for engine collision channel/response filters. Host adapters
// translate these into their native collision query policy.
struct CollisionFilter {
    uint64_t selfEntity = 0;
    std::span<const BoneReference> ignoreBones{};
    std::span<const std::string> ignoreBonePrefixes{};
};

struct SphereSweepQuery {
    Vec3 start{0.0, 0.0, 0.0};
    Vec3 end{0.0, 0.0, 0.0};
    double radius = 0.0;
    bool multi = false;
    CollisionFilter filter{};
};

struct CollisionHit {
    Vec3 location{0.0, 0.0, 0.0};
    Vec3 normal{0.0, 0.0, 0.0};
    double penetrationDepth = 0.0;
    bool startPenetrating = false;
    bool blocking = true;
    uint64_t entityId = 0;
    BoneIndex hitBone = kInvalidBone;
    std::string hitBoneName;
};

// Host-implemented world collision query (engine world sweeps, LabGL scene query,
// tests fake, or a future Jolt-backed adapter). Null disables world collision.
class CollisionWorld {
public:
    virtual ~CollisionWorld() = default;
    // Returns true when at least one hit was appended to outHits. For single
    // sweeps the adapter appends at most the blocking/nearest hit as defined by
    // the query semantics; for multi sweeps it appends blocking hits.
    virtual bool sweepSphere(const SphereSweepQuery& query, std::vector<CollisionHit>& outHits) const = 0;
};

} // namespace KawaiiPhysics
