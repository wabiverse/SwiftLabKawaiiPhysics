#pragma once

#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Library/CoreTypes.h>

#include <cstdint>
#include <vector>

namespace KawaiiPhysics {

enum class CollisionLimitType : uint8_t {
    None,
    Spherical,
    Capsule,
    Box,
    Planar,
    TaperedCapsule,
    Convex,
};

enum class CollisionSourceType : uint8_t {
    AnimNode,
    DataAsset,
    PhysicsAsset,
    Mirror,
    SimpleWorld,
    Shared,
};

enum class SphericalLimitType : uint8_t {
    Outer,
    Inner,
};

// Base for collision limit data. Editor-only GUID/type metadata is omitted from
// the portable core; offsetRotation is stored as a quaternion equivalent to
// upstream's rotator offset.
struct CollisionLimitBase {
    BoneReference drivingBone;
    Vec3 offsetLocation{};
    Quat offsetRotation{};
    Vec3 location{};
    Quat rotation{};
    bool enabled = true;
    CollisionSourceType sourceType = CollisionSourceType::AnimNode;

    void updateRuntimeCache() {}
};

struct SphericalLimit : CollisionLimitBase {
    float radius = 5.0f;
    SphericalLimitType limitType = SphericalLimitType::Outer;
};

struct CapsuleLimit : CollisionLimitBase {
    float radius = 5.0f;
    float length = 10.0f;

    // Runtime cache recomputed every step (not serialized).
    Vec3 cachedStartPoint{};
    Vec3 cachedEndPoint{};
    Vec3 cachedFallbackPushDir{};

    void updateRuntimeCache() {
        const Vec3 axisZ = rotation.axisZ();
        const double halfLength = static_cast<double>(length) * 0.5;
        cachedStartPoint = location + axisZ * halfLength;
        cachedEndPoint = location - axisZ * halfLength;
        cachedFallbackPushDir = rotation.axisX();
    }
};

struct TaperedCapsuleLimit : CollisionLimitBase {
    float radius0 = 5.0f; // +Z end
    float radius1 = 5.0f; // -Z end
    float length = 10.0f; // distance between endpoint sphere centers

    // Runtime cache recomputed every step (not serialized).
    Vec3 cachedStartPoint{};
    Vec3 cachedEndPoint{};
    Vec3 cachedSegment{};
    double cachedSegmentSizeSq = 0.0;
    Vec3 cachedFallbackPushDir{};

    void updateRuntimeCache() {
        const Vec3 axisZ = rotation.axisZ();
        const double halfLength = static_cast<double>(effectiveLength()) * 0.5;
        cachedStartPoint = location + axisZ * halfLength;
        cachedEndPoint = location - axisZ * halfLength;
        cachedSegment = cachedEndPoint - cachedStartPoint;
        cachedSegmentSizeSq = cachedSegment.lengthSquared();
        cachedFallbackPushDir = rotation.axisX();
    }

    float clampedRadius0() const { return radius0 > 0.0f ? radius0 : 0.0f; }
    float clampedRadius1() const { return radius1 > 0.0f ? radius1 : 0.0f; }
    float effectiveLength() const { return length > 0.0f ? length : 0.0f; }

    // When Length <= |Radius0 - Radius1| the smaller endpoint sphere is
    // contained in the larger one, so the hull degenerates to that sphere.
    bool usesSphereFallback() const {
        const float radiusDifference = clampedRadius0() - clampedRadius1();
        const float absDifference = radiusDifference >= 0.0f ? radiusDifference : -radiusDifference;
        return effectiveLength() <= absDifference + kKindaSmallNumber;
    }

    float fallbackSphereRadius() const {
        return clampedRadius0() >= clampedRadius1() ? clampedRadius0() : clampedRadius1();
    }

    Vec3 fallbackSphereCenter() const {
        const double halfLength = static_cast<double>(effectiveLength()) * 0.5;
        const double direction = clampedRadius0() >= clampedRadius1() ? 1.0 : -1.0;
        return location + rotation.axisZ() * (halfLength * direction);
    }
};

struct BoxLimit : CollisionLimitBase {
    Vec3 extent{5.0, 5.0, 5.0};

    Vec3 clampedExtent() const {
        return {
            extent.x > 0.0 ? extent.x : 0.0,
            extent.y > 0.0 ? extent.y : 0.0,
            extent.z > 0.0 ? extent.z : 0.0,
        };
    }

    // Runtime cache recomputed every step (not serialized).
    Transform cachedBoxTransform{};
    Box cachedLocalBox{};

    void updateRuntimeCache() {
        cachedBoxTransform = Transform{};
        cachedBoxTransform.rotation = rotation;
        cachedBoxTransform.translation = location;
        const Vec3 clamped = clampedExtent();
        cachedLocalBox = Box{-clamped, clamped};
    }
};

struct PlanarLimit : CollisionLimitBase {
    Plane plane{};

    // Runtime cache recomputed every step (not serialized).
    Vec3 cachedNormal{};
    Plane previousStepPlane{};
    bool hasPreviousStepPlane = false;

    void updateRuntimeCache() {
        // Upstream Rotation.GetUpVector() is the rotation's Z/up axis.
        cachedNormal = rotation.axisZ();
    }
};

struct ConvexLimit : CollisionLimitBase {
    std::vector<Plane> localPlanes;
    Box localBounds{};
    // Debug geometry retained in portable builds for optional debug renderers.
    std::vector<Vec3> localVertices;
    std::vector<int32_t> localEdges;

    // Runtime cache recomputed every step (not serialized).
    Transform cachedConvexTransform{};

    void updateRuntimeCache() {
        cachedConvexTransform = Transform{};
        cachedConvexTransform.rotation = rotation;
        cachedConvexTransform.translation = location;
    }
};

} // namespace KawaiiPhysics
