#include "KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace KawaiiPhysics {
namespace {

void appendUnique(std::vector<int32_t>& values, int32_t value) {
    if (std::find(values.begin(), values.end(), value) == values.end()) {
        values.push_back(value);
    }
}

template <typename LimitType>
LimitType transformLimit(const LimitType& source, const Transform& componentTM, double radiusScale) {
    (void)radiusScale;
    LimitType result = source;
    result.location = componentTM.transformPosition(source.location);
    result.rotation = (componentTM.rotation * source.rotation).normalized();
    return result;
}

template <>
SphericalLimit transformLimit<SphericalLimit>(const SphericalLimit& source, const Transform& componentTM,
                                              double radiusScale) {
    SphericalLimit result = source;
    result.location = componentTM.transformPosition(source.location);
    result.rotation = (componentTM.rotation * source.rotation).normalized();
    result.radius = static_cast<float>(static_cast<double>(source.radius) * radiusScale);
    return result;
}

template <>
CapsuleLimit transformLimit<CapsuleLimit>(const CapsuleLimit& source, const Transform& componentTM,
                                          double radiusScale) {
    CapsuleLimit result = source;
    result.location = componentTM.transformPosition(source.location);
    result.rotation = (componentTM.rotation * source.rotation).normalized();
    result.radius = static_cast<float>(static_cast<double>(source.radius) * radiusScale);
    return result;
}

template <>
TaperedCapsuleLimit transformLimit<TaperedCapsuleLimit>(const TaperedCapsuleLimit& source,
                                                        const Transform& componentTM, double radiusScale) {
    TaperedCapsuleLimit result = source;
    result.location = componentTM.transformPosition(source.location);
    result.rotation = (componentTM.rotation * source.rotation).normalized();
    result.radius0 = static_cast<float>(static_cast<double>(source.radius0) * radiusScale);
    result.radius1 = static_cast<float>(static_cast<double>(source.radius1) * radiusScale);
    return result;
}

template <>
PlanarLimit transformLimit<PlanarLimit>(const PlanarLimit& source, const Transform& componentTM,
                                        double radiusScale) {
    (void)radiusScale;
    PlanarLimit result = source;
    result.location = componentTM.transformPosition(source.location);
    result.rotation = (componentTM.rotation * source.rotation).normalized();
    const Vec3 normal = result.rotation.axisZ();
    result.cachedNormal = normal;
    result.plane = Plane(normal, normal.dot(result.location));
    return result;
}

template <typename LimitType>
void appendTransformed(const std::vector<LimitType>& localLimits, const Transform& componentTM,
                       std::vector<LimitType>& outWorldLimits, double radiusScale) {
    outWorldLimits.reserve(outWorldLimits.size() + localLimits.size());
    for (const LimitType& local : localLimits) {
        LimitType world = transformLimit<LimitType>(local, componentTM, radiusScale);
        world.enabled = true;
        world.sourceType = CollisionSourceType::SimpleWorld;
        world.updateRuntimeCache();
        outWorldLimits.push_back(world);
    }
}

bool isFiniteVec(const Vec3& value) {
    return isFinite(value.x) && isFinite(value.y) && isFinite(value.z);
}

} // namespace

SimpleWorldCollisionDesc SimpleWorldCollisionDesc::merge(
    const std::vector<SimpleWorldCollisionDesc>& descs) {
    SimpleWorldCollisionDesc merged;
    if (descs.empty()) {
        return merged;
    }
    merged = descs.front();
    merged.objectTypes.clear();

    bool allGatherRadiusOverridden = true;
    float maxGatherRadiusOverride = 0.0f;
    bool hasEmptyObjectTypes = false;
    for (const SimpleWorldCollisionDesc& desc : descs) {
        merged.gatherIntervalSec = std::min(merged.gatherIntervalSec, desc.gatherIntervalSec);
        if (desc.gatherRadiusOverride > kKindaSmallNumber) {
            maxGatherRadiusOverride = std::max(maxGatherRadiusOverride, desc.gatherRadiusOverride);
        } else {
            allGatherRadiusOverridden = false;
        }
        if (merged.collisionChannel == -1 && desc.collisionChannel != -1) {
            merged.collisionChannel = desc.collisionChannel;
        }
        if (desc.objectTypes.empty()) {
            hasEmptyObjectTypes = true;
        } else {
            for (int32_t type : desc.objectTypes) {
                appendUnique(merged.objectTypes, type);
            }
        }
        if (static_cast<uint8_t>(desc.convexFallbackShape) < static_cast<uint8_t>(merged.convexFallbackShape)) {
            merged.convexFallbackShape = desc.convexFallbackShape;
        }
        if (static_cast<uint8_t>(desc.skeletalMeshCollision) > static_cast<uint8_t>(merged.skeletalMeshCollision)) {
            merged.skeletalMeshCollision = desc.skeletalMeshCollision;
        }
        merged.groundCollision = merged.groundCollision || desc.groundCollision;
        if (desc.gatherScope == SimpleWorldGatherScope::ActorFamily) {
            merged.gatherScope = SimpleWorldGatherScope::ActorFamily;
        }
        merged.gatherFamilyMembers = merged.gatherFamilyMembers || desc.gatherFamilyMembers;
        merged.providerDisabled = merged.providerDisabled && desc.providerDisabled;
    }
    if (hasEmptyObjectTypes) {
        appendUnique(merged.objectTypes, SimpleWorldCollision::kObjectTypeWorldStatic);
        appendUnique(merged.objectTypes, SimpleWorldCollision::kObjectTypeWorldDynamic);
    }
    merged.gatherRadiusOverride = maxGatherRadiusOverride;
    merged.gatherRadiusAllOverridden = allGatherRadiusOverridden;
    return merged;
}

bool SimpleWorldCollisionDesc::doesChangeRequireRegather(const SimpleWorldCollisionDesc& oldDesc,
                                                          const SimpleWorldCollisionDesc& newDesc) {
    return oldDesc.objectTypes != newDesc.objectTypes ||
           oldDesc.convexFallbackShape != newDesc.convexFallbackShape ||
           oldDesc.skeletalMeshCollision != newDesc.skeletalMeshCollision ||
           oldDesc.groundCollision != newDesc.groundCollision ||
           oldDesc.gatherRadiusOverride != newDesc.gatherRadiusOverride ||
           oldDesc.gatherRadiusAllOverridden != newDesc.gatherRadiusAllOverridden ||
           oldDesc.collisionChannel != newDesc.collisionChannel ||
           oldDesc.gatherScope != newDesc.gatherScope ||
           oldDesc.gatherFamilyMembers != newDesc.gatherFamilyMembers ||
           oldDesc.providerDisabled != newDesc.providerDisabled;
}

bool SimpleWorldCollisionDesc::operator==(const SimpleWorldCollisionDesc& other) const {
    return gatherIntervalSec == other.gatherIntervalSec &&
           gatherRadiusOverride == other.gatherRadiusOverride &&
           gatherRadiusAllOverridden == other.gatherRadiusAllOverridden &&
           collisionChannel == other.collisionChannel &&
           objectTypes == other.objectTypes &&
           convexFallbackShape == other.convexFallbackShape &&
           skeletalMeshCollision == other.skeletalMeshCollision &&
           groundCollision == other.groundCollision &&
           gatherScope == other.gatherScope &&
           gatherFamilyMembers == other.gatherFamilyMembers &&
           providerDisabled == other.providerDisabled;
}

namespace SimpleWorldCollision {

bool isGatherInputValid(const Vec3& center, float radius) {
    return isFiniteVec(center) && isFinite(radius) && radius > kKindaSmallNumber;
}

bool shouldUseGatherOrder(int32_t numOverlaps, int32_t maxGatheredComponents) {
    return maxGatheredComponents > 0 && numOverlaps > maxGatheredComponents;
}

void sortGatherOrderByDistance(std::span<const float> distanceSquared, std::vector<int32_t>& outOrder) {
    outOrder.resize(distanceSquared.size());
    std::iota(outOrder.begin(), outOrder.end(), 0);
    std::stable_sort(outOrder.begin(), outOrder.end(), [&](int32_t a, int32_t b) {
        return distanceSquared[static_cast<std::size_t>(a)] < distanceSquared[static_cast<std::size_t>(b)];
    });
}

bool buildSimpleWorldGroundBox(const Vec3& impactPoint, const Vec3& impactNormal, float radius,
                               BoxLimit& outBox) {
    if (isFiniteVec(impactPoint) == false || isFiniteVec(impactNormal) == false || !isFinite(radius)) {
        return false;
    }
    const Vec3 normal = impactNormal.safeNormalized(Vec3::axisZ());
    const float clampedRadius = radius > 0.0f ? radius : 0.0f;
    BoxLimit box;
    box.location = impactPoint - normal * static_cast<double>(kGroundBoxHalfThickness);
    box.rotation = Quat::findBetweenNormals(Vec3::axisZ(), normal);
    box.extent = {clampedRadius, clampedRadius, kGroundBoxHalfThickness};
    box.enabled = true;
    box.sourceType = CollisionSourceType::SimpleWorld;
    box.updateRuntimeCache();
    outBox = box;
    return true;
}

BoxLimit makeSimpleWorldGroundBoxLocal(const BoxLimit& worldBox, const Transform& componentTM) {
    BoxLimit result = worldBox;
    const Quat inverseComponentRotation = componentTM.rotation.inverse();
    result.location = componentTM.inverseTransformPosition(worldBox.location);
    result.rotation = (inverseComponentRotation * worldBox.rotation).normalized();
    result.updateRuntimeCache();
    return result;
}

BoxLimit transformSimpleWorldGroundBox(const BoxLimit& localBox, const Transform& componentTM) {
    BoxLimit result = localBox;
    result.location = componentTM.transformPosition(localBox.location);
    result.rotation = (componentTM.rotation * localBox.rotation).normalized();
    result.updateRuntimeCache();
    return result;
}

void appendBoundsLocalLimits(const BoxSphereBounds& bounds, const Transform& componentTM,
                             SimpleWorldConvexFallbackShape boundsShape, SharedCollisionData& outLocalLimits) {
    if (boundsShape == SimpleWorldConvexFallbackShape::None) {
        return;
    }
    const Vec3 localCenter = componentTM.inverseTransformPosition(bounds.origin);
    if (boundsShape == SimpleWorldConvexFallbackShape::ConvexHull ||
        boundsShape == SimpleWorldConvexFallbackShape::BoundingBox) {
        BoxLimit limit;
        limit.enabled = true;
        limit.sourceType = CollisionSourceType::SimpleWorld;
        limit.location = localCenter;
        limit.rotation = componentTM.rotation.inverse();
        limit.extent = {bounds.boxExtent, bounds.boxExtent, bounds.boxExtent};
        limit.updateRuntimeCache();
        outLocalLimits.boxLimits.push_back(limit);
    } else if (boundsShape == SimpleWorldConvexFallbackShape::BoundingSphere) {
        SphericalLimit limit;
        limit.enabled = true;
        limit.sourceType = CollisionSourceType::SimpleWorld;
        limit.location = localCenter;
        limit.rotation = Quat::identity();
        limit.radius = static_cast<float>(bounds.sphereRadius);
        limit.limitType = SphericalLimitType::Outer;
        outLocalLimits.sphericalLimits.push_back(limit);
    }
}

void appendLocalLimitsTransformed(const SharedCollisionData& localLimits, const Transform& componentTM,
                                  SharedCollisionData& outWorldLimits, float radiusScale) {
    const double scale = static_cast<double>(radiusScale);
    appendTransformed(localLimits.sphericalLimits, componentTM, outWorldLimits.sphericalLimits, scale);
    appendTransformed(localLimits.capsuleLimits, componentTM, outWorldLimits.capsuleLimits, scale);
    appendTransformed(localLimits.taperedCapsuleLimits, componentTM, outWorldLimits.taperedCapsuleLimits, scale);
    appendTransformed(localLimits.boxLimits, componentTM, outWorldLimits.boxLimits, 1.0);
    appendTransformed(localLimits.convexLimits, componentTM, outWorldLimits.convexLimits, 1.0);
    appendTransformed(localLimits.planarLimits, componentTM, outWorldLimits.planarLimits, 1.0);
}

void appendFadedLocalLimits(const SharedCollisionData& localLimits, float fadeAlpha,
                            const Transform& componentTM, SharedCollisionData& outWorldLimits,
                            float boxEnableThreshold) {
    const double alpha = clamp(static_cast<double>(fadeAlpha), 0.0, 1.0);
    appendTransformed(localLimits.sphericalLimits, componentTM, outWorldLimits.sphericalLimits, alpha);
    appendTransformed(localLimits.capsuleLimits, componentTM, outWorldLimits.capsuleLimits, alpha);
    appendTransformed(localLimits.taperedCapsuleLimits, componentTM, outWorldLimits.taperedCapsuleLimits, alpha);
    if (fadeAlpha >= boxEnableThreshold) {
        appendTransformed(localLimits.boxLimits, componentTM, outWorldLimits.boxLimits, 1.0);
        appendTransformed(localLimits.convexLimits, componentTM, outWorldLimits.convexLimits, 1.0);
    }
    appendTransformed(localLimits.planarLimits, componentTM, outWorldLimits.planarLimits, 1.0);
}

bool computeSimpleWorldGatherBounds(std::span<const BoxSphereBounds> memberBounds,
                                    BoxSphereBounds& outBounds) {
    if (memberBounds.empty()) {
        return false;
    }
    Vec3 minPoint{};
    Vec3 maxPoint{};
    bool first = true;
    for (const BoxSphereBounds& bounds : memberBounds) {
        const Vec3 bmin = bounds.origin - Vec3{bounds.boxExtent, bounds.boxExtent, bounds.boxExtent};
        const Vec3 bmax = bounds.origin + Vec3{bounds.boxExtent, bounds.boxExtent, bounds.boxExtent};
        if (first) {
            minPoint = bmin;
            maxPoint = bmax;
            first = false;
        } else {
            minPoint.x = std::min(minPoint.x, bmin.x);
            minPoint.y = std::min(minPoint.y, bmin.y);
            minPoint.z = std::min(minPoint.z, bmin.z);
            maxPoint.x = std::max(maxPoint.x, bmax.x);
            maxPoint.y = std::max(maxPoint.y, bmax.y);
            maxPoint.z = std::max(maxPoint.z, bmax.z);
        }
    }
    const Vec3 center = (minPoint + maxPoint) * 0.5;
    const Vec3 extent = (maxPoint - minPoint) * 0.5;
    double sphereRadius = 0.0;
    for (const BoxSphereBounds& bounds : memberBounds) {
        sphereRadius = std::max(sphereRadius, (bounds.origin - center).length() + bounds.sphereRadius);
    }
    outBounds.origin = center;
    outBounds.boxExtent = std::max(extent.x, std::max(extent.y, extent.z));
    outBounds.sphereRadius = sphereRadius;
    return true;
}

SimpleWorldCollisionDesc buildSimpleWorldCollisionDesc(const SimpleWorldCollisionSettings& settings) {
    SimpleWorldCollisionDesc desc;
    desc.gatherIntervalSec = settings.gatherInterval;
    desc.gatherRadiusOverride = settings.overrideGatherRadius ? settings.gatherRadius : 0.0f;
    desc.collisionChannel = settings.overrideCollisionChannel ? settings.collisionChannel : -1;
    desc.objectTypes = settings.objectTypes;
    desc.convexFallbackShape = settings.convexFallbackShape;
    desc.skeletalMeshCollision = settings.skeletalMeshCollision;
    desc.groundCollision = settings.groundCollision;
    desc.gatherScope = settings.gatherScope;
    desc.gatherFamilyMembers = settings.gatherFamilyMembers;
    desc.providerDisabled = !settings.enabled;
    return desc;
}

} // namespace SimpleWorldCollision

} // namespace KawaiiPhysics
