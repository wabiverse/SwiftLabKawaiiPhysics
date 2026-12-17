#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionTypes.h>

#include <cstdint>
#include <span>
#include <vector>

namespace KawaiiPhysics {

enum class SimpleWorldConvexFallbackShape : uint8_t {
    ConvexHull,
    BoundingBox,
    BoundingSphere,
    None,
};

enum class SimpleWorldSkeletalMeshCollision : uint8_t {
    None,
    BoundingBox,
    PhysicsAsset,
};

enum class SimpleWorldGatherScope : uint8_t {
    SkeletalMeshComponent = 0,
    ActorFamily = 1,
};

// Portable replacement for FKawaiiPhysicsSimpleWorldCollisionDesc.
// Collision channel constants: -1 means host default (upstream ECC_MAX);
// object type values are opaque host-neutral integers.
struct SimpleWorldCollisionDesc {
    float gatherIntervalSec = 0.2f;
    float gatherRadiusOverride = 0.0f;
    bool gatherRadiusAllOverridden = false;
    int32_t collisionChannel = -1;
    std::vector<int32_t> objectTypes;
    SimpleWorldConvexFallbackShape convexFallbackShape = SimpleWorldConvexFallbackShape::ConvexHull;
    SimpleWorldSkeletalMeshCollision skeletalMeshCollision = SimpleWorldSkeletalMeshCollision::None;
    bool groundCollision = true;
    SimpleWorldGatherScope gatherScope = SimpleWorldGatherScope::SkeletalMeshComponent;
    bool gatherFamilyMembers = false;
    bool providerDisabled = false;

    static SimpleWorldCollisionDesc merge(const std::vector<SimpleWorldCollisionDesc>& descs);
    static bool doesChangeRequireRegather(const SimpleWorldCollisionDesc& oldDesc,
                                          const SimpleWorldCollisionDesc& newDesc);
    bool operator==(const SimpleWorldCollisionDesc& other) const;
};

struct SimpleWorldCollisionSettings {
    bool enabled = true;
    SimpleWorldGatherScope gatherScope = SimpleWorldGatherScope::ActorFamily;
    float gatherInterval = 0.2f;
    std::vector<int32_t> objectTypes;
    SimpleWorldConvexFallbackShape convexFallbackShape = SimpleWorldConvexFallbackShape::ConvexHull;
    bool overrideGatherRadius = false;
    float gatherRadius = 200.0f;
    bool groundCollision = true;
    SimpleWorldSkeletalMeshCollision skeletalMeshCollision = SimpleWorldSkeletalMeshCollision::None;
    bool overrideCollisionChannel = false;
    int32_t collisionChannel = 0;
    bool gatherFamilyMembers = false;
};

namespace SimpleWorldCollision {

inline constexpr float kGroundBoxHalfThickness = 10.0f;
inline constexpr int32_t kObjectTypeWorldStatic = 0;
inline constexpr int32_t kObjectTypeWorldDynamic = 1;

bool isGatherInputValid(const Vec3& center, float radius);
bool shouldUseGatherOrder(int32_t numOverlaps, int32_t maxGatheredComponents);
void sortGatherOrderByDistance(std::span<const float> distanceSquared, std::vector<int32_t>& outOrder);

bool buildSimpleWorldGroundBox(const Vec3& impactPoint, const Vec3& impactNormal, float radius,
                               BoxLimit& outBox);
BoxLimit makeSimpleWorldGroundBoxLocal(const BoxLimit& worldBox, const Transform& componentTM);
BoxLimit transformSimpleWorldGroundBox(const BoxLimit& localBox, const Transform& componentTM);

void appendBoundsLocalLimits(const BoxSphereBounds& bounds, const Transform& componentTM,
                             SimpleWorldConvexFallbackShape boundsShape, SharedCollisionData& outLocalLimits);
void appendLocalLimitsTransformed(const SharedCollisionData& localLimits, const Transform& componentTM,
                                  SharedCollisionData& outWorldLimits, float radiusScale = 1.0f);
void appendFadedLocalLimits(const SharedCollisionData& localLimits, float fadeAlpha,
                            const Transform& componentTM, SharedCollisionData& outWorldLimits,
                            float boxEnableThreshold = 0.5f);
bool computeSimpleWorldGatherBounds(std::span<const BoxSphereBounds> memberBounds,
                                    BoxSphereBounds& outBounds);
SimpleWorldCollisionDesc buildSimpleWorldCollisionDesc(const SimpleWorldCollisionSettings& settings);

} // namespace SimpleWorldCollision

} // namespace KawaiiPhysics
