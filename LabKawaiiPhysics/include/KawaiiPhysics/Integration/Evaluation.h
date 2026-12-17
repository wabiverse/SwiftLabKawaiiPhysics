#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <cstdint>

namespace KawaiiPhysics {

class SkeletonView;
class PoseBuffer;
class Logger;
class RandomSource;
class CollisionWorld;
class GroundProvider;
class WindProvider;
class SharedCollisionService;
class DebugRenderer;
class GravityProvider;

struct FrameTime {
    double deltaTime = 0.0;      // host frame delta (seconds)
    double timeSeconds = 0.0;    // optional host clock for shared wind/gust timelines
    uint64_t frameIndex = 0;     // host frame counter (replaces GFrameCounter)
};

struct ComponentMotion {
    Transform componentToWorld;
    Vec3 moveTranslation{0.0, 0.0, 0.0}; // component movement since prior evaluation
    Quat moveRotation{};
    bool isTeleport = false;
};

// Portable subset/replacement for upstream UKawaiiPhysicsDeveloperSettings.
// World gravity is supplied as direction * magnitude by the host.
struct SimulationSettings {
    bool useFixedSubstepping = true;
    int maxSubsteps = 4;
    float simpleWorldCollisionAutoGatherRadiusScale = 1.5f;
    float simpleWorldCollisionFadeInTime = 0.2f;
    float simpleWorldCollisionDistanceThrottleStart = 3000.f;
    float simpleWorldCollisionDistanceThrottleStop = 10000.f;
    int simpleWorldCollisionMaxGatheredComponents = 64;
    int simpleWorldCollisionMaxPhysicsAssetBodies = 32;
    int simpleWorldCollisionMaxConvexPlanes = 64;
    bool simpleWorldCollisionRegatherOnScaleChange = false;
    int interBoneDummyWarningThreshold = 100;
    int bridgeDummyWarningThreshold = 200;
    Vec3 worldGravity{0.0, 0.0, -980.0};
};

// Non-owning collection of host services supplied for each call/frame.
struct Services {
    const SimulationSettings* settings = nullptr;
    Logger* logger = nullptr;
    RandomSource* random = nullptr;
    CollisionWorld* collisionWorld = nullptr;
    GroundProvider* groundProvider = nullptr;
    WindProvider* windProvider = nullptr;
    SharedCollisionService* sharedCollision = nullptr;
    DebugRenderer* debugRenderer = nullptr;
    GravityProvider* gravityProvider = nullptr;
};

struct EvaluationContext {
    const SkeletonView* skeleton = nullptr;
    PoseBuffer* pose = nullptr;
    FrameTime time;
    ComponentMotion motion;
    Services* services = nullptr;
    bool isWarmUp = false;
};

struct PreUpdateContext {
    const SkeletonView* skeleton = nullptr;
    FrameTime time;
    ComponentMotion motion;
    Services* services = nullptr;
};

// Optional host gravity source replacing character/custom gravity reads.
// direction should be a normalized world-space direction; magnitude is the
// gravity acceleration magnitude (e.g. 980 cm/s^2).
struct GravitySample {
    Vec3 direction{0.0, 0.0, -1.0};
    double magnitude = 980.0;
};

class GravityProvider {
public:
    virtual ~GravityProvider() = default;
    virtual GravitySample sampleGravity() const = 0;
};

} // namespace KawaiiPhysics
