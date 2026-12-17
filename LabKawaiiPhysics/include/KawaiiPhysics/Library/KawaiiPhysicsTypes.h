#pragma once

#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Library/CoreTypes.h>

#include <cstdint>
#include <vector>

namespace KawaiiPhysics {

enum class SimulationSpace : uint8_t {
    ComponentSpace,
    WorldSpace,
    BaseBoneSpace,
};

enum class PlanarConstraint : uint8_t {
    None,
    X,
    Y,
    Z,
};

// Handle used to stop a transient effect (force, gust, settings multiplier).
// id == 0 means unset. Stays valid after target loss; stop requests then no-op.
struct TransientHandle {
    int64_t id = 0;

    bool isSet() const { return id != 0; }
};

// Multipliers applied to per-frame effective physics settings. Every value
// defaults to 1.0 (no change); base settings are not rewritten.
struct SettingsMultiplier {
    float damping = 1.0f;
    float stiffness = 1.0f;
    float worldDampingLocation = 1.0f;
    float worldDampingRotation = 1.0f;
    float radius = 1.0f;
    float limitAngle = 1.0f;
};

struct WindGustEnvelope {
    float riseTime = 0.0f;
    float holdTime = 0.0f;
    float decayTime = 0.0f;
};

// Resolve a trapezoid gust envelope from total real duration. Hold is
// max(0, duration - rise - decay). If rise + decay > duration, both are scaled
// proportionally so the sum equals duration. duration <= 0 yields all zeros.
WindGustEnvelope resolveWindGustEnvelope(float duration, float riseTime, float decayTime);

// Evaluate linear rise -> hold -> linear decay envelope in 0..1. Elapsed time
// beyond the total duration returns 0.
float evaluateEnvelopeAlpha01(float riseTime, float holdTime, float decayTime, float elapsedTime);

enum class BoneForwardAxis : uint8_t {
    XPositive,
    XNegative,
    YPositive,
    YNegative,
    ZPositive,
    ZNegative,
};

struct RootBoneSetting {
    BoneReference rootBone;
    std::vector<BoneReference> overrideExcludeBones;
    bool useOverrideExcludeBones = false;
};

struct AxisAngleRange {
    float min = -30.0f;
    float max = 30.0f;
};

struct PerAxisLimitAngle {
    AxisAngleRange x;
    AxisAngleRange y;
    AxisAngleRange z;
};

enum class LimitAngleMode : uint8_t {
    Cone,
    PerAxis,
};

enum class WindSampleMode : uint8_t {
    NodeCenter,
    PerBone,
};

struct PhysicsSettings {
    float damping = 0.1f;
    float stiffness = 0.05f;
    float worldDampingLocation = 0.8f;
    float worldDampingRotation = 0.8f;
    float radius = 3.0f;
    LimitAngleMode limitAngleMode = LimitAngleMode::Cone;
    float limitAngle = 0.0f;
    PerAxisLimitAngle perAxisLimitAngle;
};

// Simulated bone state. All transforms are component/simulation-space values
// per the node's SimulationSpace; pose fields hold the pre-physics target.
struct ModifyBone {
    BoneReference boneRef;
    int32_t index = -1;
    int32_t parentIndex = -1;
    std::vector<int32_t> childIndices;
    PhysicsSettings physicsSettings;

    Vec3 location{};
    Vec3 prevLocation{};
    Quat prevRotation{};
    Vec3 poseLocation{};
    Quat poseRotation{};

    // Fixed-substep pose interpolation (transient, not serialized).
    Vec3 prevPoseLocation{};
    Quat prevPoseRotation{};
    Vec3 currentPoseLocation{};
    Quat currentPoseRotation{};

    // Fixed-substep output interpolation (transient, not serialized).
    Vec3 prevStepPoseOffset{};
    Vec3 lastStepPoseOffset{};
    Vec3 outputLocation{};

    Vec3 poseScale = Vec3::one();
    float boneLength = 0.0f;
    float lengthFromRoot = 0.0f;
    float lengthRateFromRoot = 0.0f;

    bool dummy = false;
    bool interBoneDummy = false;
    int32_t interBoneRealChildIndex = -1;
    int32_t interBoneRealParentIndex = -1;
    float interBoneAlpha = 0.0f;
    bool bridgeDummy = false;
    bool skipSimulate = false;

    bool hasParent() const { return parentIndex >= 0; }
};

} // namespace KawaiiPhysics
