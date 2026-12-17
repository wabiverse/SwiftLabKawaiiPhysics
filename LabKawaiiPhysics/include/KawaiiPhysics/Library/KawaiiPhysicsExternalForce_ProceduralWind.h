#pragma once

#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Integration/SharedCollision.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h>

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

namespace KawaiiPhysics {

struct ProceduralWindGustRequest {
    float strength = 0.0f;
    float riseTime = 0.0f;
    float decayTime = 0.0f;
    float holdTime = 0.0f;
    bool realTimeEnvelope = false;
};

struct ProceduralWindActiveGust {
    float startTime = 0.0f;
    float strength = 0.0f;
    float riseTime = 0.0f;
    float decayTime = 0.0f;
    float holdTime = 0.0f;
    bool isActive = false;
    bool realTimeEnvelope = false;
    bool isStopping = false;
};

struct ProceduralWindGusts {
    static constexpr int32_t kMaxGusts = 8;
    std::array<ProceduralWindActiveGust, kMaxGusts> items{};
    int32_t num = 0;
};

struct ProceduralWindPendingGustRequest {
    ProceduralWindGustRequest gust;
    float blendOutTime = 0.0f;
    bool stop = false;
};

struct ProceduralWindPendingGusts {
    static constexpr int32_t kMaxRequests = 16;
    std::array<ProceduralWindPendingGustRequest, kMaxRequests> items{};
    int32_t num = 0;
};

struct ProceduralWindSample {
    float constant = 0.0f;
    float sway = 0.0f;
    float ripple = 0.0f;
    float strengthCycle = 1.0f;
    float random = 0.0f;
    float gust = 0.0f;
    float total = 0.0f;
};

enum class ProceduralWindParameterMode : uint8_t {
    Simple,
    Advanced,
};

// Portable replacement for the wind source selector. Shared/Auto values are
// retained for configuration parity; the portable build currently evaluates
// local wind synthesis when no shared publisher protocol is attached.
enum class ProceduralWindSource : uint8_t {
    Local,
    Shared,
    Auto,
};

// Runtime-update parameters; only fields whose bOverride flag is true apply.
struct ProceduralWindDynamicParams {
    bool overrideIsEnabled = false;
    bool isEnabled = true;

    bool overrideWindDirection = false;
    Vec3 windDirection = Vec3::axisX();

    bool overrideConstantForce = false;
    float constantForce = 0.0f;

    bool overrideSwayForce = false;
    float swayForce = 0.0f;
    bool overrideSwayPeriod = false;
    float swayPeriod = 1.0f;
    bool overrideSwayPhaseOffset = false;
    float swayPhaseOffset = 0.0f;

    bool overrideRippleForce = false;
    float rippleForce = 0.0f;
    bool overrideRipplePeriod = false;
    float ripplePeriod = 1.0f;
    bool overrideRipplePhaseOffset = false;
    float ripplePhaseOffset = 0.0f;
    bool overrideRippleTipPhaseDelay = false;
    float rippleTipPhaseDelay = 180.0f;

    bool overrideStrengthCycleRange = false;
    IntervalF strengthCycleRange{1.0f, 1.0f};
    bool overrideStrengthCyclePeriod = false;
    float strengthCyclePeriod = 10.0f;
    bool overrideStrengthCyclePhaseOffset = false;
    float strengthCyclePhaseOffset = 0.0f;

    bool overrideRandomForce = false;
    float randomForce = 0.0f;
    bool overrideRandomForcePeriod = false;
    float randomForcePeriod = 0.5f;

    bool overrideWindDirectionNoiseAngle = false;
    float windDirectionNoiseAngle = 0.0f;
    bool overrideWindDirectionNoisePeriod = false;
    float windDirectionNoisePeriod = 1.0f;

    bool overrideTimeScale = false;
    float timeScale = 1.0f;
};

void mergeProceduralWindDynamicParams(ProceduralWindDynamicParams& target,
                                      const ProceduralWindDynamicParams& source);

struct ProceduralWindRuntimeState {
    mutable std::mutex mutex;
    std::optional<ProceduralWindDynamicParams> pendingParams;
    ProceduralWindPendingGusts pendingGusts;

    float time = 0.0f;
    float unscaledTime = 0.0f;
    uint32_t clockGeneration = 0;
    ProceduralWindGusts gusts;

    float cachedSinesWithoutRipple = 0.0f;
    float cachedStrengthCycle = 1.0f;
    float cachedRandom = 0.0f;
    float cachedGust = 0.0f;
    float cachedRipplePeriod = 0.01f;
    Vec3 cachedWindVector{};
    Vec3 cachedWindVectorInComponentSpace{};
    Vec3 windVectorInSimSpaceAtPreApply{};
    uint32_t windVectorPreApplySerial = 0;
};

// Parametric synthesized wind. Total = (Constant + Sway + Ripple) * StrengthCycle
// + Random + Gust. Independent of host wind sources.
class ExternalForceProceduralWind : public ExternalForce {
public:
    ExternalForceProceduralWind();
    ExternalForceProceduralWind(const ExternalForceProceduralWind& other);
    ExternalForceProceduralWind& operator=(const ExternalForceProceduralWind& other);

    ProceduralWindSource windSource = ProceduralWindSource::Local;
    SharedGroupKey sharedWindGroup{};
    ProceduralWindParameterMode parameterMode = ProceduralWindParameterMode::Simple;
    Vec3 windDirection = Vec3::axisX();
    float windDirectionNoiseAngle = 0.0f;
    float windDirectionNoisePeriod = 1.0f;
    float timeScale = 1.0f;
    std::shared_ptr<const Curve1D> forceRateByBoneLengthRate;

    float constantForce = 0.0f;
    float swayForce = 0.0f;
    float swayPeriod = 1.0f;
    float swayPhaseOffset = 0.0f;
    float rippleForce = 0.0f;
    float ripplePeriod = 1.0f;
    float ripplePhaseOffset = 0.0f;
    float rippleTipPhaseDelay = 180.0f;
    IntervalF strengthCycleRange{1.0f, 1.0f};
    float strengthCyclePeriod = 10.0f;
    float strengthCyclePhaseOffset = 0.0f;
    float randomForce = 0.0f;
    float randomForcePeriod = 0.5f;
    int32_t seed = 0;

    std::shared_ptr<ProceduralWindRuntimeState> runtimeState;

    std::unique_ptr<ExternalForce> clone() const override;
    void initialize(const SkeletonView& skeleton, Services& services) override;
    void preApply(ExternalForceContext& context) override;
    void apply(ModifyBone& bone, ExternalForceContext& context, const Transform& boneTM) override;

    void resetRuntimeState();
    std::shared_ptr<ProceduralWindRuntimeState> ensureRuntimeState();

    void applyDynamicParams(const ProceduralWindDynamicParams& params);
    void requestDynamicParams(const ProceduralWindDynamicParams& params);
    ProceduralWindDynamicParams buildDynamicParamsSnapshot() const;
    void advanceWindTime(float deltaTime);

    void requestGust(float strength, float riseTime, float decayTime, float holdTime = 0.0f,
                     bool realTimeEnvelope = false);
    void requestLocalGust(float strength, float riseTime, float decayTime, float holdTime = 0.0f,
                          bool realTimeEnvelope = false);
    void requestGustStop(float blendOutTime);
    void consumePendingRequests();
    void removeExpiredGusts();

    ProceduralWindSample computeWindSample(float inTime, float inLengthRate = 0.0f) const;
    static uint32_t computeStableHash(int32_t inSeed, int32_t gridIndex, int32_t channel);
    static float sampleNoiseAt(int32_t gridIndex, int32_t inSeed, int32_t channel);
    static float sampleSmoothNoise(float u, int32_t inSeed, int32_t channel = 0);
};

} // namespace KawaiiPhysics
