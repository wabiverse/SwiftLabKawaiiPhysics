#include "KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.h"

#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"
#include "KawaiiPhysics/Library/KawaiiPhysicsTypes.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace KawaiiPhysics {
namespace {

constexpr double kTwoPiD = 6.28318530717958647692;
constexpr float kMinPeriod = 0.01f;

float computeSafePeriod(float period) {
    return isFinite(period) ? (period > kMinPeriod ? period : kMinPeriod) : kMinPeriod;
}

float computeRipple(float rippleForce, float time, float period, float lengthRate,
                    float tipPhaseDelay, float phaseOffset) {
    const double angle = kTwoPiD * static_cast<double>(time) / static_cast<double>(period) -
                         degreesToRadians(static_cast<double>(lengthRate) * static_cast<double>(tipPhaseDelay)) +
                         degreesToRadians(static_cast<double>(phaseOffset));
    return static_cast<float>(static_cast<double>(rippleForce) * std::sin(angle));
}

float computeBoneTotal(const ProceduralWindRuntimeState& state, float ripple) {
    const float total = (state.cachedSinesWithoutRipple + ripple) * state.cachedStrengthCycle +
                        state.cachedRandom + state.cachedGust;
    if (isFinite(total)) {
        return total;
    }
    const float withoutRipple = state.cachedSinesWithoutRipple * state.cachedStrengthCycle +
                                state.cachedRandom + state.cachedGust;
    return isFinite(withoutRipple) ? withoutRipple : 0.0f;
}

Vec3 safeDirectionOrForward(const Vec3& inVector) {
    const Vec3 normalized = inVector.safeNormalized(Vec3::zero());
    return normalized.isNearlyZero() ? Vec3::axisX() : normalized;
}

bool containsNonFinite(const Vec3& value) {
    return !isFinite(value.x) || !isFinite(value.y) || !isFinite(value.z);
}

float evaluateActiveGust(const ProceduralWindActiveGust& activeGust, float inTime) {
    if (!activeGust.isActive) {
        return 0.0f;
    }
    const float elapsedTime = inTime - activeGust.startTime;
    if (elapsedTime < 0.0f) {
        return 0.0f;
    }
    const float riseTime = activeGust.riseTime > 0.0f ? activeGust.riseTime : 0.0f;
    const float holdTime = activeGust.holdTime > 0.0f ? activeGust.holdTime : 0.0f;
    const float decayTime = activeGust.decayTime > 0.0f ? activeGust.decayTime : 0.0f;
    if (riseTime > kKindaSmallNumber && elapsedTime < riseTime) {
        return activeGust.strength * (elapsedTime / riseTime);
    }
    if (elapsedTime < riseTime + holdTime) {
        return activeGust.strength;
    }
    if (decayTime <= kKindaSmallNumber) {
        return 0.0f;
    }
    const float decayElapsedTime = elapsedTime - riseTime - holdTime;
    if (decayElapsedTime < decayTime) {
        return activeGust.strength * (1.0f - decayElapsedTime / decayTime);
    }
    return 0.0f;
}

void makeRoomForGustRequest(ProceduralWindPendingGusts& pending) {
    if (pending.num < ProceduralWindPendingGusts::kMaxRequests) {
        return;
    }
    int32_t oldestStart = -1;
    for (int32_t index = 0; index < pending.num; ++index) {
        if (!pending.items[static_cast<std::size_t>(index)].stop) {
            oldestStart = index;
            break;
        }
    }
    if (oldestStart == -1) {
        const float first = pending.items[0].blendOutTime;
        const float second = pending.items[1].blendOutTime;
        pending.items[1].blendOutTime = !isFinite(first) || !isFinite(second)
                                            ? 0.0f
                                            : (first < second ? first : second);
        oldestStart = 0;
    }
    for (int32_t index = oldestStart; index + 1 < pending.num; ++index) {
        pending.items[static_cast<std::size_t>(index)] = pending.items[static_cast<std::size_t>(index + 1)];
    }
    --pending.num;
}

void findBestAxisVectors(const Vec3& normal, Vec3& outAxisX, Vec3& outAxisY) {
    const Vec3 reference = std::fabs(normal.z) < 0.999 ? Vec3::axisZ() : Vec3::axisX();
    outAxisX = reference.cross(normal).safeNormalized(Vec3::axisX());
    outAxisY = normal.cross(outAxisX).safeNormalized(Vec3::axisY());
}

Vec3 applyConeNoiseToDirection(const Vec3& inDirection, float noiseX, float noiseY,
                               float coneHalfAngleDegrees) {
    const float coneHalfAngleRadians = degreesToRadians(coneHalfAngleDegrees > 0.0f ? coneHalfAngleDegrees : 0.0f);
    if (coneHalfAngleRadians <= kKindaSmallNumber) {
        return safeDirectionOrForward(inDirection);
    }

    double unitX = static_cast<double>(noiseX);
    double unitY = static_cast<double>(noiseY);
    const double diskLength = std::sqrt(unitX * unitX + unitY * unitY);
    if (diskLength <= static_cast<double>(kKindaSmallNumber)) {
        return safeDirectionOrForward(inDirection);
    }
    if (diskLength > 1.0) {
        unitX /= diskLength;
        unitY /= diskLength;
    }

    const Vec3 baseDirection = safeDirectionOrForward(inDirection);
    Vec3 axisX{};
    Vec3 axisY{};
    findBestAxisVectors(baseDirection, axisX, axisY);

    const Vec3 offsetDirection = (axisX * unitX + axisY * unitY).safeNormalized(Vec3::axisX());
    const double noiseAngle = static_cast<double>(coneHalfAngleRadians) *
                              std::min(diskLength, 1.0);
    const Vec3 result = baseDirection * std::cos(noiseAngle) + offsetDirection * std::sin(noiseAngle);
    return result.safeNormalized(safeDirectionOrForward(inDirection));
}

void initializeRuntimeStateContents(ProceduralWindRuntimeState& state) {
    state.pendingParams.reset();
    state.pendingGusts.num = 0;
    state.time = 0.0f;
    state.unscaledTime = 0.0f;
    state.clockGeneration = 0;
    state.gusts.num = 0;
    state.cachedSinesWithoutRipple = 0.0f;
    state.cachedStrengthCycle = 1.0f;
    state.cachedRandom = 0.0f;
    state.cachedGust = 0.0f;
    state.cachedRipplePeriod = kMinPeriod;
    state.cachedWindVector = Vec3::zero();
    state.cachedWindVectorInComponentSpace = Vec3::zero();
    state.windVectorInSimSpaceAtPreApply = Vec3::zero();
    state.windVectorPreApplySerial = 0;
}

void applyDynamicParamsUnlocked(ExternalForceProceduralWind& wind,
                                const ProceduralWindDynamicParams& params) {
    if (params.overrideIsEnabled) {
        wind.enabled = params.isEnabled;
    }
    if (params.overrideWindDirection) {
        wind.windDirection = params.windDirection;
    }
    if (params.overrideConstantForce) {
        wind.constantForce = params.constantForce > 0.0f ? params.constantForce : 0.0f;
    }
    if (params.overrideSwayForce) {
        wind.swayForce = params.swayForce > 0.0f ? params.swayForce : 0.0f;
    }
    if (params.overrideSwayPeriod) {
        wind.swayPeriod = params.swayPeriod > 0.01f ? params.swayPeriod : 0.01f;
    }
    if (params.overrideSwayPhaseOffset) {
        wind.swayPhaseOffset = params.swayPhaseOffset;
    }
    if (params.overrideRippleForce) {
        wind.rippleForce = params.rippleForce > 0.0f ? params.rippleForce : 0.0f;
    }
    if (params.overrideRipplePeriod) {
        wind.ripplePeriod = params.ripplePeriod > 0.01f ? params.ripplePeriod : 0.01f;
    }
    if (params.overrideRipplePhaseOffset) {
        wind.ripplePhaseOffset = params.ripplePhaseOffset;
    }
    if (params.overrideRippleTipPhaseDelay) {
        wind.rippleTipPhaseDelay = params.rippleTipPhaseDelay;
    }
    if (params.overrideStrengthCycleRange) {
        wind.strengthCycleRange.min = params.strengthCycleRange.min > 0.0f ? params.strengthCycleRange.min : 0.0f;
        wind.strengthCycleRange.max = params.strengthCycleRange.max > 0.0f ? params.strengthCycleRange.max : 0.0f;
    }
    if (params.overrideStrengthCyclePeriod) {
        wind.strengthCyclePeriod = params.strengthCyclePeriod > 0.01f ? params.strengthCyclePeriod : 0.01f;
    }
    if (params.overrideStrengthCyclePhaseOffset) {
        wind.strengthCyclePhaseOffset = params.strengthCyclePhaseOffset;
    }
    if (params.overrideRandomForce) {
        wind.randomForce = params.randomForce > 0.0f ? params.randomForce : 0.0f;
    }
    if (params.overrideRandomForcePeriod) {
        wind.randomForcePeriod = params.randomForcePeriod > 0.01f ? params.randomForcePeriod : 0.01f;
    }
    if (params.overrideWindDirectionNoiseAngle) {
        wind.windDirectionNoiseAngle = params.windDirectionNoiseAngle > 0.0f ? params.windDirectionNoiseAngle : 0.0f;
    }
    if (params.overrideWindDirectionNoisePeriod) {
        wind.windDirectionNoisePeriod = params.windDirectionNoisePeriod > 0.01f ? params.windDirectionNoisePeriod : 0.01f;
    }
    if (params.overrideTimeScale) {
        wind.timeScale = params.timeScale > 0.0f ? params.timeScale : 0.0f;
    }
}

struct BaseForceCopy {
    static void copy(const ExternalForce& source, ExternalForce& target) {
        target.enabled = source.enabled;
        target.drawDebug = source.drawDebug;
        target.applyBoneFilter = source.applyBoneFilter;
        target.ignoreBoneFilter = source.ignoreBoneFilter;
        target.forceSpace = source.forceSpace;
        target.randomForceScaleRange = source.randomForceScaleRange;
        target.ownerTag = source.ownerTag;
        target.isOneShot = source.isOneShot;
        target.force = source.force;
        target.forceInComponentSpace = source.forceInComponentSpace;
        target.forceInSimulationSpace = source.forceInSimulationSpace;
        target.forceInSimulationSpaceAtPreApply = source.forceInSimulationSpaceAtPreApply;
        target.forcePreApplySerial = source.forcePreApplySerial;
    }
};

} // namespace

void mergeProceduralWindDynamicParams(ProceduralWindDynamicParams& target,
                                      const ProceduralWindDynamicParams& source) {
    if (source.overrideIsEnabled) {
        target.overrideIsEnabled = true;
        target.isEnabled = source.isEnabled;
    }
    if (source.overrideWindDirection) {
        target.overrideWindDirection = true;
        target.windDirection = source.windDirection;
    }
    if (source.overrideConstantForce) {
        target.overrideConstantForce = true;
        target.constantForce = source.constantForce;
    }
    if (source.overrideSwayForce) {
        target.overrideSwayForce = true;
        target.swayForce = source.swayForce;
    }
    if (source.overrideSwayPeriod) {
        target.overrideSwayPeriod = true;
        target.swayPeriod = source.swayPeriod;
    }
    if (source.overrideSwayPhaseOffset) {
        target.overrideSwayPhaseOffset = true;
        target.swayPhaseOffset = source.swayPhaseOffset;
    }
    if (source.overrideRippleForce) {
        target.overrideRippleForce = true;
        target.rippleForce = source.rippleForce;
    }
    if (source.overrideRipplePeriod) {
        target.overrideRipplePeriod = true;
        target.ripplePeriod = source.ripplePeriod;
    }
    if (source.overrideRipplePhaseOffset) {
        target.overrideRipplePhaseOffset = true;
        target.ripplePhaseOffset = source.ripplePhaseOffset;
    }
    if (source.overrideRippleTipPhaseDelay) {
        target.overrideRippleTipPhaseDelay = true;
        target.rippleTipPhaseDelay = source.rippleTipPhaseDelay;
    }
    if (source.overrideStrengthCycleRange) {
        target.overrideStrengthCycleRange = true;
        target.strengthCycleRange = source.strengthCycleRange;
    }
    if (source.overrideStrengthCyclePeriod) {
        target.overrideStrengthCyclePeriod = true;
        target.strengthCyclePeriod = source.strengthCyclePeriod;
    }
    if (source.overrideStrengthCyclePhaseOffset) {
        target.overrideStrengthCyclePhaseOffset = true;
        target.strengthCyclePhaseOffset = source.strengthCyclePhaseOffset;
    }
    if (source.overrideRandomForce) {
        target.overrideRandomForce = true;
        target.randomForce = source.randomForce;
    }
    if (source.overrideRandomForcePeriod) {
        target.overrideRandomForcePeriod = true;
        target.randomForcePeriod = source.randomForcePeriod;
    }
    if (source.overrideWindDirectionNoiseAngle) {
        target.overrideWindDirectionNoiseAngle = true;
        target.windDirectionNoiseAngle = source.windDirectionNoiseAngle;
    }
    if (source.overrideWindDirectionNoisePeriod) {
        target.overrideWindDirectionNoisePeriod = true;
        target.windDirectionNoisePeriod = source.windDirectionNoisePeriod;
    }
    if (source.overrideTimeScale) {
        target.overrideTimeScale = true;
        target.timeScale = source.timeScale;
    }
}

ExternalForceProceduralWind::ExternalForceProceduralWind() {
    canSelectForceSpace = true;
    supportsRandomForceScaleRange = false;
    forceSpace = ExternalForceSpace::WorldSpace;
    runtimeState = std::make_shared<ProceduralWindRuntimeState>();
    initializeRuntimeStateContents(*runtimeState);
}

ExternalForceProceduralWind::ExternalForceProceduralWind(const ExternalForceProceduralWind& other)
    : ExternalForceProceduralWind() {
    *this = other;
}

ExternalForceProceduralWind& ExternalForceProceduralWind::operator=(const ExternalForceProceduralWind& other) {
    if (this == &other) {
        return *this;
    }
    BaseForceCopy::copy(other, *this);
    windSource = other.windSource;
    sharedWindGroup = other.sharedWindGroup;
    parameterMode = other.parameterMode;
    windDirection = other.windDirection;
    windDirectionNoiseAngle = other.windDirectionNoiseAngle;
    windDirectionNoisePeriod = other.windDirectionNoisePeriod;
    timeScale = other.timeScale;
    forceRateByBoneLengthRate = other.forceRateByBoneLengthRate;
    constantForce = other.constantForce;
    swayForce = other.swayForce;
    swayPeriod = other.swayPeriod;
    swayPhaseOffset = other.swayPhaseOffset;
    rippleForce = other.rippleForce;
    ripplePeriod = other.ripplePeriod;
    ripplePhaseOffset = other.ripplePhaseOffset;
    rippleTipPhaseDelay = other.rippleTipPhaseDelay;
    strengthCycleRange = other.strengthCycleRange;
    strengthCyclePeriod = other.strengthCyclePeriod;
    strengthCyclePhaseOffset = other.strengthCyclePhaseOffset;
    randomForce = other.randomForce;
    randomForcePeriod = other.randomForcePeriod;
    seed = other.seed;
    ensureRuntimeState();
    return *this;
}

std::unique_ptr<ExternalForce> ExternalForceProceduralWind::clone() const {
    return std::make_unique<ExternalForceProceduralWind>(*this);
}

std::shared_ptr<ProceduralWindRuntimeState> ExternalForceProceduralWind::ensureRuntimeState() {
    static std::mutex creationMutex;
    std::lock_guard<std::mutex> lock(creationMutex);
    if (!runtimeState) {
        runtimeState = std::make_shared<ProceduralWindRuntimeState>();
        initializeRuntimeStateContents(*runtimeState);
    }
    return runtimeState;
}

void ExternalForceProceduralWind::resetRuntimeState() {
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    initializeRuntimeStateContents(*state);
}

void ExternalForceProceduralWind::initialize(const SkeletonView& skeleton, Services& services) {
    ExternalForce::initialize(skeleton, services);
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    const std::optional<ProceduralWindDynamicParams> pendingParams = state->pendingParams;
    const ProceduralWindPendingGusts pendingGusts = state->pendingGusts;
    initializeRuntimeStateContents(*state);
    state->pendingParams = pendingParams;
    state->pendingGusts = pendingGusts;
}

void ExternalForceProceduralWind::applyDynamicParams(const ProceduralWindDynamicParams& params) {
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    applyDynamicParamsUnlocked(*this, params);
}

void ExternalForceProceduralWind::requestDynamicParams(const ProceduralWindDynamicParams& params) {
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    if (state->pendingParams.has_value()) {
        mergeProceduralWindDynamicParams(*state->pendingParams, params);
    } else {
        state->pendingParams = params;
    }
}

ProceduralWindDynamicParams ExternalForceProceduralWind::buildDynamicParamsSnapshot() const {
    ProceduralWindDynamicParams params;
    params.overrideIsEnabled = true;
    params.isEnabled = enabled;
    params.overrideWindDirection = true;
    params.windDirection = windDirection;
    params.overrideConstantForce = true;
    params.constantForce = constantForce;
    params.overrideSwayForce = true;
    params.swayForce = swayForce;
    params.overrideSwayPeriod = true;
    params.swayPeriod = swayPeriod;
    params.overrideSwayPhaseOffset = true;
    params.swayPhaseOffset = swayPhaseOffset;
    params.overrideRippleForce = true;
    params.rippleForce = rippleForce;
    params.overrideRipplePeriod = true;
    params.ripplePeriod = ripplePeriod;
    params.overrideRipplePhaseOffset = true;
    params.ripplePhaseOffset = ripplePhaseOffset;
    params.overrideRippleTipPhaseDelay = true;
    params.rippleTipPhaseDelay = rippleTipPhaseDelay;
    params.overrideStrengthCycleRange = true;
    params.strengthCycleRange = strengthCycleRange;
    params.overrideStrengthCyclePeriod = true;
    params.strengthCyclePeriod = strengthCyclePeriod;
    params.overrideStrengthCyclePhaseOffset = true;
    params.strengthCyclePhaseOffset = strengthCyclePhaseOffset;
    params.overrideRandomForce = true;
    params.randomForce = randomForce;
    params.overrideRandomForcePeriod = true;
    params.randomForcePeriod = randomForcePeriod;
    params.overrideWindDirectionNoiseAngle = true;
    params.windDirectionNoiseAngle = windDirectionNoiseAngle;
    params.overrideWindDirectionNoisePeriod = true;
    params.windDirectionNoisePeriod = windDirectionNoisePeriod;
    params.overrideTimeScale = true;
    params.timeScale = timeScale;

    if (runtimeState) {
        std::lock_guard<std::mutex> lock(runtimeState->mutex);
        if (runtimeState->pendingParams.has_value()) {
            mergeProceduralWindDynamicParams(params, *runtimeState->pendingParams);
        }
    }
    return params;
}

void ExternalForceProceduralWind::advanceWindTime(float deltaTime) {
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    const float dt = isFinite(deltaTime) && deltaTime > 0.0f ? deltaTime : 0.0f;
    const float increment = dt * timeScale;
    if (isFinite(increment) && isFinite(state->time + increment)) {
        state->time += increment;
    }
    if (isFinite(state->unscaledTime + dt)) {
        state->unscaledTime += dt;
    }
}

void ExternalForceProceduralWind::requestGust(float strength, float riseTime, float decayTime,
                                              float holdTime, bool realTimeEnvelope) {
    if (!isFinite(strength) || !isFinite(riseTime) || !isFinite(holdTime) || !isFinite(decayTime)) {
        return;
    }
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    auto& pending = state->pendingGusts;
    makeRoomForGustRequest(pending);
    ProceduralWindPendingGustRequest request;
    request.gust = {strength, riseTime, decayTime, holdTime, realTimeEnvelope};
    request.blendOutTime = 0.0f;
    request.stop = false;
    pending.items[static_cast<std::size_t>(pending.num++)] = request;
}

void ExternalForceProceduralWind::requestLocalGust(float strength, float riseTime, float decayTime,
                                                   float holdTime, bool realTimeEnvelope) {
    windSource = ProceduralWindSource::Local;
    requestGust(strength, riseTime, decayTime, holdTime, realTimeEnvelope);
}

void ExternalForceProceduralWind::requestGustStop(float blendOutTime) {
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    auto& pending = state->pendingGusts;
    makeRoomForGustRequest(pending);
    ProceduralWindPendingGustRequest request;
    request.blendOutTime = blendOutTime;
    request.stop = true;
    pending.items[static_cast<std::size_t>(pending.num++)] = request;
}

void ExternalForceProceduralWind::consumePendingRequests() {
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    if (state->pendingParams.has_value()) {
        applyDynamicParamsUnlocked(*this, *state->pendingParams);
        state->pendingParams.reset();
    }

    ProceduralWindGusts& gusts = state->gusts;
    for (int32_t requestIndex = 0; requestIndex < state->pendingGusts.num; ++requestIndex) {
        const ProceduralWindPendingGustRequest& pending =
            state->pendingGusts.items[static_cast<std::size_t>(requestIndex)];
        if (!pending.stop) {
            const ProceduralWindGustRequest& request = pending.gust;
            if (!isFinite(request.strength) || !isFinite(request.riseTime) ||
                !isFinite(request.holdTime) || !isFinite(request.decayTime)) {
                continue;
            }
            if (gusts.num == ProceduralWindGusts::kMaxGusts) {
                for (int32_t index = 1; index < gusts.num; ++index) {
                    gusts.items[static_cast<std::size_t>(index - 1)] =
                        gusts.items[static_cast<std::size_t>(index)];
                }
                --gusts.num;
            }
            ProceduralWindActiveGust& gust = gusts.items[static_cast<std::size_t>(gusts.num++)];
            gust.realTimeEnvelope = request.realTimeEnvelope;
            gust.startTime = request.realTimeEnvelope ? state->unscaledTime : state->time;
            gust.strength = request.strength;
            gust.riseTime = request.riseTime;
            gust.decayTime = request.decayTime;
            gust.holdTime = request.holdTime;
            gust.isActive = true;
            gust.isStopping = false;
        } else if (!isFinite(pending.blendOutTime) || pending.blendOutTime <= kKindaSmallNumber) {
            gusts.num = 0;
        } else {
            for (int32_t index = gusts.num - 1; index >= 0; --index) {
                ProceduralWindActiveGust& gust = gusts.items[static_cast<std::size_t>(index)];
                const float currentTime = gust.realTimeEnvelope ? state->unscaledTime : state->time;
                const float currentGust = evaluateActiveGust(gust, currentTime);
                if (!isFinite(currentGust) || currentGust == 0.0f) {
                    for (int32_t next = index + 1; next < gusts.num; ++next) {
                        gusts.items[static_cast<std::size_t>(next - 1)] =
                            gusts.items[static_cast<std::size_t>(next)];
                    }
                    --gusts.num;
                    continue;
                }
                const float remaining = gust.isStopping
                                            ? std::max(0.0f, gust.startTime + gust.decayTime - currentTime)
                                            : pending.blendOutTime;
                gust.startTime = currentTime;
                gust.strength = currentGust;
                gust.riseTime = 0.0f;
                gust.decayTime = std::min(pending.blendOutTime, remaining);
                gust.holdTime = 0.0f;
                gust.isStopping = true;
            }
        }
    }
    state->pendingGusts.num = 0;
}

void ExternalForceProceduralWind::removeExpiredGusts() {
    const auto state = ensureRuntimeState();
    std::lock_guard<std::mutex> lock(state->mutex);
    auto& gusts = state->gusts;
    for (int32_t index = gusts.num - 1; index >= 0; --index) {
        const ProceduralWindActiveGust& gust = gusts.items[static_cast<std::size_t>(index)];
        const float currentTime = gust.realTimeEnvelope ? state->unscaledTime : state->time;
        const float endTime = gust.startTime + std::max(gust.riseTime, 0.0f) +
                              std::max(gust.holdTime, 0.0f) + std::max(gust.decayTime, 0.0f);
        if (currentTime >= endTime) {
            for (int32_t next = index + 1; next < gusts.num; ++next) {
                gusts.items[static_cast<std::size_t>(next - 1)] =
                    gusts.items[static_cast<std::size_t>(next)];
            }
            --gusts.num;
        }
    }
}

ProceduralWindSample ExternalForceProceduralWind::computeWindSample(float inTime,
                                                                   float inLengthRate) const {
    ProceduralWindSample sample;
    const float safeSwayPeriod = computeSafePeriod(swayPeriod);
    const float safeRipplePeriod = computeSafePeriod(ripplePeriod);
    const float safeRandomForcePeriod = computeSafePeriod(randomForcePeriod);
    const float safeStrengthCyclePeriod = computeSafePeriod(strengthCyclePeriod);

    sample.constant = constantForce;
    sample.sway = static_cast<float>(
        static_cast<double>(swayForce) *
        std::sin(kTwoPiD * static_cast<double>(inTime) / static_cast<double>(safeSwayPeriod) +
                 degreesToRadians(static_cast<double>(swayPhaseOffset))));
    sample.ripple = computeRipple(rippleForce, inTime, safeRipplePeriod, inLengthRate,
                                  rippleTipPhaseDelay, ripplePhaseOffset);
    sample.strengthCycle = static_cast<float>(
        lerp(static_cast<double>(strengthCycleRange.min),
             static_cast<double>(strengthCycleRange.max),
             0.5 * (1.0 + std::sin(kTwoPiD * static_cast<double>(inTime) /
                                      static_cast<double>(safeStrengthCyclePeriod) +
                                  degreesToRadians(static_cast<double>(strengthCyclePhaseOffset))))));
    sample.random = randomForce * sampleSmoothNoise(inTime / safeRandomForcePeriod, seed, 0);

    if (runtimeState) {
        for (int32_t index = 0; index < runtimeState->gusts.num; ++index) {
            const ProceduralWindActiveGust& gust =
                runtimeState->gusts.items[static_cast<std::size_t>(index)];
            const float effectiveTime = gust.realTimeEnvelope ? runtimeState->unscaledTime : inTime;
            const float value = evaluateActiveGust(gust, effectiveTime);
            if (isFinite(value)) {
                sample.gust += value;
            }
        }
    }

    if (!isFinite(sample.constant)) sample.constant = 0.0f;
    if (!isFinite(sample.sway)) sample.sway = 0.0f;
    if (!isFinite(sample.ripple)) sample.ripple = 0.0f;
    if (!isFinite(sample.strengthCycle)) sample.strengthCycle = 1.0f;
    if (!isFinite(sample.random)) sample.random = 0.0f;
    if (!isFinite(sample.gust)) sample.gust = 0.0f;

    sample.total = (sample.constant + sample.sway + sample.ripple) * sample.strengthCycle +
                   sample.random + sample.gust;
    if (!isFinite(sample.total)) {
        sample.total = 0.0f;
    }
    return sample;
}

uint32_t ExternalForceProceduralWind::computeStableHash(int32_t inSeed, int32_t gridIndex,
                                                        int32_t channel) {
    uint32_t hash = 0x811C9DC5u;
    hash ^= static_cast<uint32_t>(inSeed);
    hash *= 0x01000193u;
    hash ^= static_cast<uint32_t>(gridIndex);
    hash *= 0x01000193u;
    hash ^= static_cast<uint32_t>(channel);
    hash *= 0x01000193u;

    hash ^= hash >> 16;
    hash *= 0x7FEB352Du;
    hash ^= hash >> 15;
    hash *= 0x846CA68Bu;
    hash ^= hash >> 16;
    return hash;
}

float ExternalForceProceduralWind::sampleNoiseAt(int32_t gridIndex, int32_t inSeed,
                                                 int32_t channel) {
    uint32_t value = computeStableHash(inSeed, gridIndex, channel) ^ 0x9E3779B9u;
    value = value * 1664525u + 1013904223u;
    value ^= value >> 13;
    value *= 0x5BD1E995u;
    value ^= value >> 15;
    const float unit = static_cast<float>(value & 0x00FFFFFFu) / static_cast<float>(0x00FFFFFFu);
    return unit * 2.0f - 1.0f;
}

float ExternalForceProceduralWind::sampleSmoothNoise(float u, int32_t inSeed, int32_t channel) {
    const float gridFloat = std::floor(u);
    const int32_t gridIndex = static_cast<int32_t>(gridFloat);
    const float alpha = u - gridFloat;
    const float smoothAlpha = alpha * alpha * (3.0f - 2.0f * alpha);
    return lerp(sampleNoiseAt(gridIndex, inSeed, channel),
                sampleNoiseAt(gridIndex + 1, inSeed, channel), smoothAlpha);
}

void ExternalForceProceduralWind::preApply(ExternalForceContext& context) {
    ExternalForce::preApply(context);

    auto state = ensureRuntimeState();
    PhysicsNode& node = context.node;
    const uint32_t clockGeneration = node.getSharedWindClockGeneration();
    if (state->clockGeneration != clockGeneration) {
        if (state->clockGeneration != 0) {
            resetRuntimeState();
        }
        std::lock_guard<std::mutex> lock(state->mutex);
        state->clockGeneration = clockGeneration;
    }

    // Portable build: Shared/Auto currently use local synthesis; the shared
    // publisher protocol attaches through SharedCollisionService in t-core-collision.
    consumePendingRequests();
    advanceWindTime(static_cast<float>(node.getStepDeltaTime()));
    removeExpiredGusts();

    const ProceduralWindSample sample = computeWindSample(state->time, 0.0f);
    state->cachedSinesWithoutRipple = sample.constant + sample.sway;
    state->cachedStrengthCycle = sample.strengthCycle;
    state->cachedRandom = sample.random;
    state->cachedGust = sample.gust;
    state->cachedRipplePeriod = computeSafePeriod(ripplePeriod);

    const bool invalidDirection = containsNonFinite(windDirection) ||
                                  windDirection.safeNormalized(Vec3::zero()).isNearlyZero();
    const Vec3 baseDirection = invalidDirection ? Vec3::zero() : safeDirectionOrForward(windDirection);
    Vec3 noisyDirection = baseDirection;
    if (!invalidDirection && isFinite(windDirectionNoiseAngle) && windDirectionNoiseAngle > 0.0f) {
        const float safeNoisePeriod = computeSafePeriod(windDirectionNoisePeriod);
        const float directionNoiseU = state->time / safeNoisePeriod;
        const float noiseX = sampleSmoothNoise(directionNoiseU, seed, 1);
        const float noiseY = sampleSmoothNoise(directionNoiseU, seed, 2);
        noisyDirection = applyConeNoiseToDirection(baseDirection, noiseX, noiseY,
                                                   windDirectionNoiseAngle);
    }

    state->cachedWindVectorInComponentSpace =
        convertExternalForceToComponentSpace(context, noisyDirection);
    if (containsNonFinite(state->cachedWindVectorInComponentSpace)) {
        state->cachedWindVectorInComponentSpace = Vec3::zero();
    }
    state->cachedWindVector = convertExternalForceToSimulationSpace(context, noisyDirection);
    if (containsNonFinite(state->cachedWindVector)) {
        state->cachedWindVector = Vec3::zero();
    }
    state->windVectorInSimSpaceAtPreApply = state->cachedWindVector;
    state->windVectorPreApplySerial = node.getExternalForcePreApplySerial();
}

void ExternalForceProceduralWind::apply(ModifyBone& bone, ExternalForceContext& context,
                                        const Transform& boneTM) {
    if (!canApply(bone) || !runtimeState) {
        return;
    }

    const ProceduralWindRuntimeState& state = *runtimeState;
    const float ripple = computeRipple(rippleForce, state.time, state.cachedRipplePeriod,
                                       bone.lengthRateFromRoot, rippleTipPhaseDelay,
                                       ripplePhaseOffset);
    const float total = computeBoneTotal(state, ripple);

    float forceRate = 1.0f;
    if (forceRateByBoneLengthRate && !forceRateByBoneLengthRate->isEmpty()) {
        forceRate = forceRateByBoneLengthRate->evaluate(bone.lengthRateFromRoot);
        if (!isFinite(forceRate)) {
            forceRate = 0.0f;
        }
    }

    const double stepDeltaTime = context.node.getStepDeltaTime();
    Vec3 applied{};
    if (forceSpace == ExternalForceSpace::BoneSpace) {
        const Vec3 boneForce = boneTM.transformVector(state.cachedWindVector);
        applied = boneForce * (static_cast<double>(total) * static_cast<double>(forceRate));
    } else {
        const bool useStepForce =
            context.node.isUsingBaseBoneStepTransforms() &&
            state.windVectorPreApplySerial == context.node.getExternalForcePreApplySerial() &&
            state.cachedWindVector == state.windVectorInSimSpaceAtPreApply;
        const Vec3 stepForce = useStepForce
                                   ? convertComponentVectorToSimulationSpace(
                                         context, state.cachedWindVectorInComponentSpace)
                                   : state.cachedWindVector;
        applied = stepForce * (static_cast<double>(total) * static_cast<double>(forceRate));
    }
    force = applied;
    bone.location += applied * stepDeltaTime;
}

} // namespace KawaiiPhysics
