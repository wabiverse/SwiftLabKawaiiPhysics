#include "KawaiiPhysics/Library/KawaiiPhysicsTypes.h"

namespace KawaiiPhysics {

WindGustEnvelope resolveWindGustEnvelope(float duration, float riseTime, float decayTime) {
    WindGustEnvelope envelope;
    if (duration <= 0.0f) {
        return envelope;
    }

    envelope.riseTime = riseTime > 0.0f ? riseTime : 0.0f;
    envelope.decayTime = decayTime > 0.0f ? decayTime : 0.0f;

    const float edgeTime = envelope.riseTime + envelope.decayTime;
    if (edgeTime > duration && edgeTime > 0.0f) {
        const float scale = duration / edgeTime;
        envelope.riseTime *= scale;
        envelope.decayTime *= scale;
        envelope.holdTime = 0.0f;
        return envelope;
    }

    envelope.holdTime = duration - edgeTime > 0.0f ? duration - edgeTime : 0.0f;
    return envelope;
}

float evaluateEnvelopeAlpha01(float riseTime, float holdTime, float decayTime, float elapsedTime) {
    if (elapsedTime < 0.0f) {
        return 0.0f;
    }

    const float safeRiseTime = riseTime > 0.0f ? riseTime : 0.0f;
    const float safeHoldTime = holdTime > 0.0f ? holdTime : 0.0f;
    const float safeDecayTime = decayTime > 0.0f ? decayTime : 0.0f;

    // Rise phase: 0 -> 1 linearly.
    if (safeRiseTime > kKindaSmallNumber && elapsedTime < safeRiseTime) {
        return elapsedTime / safeRiseTime;
    }

    // Hold phase: stays at 1.
    if (elapsedTime < safeRiseTime + safeHoldTime) {
        return 1.0f;
    }

    // Decay phase: 1 -> 0 linearly, or immediate end when decay is effectively zero.
    if (safeDecayTime <= kKindaSmallNumber) {
        return 0.0f;
    }

    const float decayElapsedTime = elapsedTime - safeRiseTime - safeHoldTime;
    if (decayElapsedTime < safeDecayTime) {
        return 1.0f - decayElapsedTime / safeDecayTime;
    }

    return 0.0f;
}

} // namespace KawaiiPhysics
