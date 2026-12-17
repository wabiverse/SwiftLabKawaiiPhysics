#pragma once

#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.h>

#include <string>
#include <string_view>
#include <vector>

namespace KawaiiPhysics {

// Portable wind preset data (plain replacement for the engine data-asset payload).
struct ProceduralWindPreset {
    std::string presetKey; // replaces upstream gameplay tag; built-ins use "KawaiiPhysics.WindPreset.*"
    std::string presetName;
    float constantForce = 2.0f;
    float swayForce = 1.0f;
    float swayPeriod = 2.0f;
    float rippleForce = 1.0f;
    float ripplePeriod = 1.5f;
    float rippleTipPhaseDelay = 90.0f;
    IntervalF strengthCycleRange{0.6f, 1.0f};
    float strengthCyclePeriod = 20.0f;
    float randomForce = 0.5f;
    float randomForcePeriod = 0.8f;
    float windDirectionNoiseAngle = 5.0f;

    ProceduralWindDynamicParams toDynamicParams() const;
};

struct WindPresetLibrary {
    std::vector<ProceduralWindPreset> presets;

    const ProceduralWindPreset* findPresetByKey(std::string_view key) const;

    static std::vector<ProceduralWindPreset> getDefaultPresets();
    static bool resolvePresetParamsByKey(const WindPresetLibrary* library, std::string_view key,
                                         ProceduralWindDynamicParams& outParams);
};

} // namespace KawaiiPhysics
