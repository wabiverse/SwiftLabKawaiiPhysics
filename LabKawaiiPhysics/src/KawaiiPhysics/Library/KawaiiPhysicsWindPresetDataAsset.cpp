#include "KawaiiPhysics/Library/KawaiiPhysicsWindPresetDataAsset.h"

namespace KawaiiPhysics {

ProceduralWindDynamicParams ProceduralWindPreset::toDynamicParams() const {
    ProceduralWindDynamicParams params;
    params.overrideConstantForce = true;
    params.constantForce = constantForce;
    params.overrideSwayForce = true;
    params.swayForce = swayForce;
    params.overrideSwayPeriod = true;
    params.swayPeriod = swayPeriod;
    params.overrideRippleForce = true;
    params.rippleForce = rippleForce;
    params.overrideRipplePeriod = true;
    params.ripplePeriod = ripplePeriod;
    params.overrideRippleTipPhaseDelay = true;
    params.rippleTipPhaseDelay = rippleTipPhaseDelay;
    params.overrideStrengthCycleRange = true;
    params.strengthCycleRange = strengthCycleRange;
    params.overrideStrengthCyclePeriod = true;
    params.strengthCyclePeriod = strengthCyclePeriod;
    params.overrideRandomForce = true;
    params.randomForce = randomForce;
    params.overrideRandomForcePeriod = true;
    params.randomForcePeriod = randomForcePeriod;
    params.overrideWindDirectionNoiseAngle = true;
    params.windDirectionNoiseAngle = windDirectionNoiseAngle;
    return params;
}

const ProceduralWindPreset* WindPresetLibrary::findPresetByKey(std::string_view key) const {
    if (key.empty()) {
        return nullptr;
    }
    for (const ProceduralWindPreset& preset : presets) {
        if (!preset.presetKey.empty() && preset.presetKey == key) {
            return &preset;
        }
    }
    return nullptr;
}

std::vector<ProceduralWindPreset> WindPresetLibrary::getDefaultPresets() {
    std::vector<ProceduralWindPreset> defaults;
    defaults.reserve(3);

    ProceduralWindPreset breeze;
    breeze.presetKey = "KawaiiPhysics.WindPreset.Breeze";
    breeze.presetName = "Breeze";
    breeze.constantForce = 2.0f;
    breeze.swayForce = 1.0f;
    breeze.swayPeriod = 3.0f;
    breeze.rippleForce = 1.0f;
    breeze.ripplePeriod = 1.2f;
    breeze.rippleTipPhaseDelay = 120.0f;
    breeze.strengthCycleRange = {0.6f, 1.0f};
    breeze.strengthCyclePeriod = 20.0f;
    breeze.randomForce = 0.5f;
    breeze.randomForcePeriod = 0.8f;
    breeze.windDirectionNoiseAngle = 5.0f;
    defaults.push_back(breeze);

    ProceduralWindPreset strong;
    strong.presetKey = "KawaiiPhysics.WindPreset.Strong";
    strong.presetName = "Strong";
    strong.constantForce = 8.0f;
    strong.swayForce = 4.0f;
    strong.swayPeriod = 1.6f;
    strong.rippleForce = 3.0f;
    strong.ripplePeriod = 0.5f;
    strong.rippleTipPhaseDelay = 120.0f;
    strong.strengthCycleRange = {0.7f, 1.3f};
    strong.strengthCyclePeriod = 12.0f;
    strong.randomForce = 2.0f;
    strong.randomForcePeriod = 0.5f;
    strong.windDirectionNoiseAngle = 10.0f;
    defaults.push_back(strong);

    ProceduralWindPreset storm;
    storm.presetKey = "KawaiiPhysics.WindPreset.Storm";
    storm.presetName = "Storm";
    storm.constantForce = 15.0f;
    storm.swayForce = 10.0f;
    storm.swayPeriod = 0.9f;
    storm.rippleForce = 8.0f;
    storm.ripplePeriod = 0.3f;
    storm.rippleTipPhaseDelay = 180.0f;
    storm.strengthCycleRange = {0.5f, 1.6f};
    storm.strengthCyclePeriod = 7.0f;
    storm.randomForce = 6.0f;
    storm.randomForcePeriod = 0.3f;
    storm.windDirectionNoiseAngle = 20.0f;
    defaults.push_back(storm);

    return defaults;
}

bool WindPresetLibrary::resolvePresetParamsByKey(const WindPresetLibrary* library, std::string_view key,
                                                 ProceduralWindDynamicParams& outParams) {
    if (key.empty()) {
        return false;
    }

    if (library && !library->presets.empty()) {
        if (const ProceduralWindPreset* preset = library->findPresetByKey(key)) {
            outParams = preset->toDynamicParams();
            return true;
        }
        return false;
    }

    const std::vector<ProceduralWindPreset> defaults = getDefaultPresets();
    for (const ProceduralWindPreset& preset : defaults) {
        if (!preset.presetKey.empty() && preset.presetKey == key) {
            outParams = preset.toDynamicParams();
            return true;
        }
    }
    return false;
}

} // namespace KawaiiPhysics
