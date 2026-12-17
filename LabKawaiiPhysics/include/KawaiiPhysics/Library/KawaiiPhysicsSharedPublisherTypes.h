#pragma once

#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.h>

#include <optional>

namespace KawaiiPhysics {

// Portable shared publisher state (plain data; no engine object/tag dependencies).
struct SharedWindState {
    bool publisherWindEnabled = false;
    ProceduralWindDynamicParams params;
    float time = 0.0f;
    float unscaledTime = 0.0f;
    std::optional<double> gameTimeSeconds;
    float publisherTimeScale = 1.0f;
    ProceduralWindGusts gusts;
};

struct SharedPublisherState {
    bool publisherEnabled = false;
    bool simpleWorldEnabled = false;
    SimpleWorldGatherScope gatherScope = SimpleWorldGatherScope::ActorFamily;
    SimpleWorldCollisionDesc simpleWorldDesc;
    SimpleWorldCollisionSettings simpleWorldSettings;
    SharedWindState wind;
};

struct GustRequest {
    bool stop = false;
    float strength = 0.0f;
    float riseTime = 0.0f;
    float decayTime = 0.0f;
    float holdTime = 0.0f;
    float blendOutTime = 0.0f;
    bool realTimeEnvelope = false;
};

} // namespace KawaiiPhysics
