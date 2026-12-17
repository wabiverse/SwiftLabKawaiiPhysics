#include "KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Wind.h"

#include <KawaiiPhysics/Integration/Diagnostics.h>

#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"
#include "KawaiiPhysics/Library/KawaiiPhysicsTypes.h"

#include <cmath>

namespace KawaiiPhysics {

ExternalForceWind::ExternalForceWind() {
    canSelectForceSpace = false;
    forceSpace = ExternalForceSpace::WorldSpace;
}

std::unique_ptr<ExternalForce> ExternalForceWind::clone() const {
    return std::make_unique<ExternalForceWind>(*this);
}

void ExternalForceWind::preApply(ExternalForceContext& context) {
    ExternalForce::preApply(context);

    const PhysicsNode& node = context.node;
    const std::size_t numBones = node.modifyBones.size();
    cachedWindDirection.assign(numBones, Vec3::zero());
    cachedWindDirectionInComponentSpace.assign(numBones, Vec3::zero());
    cachedWindSpeed.assign(numBones, -1.0f);
    useStepWindDirection = node.simulationSpace == SimulationSpace::BaseBoneSpace && forceSpace != ExternalForceSpace::BoneSpace;

    for (std::size_t index = 0; index < numBones; ++index) {
        const ModifyBone& bone = node.modifyBones[index];
        if (!canApply(bone)) {
            continue;
        }

        Vec3 windDirection{};
        float windSpeed = 0.0f;
        if (!node.getWindSample(static_cast<int32_t>(index), windDirection, windSpeed)) {
            continue;
        }

        Vec3 simSpaceDirection = node.convertSimulationSpaceVector(
            context.frame, SimulationSpace::WorldSpace, node.simulationSpace, windDirection);
        Vec3 noisyDirection = simSpaceDirection;
        if (windDirectionNoiseAngle > 0.0f && context.frame.services && context.frame.services->random) {
            noisyDirection = context.frame.services->random->randomCone(
                simSpaceDirection, degreesToRadians(static_cast<double>(windDirectionNoiseAngle)));
        }
        cachedWindDirection[index] = noisyDirection;
        cachedWindDirectionInComponentSpace[index] = node.convertSimulationSpaceVector(
            context.frame, node.simulationSpace, SimulationSpace::ComponentSpace, noisyDirection);
        cachedWindSpeed[index] = windSpeed;
    }

    stepWindDirectionSerial = useStepWindDirection ? node.getExternalForcePreApplySerial() : 0;
}

void ExternalForceWind::apply(ModifyBone& bone, ExternalForceContext& context,
                              const Transform& boneTM) {
    (void)boneTM;
    const PhysicsNode& node = context.node;
    if (bone.index < 0 || static_cast<std::size_t>(bone.index) >= cachedWindSpeed.size()) {
        return;
    }
    const std::size_t index = static_cast<std::size_t>(bone.index);
    const float windSpeed = cachedWindSpeed[index];
    if (windSpeed <= kKindaSmallNumber) {
        return;
    }

    float forceRate = 1.0f;
    if (forceRateByBoneLengthRate && !forceRateByBoneLengthRate->isEmpty()) {
        forceRate = forceRateByBoneLengthRate->evaluate(bone.lengthRateFromRoot);
    }

    const Vec3 windDirection =
        (useStepWindDirection && node.isUsingBaseBoneStepTransforms() &&
         stepWindDirectionSerial == node.getExternalForcePreApplySerial())
            ? convertComponentVectorToSimulationSpace(context, cachedWindDirectionInComponentSpace[index])
            : cachedWindDirection[index];
    const Vec3 wind = windDirection * static_cast<double>(windSpeed) *
                      static_cast<double>(forceRate * randomizedForceScale);
    force = wind;
    bone.location += wind * node.getStepDeltaTime();
}

} // namespace KawaiiPhysics
