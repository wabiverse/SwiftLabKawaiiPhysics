#include "KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Gravity.h"

#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"
#include "KawaiiPhysics/Library/KawaiiPhysicsTypes.h"

#include <cmath>

namespace KawaiiPhysics {

ExternalForceGravity::ExternalForceGravity() {
    canSelectForceSpace = false;
    forceSpace = ExternalForceSpace::WorldSpace;
}

std::unique_ptr<ExternalForce> ExternalForceGravity::clone() const {
    return std::make_unique<ExternalForceGravity>(*this);
}

void ExternalForceGravity::preApply(ExternalForceContext& context) {
    ExternalForce::preApply(context);

    const Services* services = context.frame.services;
    const bool hasGravityProvider = services && services->gravityProvider;

    Vec3 direction = useOverrideGravityDirection ? overrideGravityDirection.safeNormalized(Vec3::zero())
                                                 : -Vec3::axisZ();
    if (!useOverrideGravityDirection && useCharacterGravityDirection && hasGravityProvider) {
        const GravitySample sample = services->gravityProvider->sampleGravity();
        direction = sample.direction.safeNormalized(direction);
    }

    double magnitude = 1.0;
    if (useCharacterGravityScale) {
        if (hasGravityProvider) {
            magnitude = services->gravityProvider->sampleGravity().magnitude;
        } else if (services && services->settings) {
            magnitude = std::fabs(services->settings->worldGravity.z);
        } else {
            magnitude = 980.0;
        }
    }

    Vec3 evaluated = direction * (magnitude * static_cast<double>(randomizedForceScale));
    if (!isFinite(evaluated.x) || !isFinite(evaluated.y) || !isFinite(evaluated.z)) {
        evaluated = Vec3::zero();
    }
    storeConvertedForce(context, evaluated);
}

void ExternalForceGravity::applyToVelocity(ModifyBone& bone, ExternalForceContext& context,
                                           Vec3& inOutVelocity) {
    if (!canApply(bone)) {
        return;
    }

    float forceRate = 1.0f;
    if (forceRateByBoneLengthRate && !forceRateByBoneLengthRate->isEmpty()) {
        forceRate = forceRateByBoneLengthRate->evaluate(bone.lengthRateFromRoot);
    }

    const bool useStepForce =
        context.node.isUsingBaseBoneStepTransforms() &&
        forcePreApplySerial == context.node.getExternalForcePreApplySerial() &&
        forceInSimulationSpace == forceInSimulationSpaceAtPreApply;
    const Vec3 stepForce = useStepForce
                               ? convertComponentVectorToSimulationSpace(context, forceInComponentSpace)
                               : forceInSimulationSpace;
    inOutVelocity += stepForce * (forceRate * context.node.getStepDeltaTime());
}

void ExternalForceGravity::apply(ModifyBone& bone, ExternalForceContext& context,
                                 const Transform& boneTM) {
    (void)bone;
    (void)context;
    (void)boneTM;
}

} // namespace KawaiiPhysics
