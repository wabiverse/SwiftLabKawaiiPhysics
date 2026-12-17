#include "KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Basic.h"

#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"
#include "KawaiiPhysics/Library/KawaiiPhysicsTypes.h"

#include <cmath>

namespace KawaiiPhysics {

ExternalForceBasic::ExternalForceBasic() = default;

std::unique_ptr<ExternalForce> ExternalForceBasic::clone() const {
    return std::make_unique<ExternalForceBasic>(*this);
}

void ExternalForceBasic::preApply(ExternalForceContext& context) {
    ExternalForce::preApply(context);

    prevTime_ = time_;
    time_ += context.node.getStepDeltaTime();
    Vec3 evaluated{};
    if (interval > 0.0f) {
        if (time_ > static_cast<double>(interval)) {
            evaluated = forceDir * randomizedForceScale;
            time_ = std::fmod(time_, static_cast<double>(interval));
        }
    } else {
        evaluated = forceDir * randomizedForceScale;
    }
    storeConvertedForce(context, evaluated);
}

void ExternalForceBasic::apply(ModifyBone& bone, ExternalForceContext& context,
                               const Transform& boneTM) {
    if (!canApply(bone)) {
        return;
    }

    float forceRate = 1.0f;
    if (forceRateByBoneLengthRate && !forceRateByBoneLengthRate->isEmpty()) {
        forceRate = forceRateByBoneLengthRate->evaluate(bone.lengthRateFromRoot);
    }

    const double stepDeltaTime = context.node.getStepDeltaTime();
    if (forceSpace == ExternalForceSpace::BoneSpace) {
        const Vec3 boneForce = boneTM.transformVector(forceInSimulationSpace);
        bone.location += boneForce * (forceRate * stepDeltaTime);
    } else {
        const bool useStepForce =
            context.node.isUsingBaseBoneStepTransforms() &&
            forcePreApplySerial == context.node.getExternalForcePreApplySerial() &&
            forceInSimulationSpace == forceInSimulationSpaceAtPreApply;
        const Vec3 stepForce = useStepForce
                                   ? convertComponentVectorToSimulationSpace(context, forceInComponentSpace)
                                   : forceInSimulationSpace;
        bone.location += stepForce * (forceRate * stepDeltaTime);
    }
}

} // namespace KawaiiPhysics
