#include "KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Curve.h"

#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"
#include "KawaiiPhysics/Library/KawaiiPhysicsTypes.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace KawaiiPhysics {

ExternalForceCurve::ExternalForceCurve() = default;

void ExternalForceCurve::initialize(const SkeletonView& skeleton, Services& services) {
    ExternalForce::initialize(skeleton, services);
    initMaxCurveTime();
}

void ExternalForceCurve::initMaxCurveTime() {
    maxCurveTime_ = 0.0;
    if (forceCurve) {
        maxCurveTime_ = static_cast<double>(forceCurve->maxDomain());
    }
}

std::unique_ptr<ExternalForce> ExternalForceCurve::clone() const {
    return std::make_unique<ExternalForceCurve>(*this);
}

void ExternalForceCurve::preApply(ExternalForceContext& context) {
    ExternalForce::preApply(context);
    // Keep maxCurveTime in sync with the configured curve (upstream editor
    // preview behavior; harmless for immutable curves).
    initMaxCurveTime();
    prevTime_ = time_;

    if (!forceCurve) {
        storeConvertedForce(context, Vec3::zero());
        return;
    }

    Vec3 evaluated{};
    const double stepDeltaTime = context.node.getStepDeltaTime();
    if (curveEvaluateType == EvaluateType::Single) {
        time_ += stepDeltaTime * static_cast<double>(timeScale);
        if (maxCurveTime_ > 0.0 && time_ > maxCurveTime_) {
            time_ = std::fmod(time_, maxCurveTime_);
        }
        evaluated = forceCurve->evaluate(static_cast<float>(time_)) * randomizedForceScale;
    } else {
        const int32_t steps = std::max(substepCount, 1);
        const double subStep = stepDeltaTime * static_cast<double>(timeScale) / static_cast<double>(steps);
        std::vector<Vec3> values;
        values.reserve(static_cast<std::size_t>(steps));
        for (int32_t index = 0; index < steps; ++index) {
            time_ += subStep;
            if (maxCurveTime_ > 0.0 && time_ > maxCurveTime_) {
                time_ = std::fmod(time_, maxCurveTime_);
            }
            values.push_back(forceCurve->evaluate(static_cast<float>(time_)));
        }

        switch (curveEvaluateType) {
        case EvaluateType::Average:
            for (const Vec3& value : values) {
                evaluated += value;
            }
            evaluated = evaluated / static_cast<double>(steps);
            break;
        case EvaluateType::Max: {
            const double lowest = static_cast<double>(std::numeric_limits<float>::lowest());
            evaluated = Vec3{lowest, lowest, lowest};
            for (const Vec3& value : values) {
                evaluated.x = std::max(evaluated.x, value.x);
                evaluated.y = std::max(evaluated.y, value.y);
                evaluated.z = std::max(evaluated.z, value.z);
            }
            break;
        }
        case EvaluateType::Min: {
            const double highest = static_cast<double>(std::numeric_limits<float>::max());
            evaluated = Vec3{highest, highest, highest};
            for (const Vec3& value : values) {
                evaluated.x = std::min(evaluated.x, value.x);
                evaluated.y = std::min(evaluated.y, value.y);
                evaluated.z = std::min(evaluated.z, value.z);
            }
            break;
        }
        case EvaluateType::Single:
            break;
        }
        evaluated = evaluated * randomizedForceScale;
    }

    storeConvertedForce(context, evaluated);
}

void ExternalForceCurve::apply(ModifyBone& bone, ExternalForceContext& context,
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
