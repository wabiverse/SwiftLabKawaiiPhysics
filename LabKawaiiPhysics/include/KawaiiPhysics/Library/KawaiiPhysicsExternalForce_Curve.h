#pragma once

#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h>

#include <cstdint>
#include <memory>

namespace KawaiiPhysics {

class ExternalForceCurve : public ExternalForce {
public:
    enum class EvaluateType : uint8_t {
        Single,
        Average,
        Max,
        Min,
    };

    ExternalForceCurve();

    std::shared_ptr<const Curve3D> forceCurve;
    EvaluateType curveEvaluateType = EvaluateType::Single;
    int32_t substepCount = 10;
    float timeScale = 1.0f;
    std::shared_ptr<const Curve1D> forceRateByBoneLengthRate;

    void initialize(const SkeletonView& skeleton, Services& services) override;
    void initMaxCurveTime();
    std::unique_ptr<ExternalForce> clone() const override;
    void preApply(ExternalForceContext& context) override;
    void apply(ModifyBone& bone, ExternalForceContext& context, const Transform& boneTM) override;

private:
    double time_ = 0.0;
    double prevTime_ = 0.0;
    double maxCurveTime_ = 0.0;
};

} // namespace KawaiiPhysics
