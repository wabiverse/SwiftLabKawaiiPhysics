#pragma once

#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h>

#include <memory>

namespace KawaiiPhysics {

class ExternalForceBasic : public ExternalForce {
public:
    ExternalForceBasic();

    Vec3 forceDir{};
    std::shared_ptr<const Curve1D> forceRateByBoneLengthRate;
    float interval = 0.0f;

    std::unique_ptr<ExternalForce> clone() const override;
    void preApply(ExternalForceContext& context) override;
    void apply(ModifyBone& bone, ExternalForceContext& context, const Transform& boneTM) override;

private:
    double time_ = 0.0;
    double prevTime_ = 0.0;
};

} // namespace KawaiiPhysics
