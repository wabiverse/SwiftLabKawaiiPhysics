#pragma once

#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h>

#include <memory>

namespace KawaiiPhysics {

class ExternalForceGravity : public ExternalForce {
public:
    ExternalForceGravity();

    std::shared_ptr<const Curve1D> forceRateByBoneLengthRate;
    bool useCharacterGravityDirection = false;
    bool useCharacterGravityScale = false;
    Vec3 overrideGravityDirection{};
    bool useOverrideGravityDirection = false;

    std::unique_ptr<ExternalForce> clone() const override;
    void preApply(ExternalForceContext& context) override;
    void applyToVelocity(ModifyBone& bone, ExternalForceContext& context, Vec3& inOutVelocity) override;
    void apply(ModifyBone& bone, ExternalForceContext& context, const Transform& boneTM) override;
};

} // namespace KawaiiPhysics
