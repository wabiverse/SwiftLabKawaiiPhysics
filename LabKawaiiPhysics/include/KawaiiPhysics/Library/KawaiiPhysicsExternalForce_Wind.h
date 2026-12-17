#pragma once

#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace KawaiiPhysics {

class ExternalForceWind : public ExternalForce {
public:
    ExternalForceWind();

    std::shared_ptr<const Curve1D> forceRateByBoneLengthRate;
    float windDirectionNoiseAngle = 0.0f;

    std::unique_ptr<ExternalForce> clone() const override;
    void preApply(ExternalForceContext& context) override;
    void apply(ModifyBone& bone, ExternalForceContext& context, const Transform& boneTM) override;

private:
    std::vector<Vec3> cachedWindDirection;
    std::vector<Vec3> cachedWindDirectionInComponentSpace;
    std::vector<float> cachedWindSpeed;
    bool useStepWindDirection = false;
    uint32_t stepWindDirectionSerial = 0;
};

} // namespace KawaiiPhysics
