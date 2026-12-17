#pragma once

#include <KawaiiPhysics/Integration/Curves.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsTypes.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace KawaiiPhysics {

enum class SyncBoneDirection : uint8_t {
    Both,
    Positive,
    Negative,
    None,
};

struct SyncTarget {
    int32_t modifyBoneIndex = -1;
    float scaleByLengthRateCurve = 1.0f;
    float lengthRateFromSyncTargetRoot = 0.0f;

    explicit SyncTarget(int32_t inModifyBoneIndex = -1) : modifyBoneIndex(inModifyBoneIndex) {}
    virtual ~SyncTarget() = default;

    bool operator==(const SyncTarget& other) const { return modifyBoneIndex == other.modifyBoneIndex; }

    void updateScaleByLengthRate(const Curve1D* curve);
    void apply(std::vector<ModifyBone>& modifyBones, const Vec3& translation);
};

struct SyncTargetRoot : public SyncTarget {
    BoneReference bone;
    bool includeChildBones = true;
    std::shared_ptr<const Curve1D> scaleCurveByBoneLengthRate;
    std::vector<SyncTarget> childTargets;

    SyncTargetRoot() = default;
    bool isValid() const { return !bone.name.empty() || bone.index != kInvalidBone; }
};

struct SyncBone {
    BoneReference bone;
    std::vector<SyncTargetRoot> targetRoots;
    Vec3 globalScale = Vec3::one();
    std::shared_ptr<const Curve1D> scaleCurveByDeltaDistance;
    SyncBoneDirection applyDirectionX = SyncBoneDirection::Both;
    SyncBoneDirection applyDirectionY = SyncBoneDirection::Both;
    SyncBoneDirection applyDirectionZ = SyncBoneDirection::Both;
    Vec3 initialPoseLocation{};
    bool enableDistanceAttenuation = false;
    float attenuationInnerRadius = 0.0f;
    float attenuationOuterRadius = 0.0f;
    float maxAttenuationRate = 1.0f;
};

} // namespace KawaiiPhysics
