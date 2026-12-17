#include "KawaiiPhysics/Library/KawaiiPhysicsSyncBone.h"

#include <cmath>

namespace KawaiiPhysics {

void SyncTarget::updateScaleByLengthRate(const Curve1D* scaleCurveByBoneLengthRate) {
    if (!scaleCurveByBoneLengthRate || scaleCurveByBoneLengthRate->isEmpty()) {
        return;
    }
    scaleByLengthRateCurve = scaleCurveByBoneLengthRate->evaluate(lengthRateFromSyncTargetRoot, 1.0f);
}

void SyncTarget::apply(std::vector<ModifyBone>& modifyBones, const Vec3& translation) {
    if (modifyBoneIndex < 0 || static_cast<std::size_t>(modifyBoneIndex) >= modifyBones.size()) {
        return;
    }
    ModifyBone& bone = modifyBones[static_cast<std::size_t>(modifyBoneIndex)];
    if (bone.skipSimulate) {
        return;
    }

    const Vec3 scaledTranslation = translation * static_cast<double>(scaleByLengthRateCurve);
    if (bone.parentIndex >= 0 && static_cast<std::size_t>(bone.parentIndex) < modifyBones.size()) {
        const ModifyBone& parentBone = modifyBones[static_cast<std::size_t>(bone.parentIndex)];
        const Vec3 newPoseLocation = bone.poseLocation + scaledTranslation;
        if (parentBone.interBoneDummy) {
            const float oneMinusAlpha = 1.0f - parentBone.interBoneAlpha;
            const int32_t grandParentIndex = parentBone.interBoneRealParentIndex;
            if (oneMinusAlpha > kKindaSmallNumber && grandParentIndex >= 0 &&
                static_cast<std::size_t>(grandParentIndex) < modifyBones.size()) {
                const ModifyBone& grandParent = modifyBones[static_cast<std::size_t>(grandParentIndex)];
                const double targetLength = static_cast<double>(bone.boneLength / oneMinusAlpha);
                Vec3 dir = (newPoseLocation - grandParent.poseLocation).safeNormalized(Vec3::zero());
                if (dir.isNearlyZero()) {
                    dir = (bone.poseLocation - grandParent.poseLocation).safeNormalized(Vec3::zero());
                }
                bone.poseLocation = dir.isNearlyZero() ? newPoseLocation
                                                       : dir * targetLength + grandParent.poseLocation;
            } else {
                bone.poseLocation = newPoseLocation;
            }
        } else {
            Vec3 dir = (newPoseLocation - parentBone.poseLocation).safeNormalized(Vec3::zero());
            if (dir.isNearlyZero()) {
                dir = (bone.poseLocation - parentBone.poseLocation).safeNormalized(Vec3::zero());
            }
            bone.poseLocation = dir.isNearlyZero() ? newPoseLocation
                                                   : dir * static_cast<double>(bone.boneLength) + parentBone.poseLocation;
        }
    } else {
        bone.poseLocation += scaledTranslation;
    }
}

} // namespace KawaiiPhysics
