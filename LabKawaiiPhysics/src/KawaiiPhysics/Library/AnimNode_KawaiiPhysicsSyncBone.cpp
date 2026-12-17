#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"

#include "KawaiiPhysics/Library/KawaiiPhysicsMirrorUtils.h"

#include <cmath>

namespace KawaiiPhysics {
namespace {

bool isExcludedFromSyncChildTarget(const ModifyBone& bone) {
    return bone.interBoneDummy || (bone.dummy && bone.interBoneRealParentIndex >= 0);
}

void collectChildTargets(PhysicsNode& node, SyncTargetRoot& targetRoot) {
    targetRoot.childTargets.clear();
    if (targetRoot.modifyBoneIndex < 0 ||
        static_cast<std::size_t>(targetRoot.modifyBoneIndex) >= node.modifyBones.size()) {
        return;
    }
    const float startLength = node.modifyBones[static_cast<std::size_t>(targetRoot.modifyBoneIndex)].lengthFromRoot;
    float maxLength = startLength;

    std::vector<int32_t> pending = node.modifyBones[static_cast<std::size_t>(targetRoot.modifyBoneIndex)].childIndices;
    while (!pending.empty()) {
        const int32_t currentIndex = pending.back();
        pending.pop_back();
        if (currentIndex < 0 || static_cast<std::size_t>(currentIndex) >= node.modifyBones.size()) {
            continue;
        }
        const ModifyBone& bone = node.modifyBones[static_cast<std::size_t>(currentIndex)];
        if (!isExcludedFromSyncChildTarget(bone)) {
            bool exists = false;
            for (const SyncTarget& target : targetRoot.childTargets) {
                if (target.modifyBoneIndex == currentIndex) {
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                targetRoot.childTargets.emplace_back(currentIndex);
            }
            maxLength = std::max(maxLength, bone.lengthFromRoot);
        }
        pending.insert(pending.end(), bone.childIndices.begin(), bone.childIndices.end());
    }

    const float lengthRange = maxLength - startLength;
    targetRoot.lengthRateFromSyncTargetRoot = 0.0f;
    for (SyncTarget& target : targetRoot.childTargets) {
        if (lengthRange > kKindaSmallNumber && target.modifyBoneIndex >= 0 &&
            static_cast<std::size_t>(target.modifyBoneIndex) < node.modifyBones.size()) {
            target.lengthRateFromSyncTargetRoot =
                (node.modifyBones[static_cast<std::size_t>(target.modifyBoneIndex)].lengthFromRoot - startLength) / lengthRange;
        } else {
            target.lengthRateFromSyncTargetRoot = 0.0f;
        }
    }
    if (targetRoot.scaleCurveByBoneLengthRate && !targetRoot.scaleCurveByBoneLengthRate->isEmpty()) {
        targetRoot.updateScaleByLengthRate(targetRoot.scaleCurveByBoneLengthRate.get());
        for (SyncTarget& target : targetRoot.childTargets) {
            target.updateScaleByLengthRate(targetRoot.scaleCurveByBoneLengthRate.get());
        }
    }
}

float calcAttenuationAlpha(const SyncBone& syncBone, float distance) {
    if (!syncBone.enableDistanceAttenuation) {
        return 1.0f;
    }
    const float inner = syncBone.attenuationInnerRadius;
    const float outer = std::max(syncBone.attenuationOuterRadius, inner);
    float attenuationAmount = 0.0f;
    if (distance <= inner) {
        attenuationAmount = 0.0f;
    } else if (distance >= outer) {
        attenuationAmount = syncBone.maxAttenuationRate;
    } else {
        const float denominator = outer - inner;
        const float t = denominator > kKindaSmallNumber ? (distance - inner) / denominator : 1.0f;
        attenuationAmount = t * syncBone.maxAttenuationRate;
    }
    return std::max(0.0f, 1.0f - attenuationAmount);
}

bool directionAccepted(float value, SyncBoneDirection direction) {
    return direction == SyncBoneDirection::Both ||
           (direction == SyncBoneDirection::Positive && value > 0.0f) ||
           (direction == SyncBoneDirection::Negative && value < 0.0f);
}

} // namespace

void PhysicsNode::initSyncBones(const EvaluationContext& context) {
    if (!context.skeleton || syncBones.empty()) {
        return;
    }
    std::vector<Transform> refTransforms;
    MirrorUtils::buildComponentSpaceRefTransforms(*context.skeleton, refTransforms);

    for (SyncBone& syncBone : syncBones) {
        if (syncBone.bone.index == kInvalidBone || syncBone.bone.index < 0 ||
            static_cast<std::size_t>(syncBone.bone.index) >= refTransforms.size()) {
            syncBone.initialPoseLocation = Vec3::zero();
            continue;
        }
        syncBone.initialPoseLocation = refTransforms[static_cast<std::size_t>(syncBone.bone.index)].translation;
        for (auto it = syncBone.targetRoots.begin(); it != syncBone.targetRoots.end();) {
            SyncTargetRoot& targetRoot = *it;
            if (targetRoot.bone.name.empty() || targetRoot.bone.index == kInvalidBone) {
                if (targetRoot.bone.name.empty()) {
                    it = syncBone.targetRoots.erase(it);
                    continue;
                }
            }
            targetRoot.modifyBoneIndex = -1;
            for (std::size_t index = 0; index < modifyBones.size(); ++index) {
                if (modifyBones[index].boneRef.index == targetRoot.bone.index &&
                    modifyBones[index].boneRef.name == targetRoot.bone.name) {
                    targetRoot.modifyBoneIndex = static_cast<int32_t>(index);
                    break;
                }
            }
            if (targetRoot.modifyBoneIndex >= 0 && targetRoot.includeChildBones) {
                collectChildTargets(*this, targetRoot);
            } else {
                targetRoot.childTargets.clear();
            }
            ++it;
        }
    }
}

void PhysicsNode::applySyncBones(const EvaluationContext& context) {
    if (syncBones.empty() || !context.pose || !context.skeleton) {
        return;
    }
    for (SyncBone& syncBone : syncBones) {
        if (syncBone.bone.index == kInvalidBone || syncBone.bone.index < 0) {
            continue;
        }
        const Transform currentBoneComponent = context.pose->getComponentSpace(syncBone.bone.index);
        const Vec3 rawDelta = currentBoneComponent.translation - syncBone.initialPoseLocation;
        double curveScale = 1.0;
        if (syncBone.scaleCurveByDeltaDistance && !syncBone.scaleCurveByDeltaDistance->isEmpty()) {
            curveScale = static_cast<double>(syncBone.scaleCurveByDeltaDistance->evaluate(
                static_cast<float>(rawDelta.length()), 1.0f));
        }
        const Vec3 deltaMovement{
            rawDelta.x * curveScale * syncBone.globalScale.x,
            rawDelta.y * curveScale * syncBone.globalScale.y,
            rawDelta.z * curveScale * syncBone.globalScale.z,
        };

        Vec3 filteredDelta{
            directionAccepted(static_cast<float>(deltaMovement.x), syncBone.applyDirectionX) ? deltaMovement.x : 0.0,
            directionAccepted(static_cast<float>(deltaMovement.y), syncBone.applyDirectionY) ? deltaMovement.y : 0.0,
            directionAccepted(static_cast<float>(deltaMovement.z), syncBone.applyDirectionZ) ? deltaMovement.z : 0.0,
        };
        if (filteredDelta.isNearlyZero()) {
            continue;
        }

        const Vec3 deltaSimulation = convertSimulationSpaceVector(
            context, SimulationSpace::ComponentSpace, simulationSpace, filteredDelta);
        const Vec3 syncBoneLocationSimulation = convertSimulationSpaceLocation(
            context, SimulationSpace::ComponentSpace, simulationSpace, currentBoneComponent.translation);

        for (SyncTargetRoot& targetRoot : syncBone.targetRoots) {
            if (targetRoot.modifyBoneIndex >= 0 &&
                static_cast<std::size_t>(targetRoot.modifyBoneIndex) < modifyBones.size()) {
                const double distance = (syncBoneLocationSimulation -
                                         modifyBones[static_cast<std::size_t>(targetRoot.modifyBoneIndex)].location)
                                            .length();
                const float alphaMul = calcAttenuationAlpha(syncBone, static_cast<float>(distance));
                targetRoot.apply(modifyBones, deltaSimulation * static_cast<double>(alphaMul));
            } else {
                targetRoot.apply(modifyBones, deltaSimulation);
            }
            for (SyncTarget& target : targetRoot.childTargets) {
                if (target.modifyBoneIndex >= 0 &&
                    static_cast<std::size_t>(target.modifyBoneIndex) < modifyBones.size()) {
                    const double distance = (syncBoneLocationSimulation -
                                             modifyBones[static_cast<std::size_t>(target.modifyBoneIndex)].location)
                                                .length();
                    const float alphaMul = calcAttenuationAlpha(syncBone, static_cast<float>(distance));
                    target.apply(modifyBones, deltaSimulation * static_cast<double>(alphaMul));
                } else {
                    target.apply(modifyBones, deltaSimulation);
                }
            }
        }
    }
}

} // namespace KawaiiPhysics
