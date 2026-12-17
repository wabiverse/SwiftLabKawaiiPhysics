#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"

#include <algorithm>
#include <functional>

namespace KawaiiPhysics {
namespace {

bool boneReferenceMatches(const BoneReference& a, const BoneReference& b) {
    if (!a.name.empty() && !b.name.empty()) {
        return a.name == b.name;
    }
    return a.index != kInvalidBone && a.index == b.index;
}

bool isExcluded(const BoneReference& bone, const std::vector<BoneReference>& excludes) {
    for (const BoneReference& exclude : excludes) {
        if (boneReferenceMatches(exclude, bone)) {
            return true;
        }
    }
    return false;
}

} // namespace

void PhysicsNode::initializeBoneReferences(const SkeletonView& skeleton) {
    auto initialize = [&skeleton](BoneReference& reference) {
        if (!reference.name.empty() || reference.index != kInvalidBone) {
            if (!reference.name.empty()) {
                reference.index = skeleton.findBone(reference.name);
            } else {
                reference.name = std::string(skeleton.boneName(reference.index));
            }
        }
    };
    initialize(rootBone);
    for (BoneReference& exclude : excludeBones) {
        initialize(exclude);
    }
    for (RootBoneSetting& setting : additionalRootBones) {
        initialize(setting.rootBone);
        for (BoneReference& exclude : setting.overrideExcludeBones) {
            initialize(exclude);
        }
    }
    initialize(simulationBaseBone);
    for (SyncBone& syncBone : syncBones) {
        initialize(syncBone.bone);
        for (SyncTargetRoot& targetRoot : syncBone.targetRoots) {
            initialize(targetRoot.bone);
        }
    }
    for (ModifyBoneConstraint& constraint : boneConstraints) {
        initialize(constraint.bone1);
        initialize(constraint.bone2);
    }
    for (ModifyBoneConstraint& constraint : boneConstraintsData) {
        initialize(constraint.bone1);
        initialize(constraint.bone2);
    }
    auto initializeLimits = [&initialize](auto& limits) {
        for (auto& limit : limits) {
            initialize(limit.drivingBone);
        }
    };
    initializeLimits(sphericalLimits);
    initializeLimits(capsuleLimits);
    initializeLimits(taperedCapsuleLimits);
    initializeLimits(boxLimits);
    initializeLimits(planarLimits);
    initializeLimits(convexLimits);
}

void PhysicsNode::initModifyBones(const EvaluationContext& context) {
    modifyBones.clear();
    if (!context.skeleton || context.skeleton->boneCount() <= 0) {
        return;
    }
    const SkeletonView& skeleton = *context.skeleton;

    auto getPoseComponentTransform = [&](BoneIndex boneIndex) -> Transform {
        if (context.pose) {
            return context.pose->getComponentSpace(boneIndex);
        }
        return Transform::identity();
    };

    std::function<int32_t(BoneIndex, int32_t, const std::vector<BoneReference>&)> addBone =
        [&](BoneIndex boneIndex, int32_t parentModifyIndex, const std::vector<BoneReference>& excludes) -> int32_t {
        if (boneIndex < 0 || boneIndex >= skeleton.boneCount()) {
            return -1;
        }
        BoneReference boneRef;
        boneRef.name = std::string(skeleton.boneName(boneIndex));
        boneRef.index = boneIndex;
        if (isExcluded(boneRef, excludes)) {
            return -1;
        }
        const int32_t modifyIndex = static_cast<int32_t>(modifyBones.size());
        ModifyBone bone;
        bone.boneRef = boneRef;
        bone.index = modifyIndex;
        bone.parentIndex = parentModifyIndex;

        const Transform componentTransform = getPoseComponentTransform(boneIndex);
        const Transform simTransform = convertSimulationSpaceTransform(
            context, SimulationSpace::ComponentSpace, simulationSpace, componentTransform);
        bone.location = simTransform.translation;
        bone.prevLocation = bone.location;
        bone.poseLocation = bone.location;
        bone.prevRotation = simTransform.rotation;
        bone.poseRotation = simTransform.rotation;
        bone.poseScale = simTransform.scale;
        bone.boneLength = (parentModifyIndex < 0) ? 0.0f
                                                   : static_cast<float>(skeleton.refPoseLocal(boneIndex).translation.length());
        modifyBones.push_back(bone);

        for (BoneIndex child = 0; child < skeleton.boneCount(); ++child) {
            if (skeleton.parent(child) == boneIndex) {
                const int32_t childModifyIndex = addBone(child, modifyIndex, excludes);
                if (childModifyIndex >= 0) {
                    modifyBones[static_cast<std::size_t>(modifyIndex)].childIndices.push_back(childModifyIndex);
                }
            }
        }
        return modifyIndex;
    };

    if (rootBone.index != kInvalidBone) {
        addBone(rootBone.index, -1, excludeBones);
    }
    for (const RootBoneSetting& setting : additionalRootBones) {
        if (setting.rootBone.index != kInvalidBone) {
            addBone(setting.rootBone.index, -1,
                    setting.useOverrideExcludeBones ? setting.overrideExcludeBones : excludeBones);
        }
    }

    // Compute cumulative lengths and normalize length rate from root.
    std::function<void(int32_t, float, float&)> calcLength = [&](int32_t boneIndex, float parentLength, float& maxLength) {
        if (boneIndex < 0 || static_cast<std::size_t>(boneIndex) >= modifyBones.size()) {
            return;
        }
        ModifyBone& bone = modifyBones[static_cast<std::size_t>(boneIndex)];
        if (bone.parentIndex < 0) {
            bone.lengthFromRoot = 0.0f;
            bone.boneLength = 0.0f;
        } else {
            bone.lengthFromRoot = parentLength + bone.boneLength;
        }
        maxLength = std::max(maxLength, bone.lengthFromRoot);
        for (const int32_t childIndex : bone.childIndices) {
            calcLength(childIndex, bone.lengthFromRoot, maxLength);
        }
    };
    float maxLength = 0.0f;
    for (ModifyBone& bone : modifyBones) {
        if (bone.parentIndex < 0) {
            calcLength(bone.index, 0.0f, maxLength);
        }
    }
    for (ModifyBone& bone : modifyBones) {
        bone.lengthRateFromRoot = maxLength > 0.0f ? bone.lengthFromRoot / maxLength : 0.0f;
    }
    resolveSkipSimulateFlags();
}

void PhysicsNode::updateModifyBonesPoseTransform(const EvaluationContext& context) {
    if (!context.skeleton || !context.pose) {
        return;
    }
    for (ModifyBone& bone : modifyBones) {
        bone.physicsSettings = physicsSettings;
        if (bone.dummy || bone.boneRef.index == kInvalidBone) {
            continue;
        }
        const Transform componentTransform = context.pose->getComponentSpace(bone.boneRef.index);
        const Transform simTransform = convertSimulationSpaceTransform(
            context, SimulationSpace::ComponentSpace, simulationSpace, componentTransform);
        bone.poseLocation = simTransform.translation;
        bone.poseRotation = simTransform.rotation;
        bone.poseScale = simTransform.scale;
    }
}

void PhysicsNode::resolveSkipSimulateFlags() {
    for (ModifyBone& bone : modifyBones) {
        if (bone.bridgeDummy) {
            bone.skipSimulate = false;
            continue;
        }
        if (bone.boneRef.index < 0 && !bone.dummy) {
            bone.skipSimulate = true;
            continue;
        }
        if (bone.parentIndex < 0) {
            bone.skipSimulate = true;
            continue;
        }
        bone.skipSimulate = false;
    }
}

bool PhysicsNode::isAngleLimitTargetBone(const ModifyBone& bone) const {
    return !bone.skipSimulate && !bone.bridgeDummy && !(boneSubdivisionCollisionOnly && bone.interBoneDummy);
}

int32_t PhysicsNode::getAngleLimitParentIndex(const ModifyBone& bone) const {
    const int32_t parent = bone.parentIndex;
    if (boneSubdivisionCollisionOnly && parent >= 0 && static_cast<std::size_t>(parent) < modifyBones.size() &&
        modifyBones[static_cast<std::size_t>(parent)].interBoneDummy) {
        return modifyBones[static_cast<std::size_t>(parent)].interBoneRealParentIndex;
    }
    return parent;
}

} // namespace KawaiiPhysics
