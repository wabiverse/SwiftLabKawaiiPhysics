#include "KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h"

#include <KawaiiPhysics/Integration/Diagnostics.h>

#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"

#include <algorithm>
#include <cmath>

namespace KawaiiPhysics {
namespace {

bool matchesBoneReference(const BoneReference& a, const BoneReference& b) {
    if (!a.name.empty() && !b.name.empty()) {
        return a.name == b.name;
    }
    return a.index != kInvalidBone && a.index == b.index;
}

bool containsBone(const std::vector<BoneReference>& filter, const BoneReference& bone) {
    for (const BoneReference& entry : filter) {
        if (matchesBoneReference(entry, bone)) {
            return true;
        }
    }
    return false;
}

bool filterNamesEqual(const std::vector<std::string>& names, const std::vector<BoneReference>& filter) {
    if (names.size() != filter.size()) {
        return false;
    }
    for (std::size_t index = 0; index < names.size(); ++index) {
        if (names[index] != filter[index].name) {
            return false;
        }
    }
    return true;
}

void copyFilterNames(std::vector<std::string>& outNames, const std::vector<BoneReference>& filter) {
    outNames.clear();
    outNames.reserve(filter.size());
    for (const BoneReference& bone : filter) {
        outNames.push_back(bone.name);
    }
}

} // namespace

void ExternalForce::preApply(ExternalForceContext& context) {
    componentTransform = context.frame.motion.componentToWorld;
    if (supportsRandomForceScaleRange) {
        if (context.frame.services && context.frame.services->random) {
            randomizedForceScale = static_cast<float>(context.frame.services->random->range(
                randomForceScaleRange.min, randomForceScaleRange.max));
        } else if (randomForceScaleRange.min == randomForceScaleRange.max) {
            randomizedForceScale = randomForceScaleRange.min;
        } else {
            randomizedForceScale = 1.0f;
        }
    } else {
        randomizedForceScale = 1.0f;
    }
    refreshBoneFilterCache(context.node);
}

void ExternalForce::postApply(ExternalForceContext& context) {
    (void)context;
    removalRequestedAfterPostApply_ = isOneShot;
}

const ModifyBone& ExternalForce::resolveFilterBone(const ModifyBone& bone,
                                                   const std::vector<ModifyBone>& bones) {
    const ModifyBone* current = &bone;
    for (std::size_t depth = 0; depth < bones.size() && current->dummy; ++depth) {
        const int32_t parentIndex = bones.size() > static_cast<std::size_t>(current->interBoneRealParentIndex) &&
                                            current->interBoneRealParentIndex >= 0
                                        ? current->interBoneRealParentIndex
                                        : (current->bridgeDummy ? -1 : current->parentIndex);
        if (parentIndex < 0 || static_cast<std::size_t>(parentIndex) >= bones.size()) {
            break;
        }
        current = &bones[static_cast<std::size_t>(parentIndex)];
        if (bone.bridgeDummy || current->bridgeDummy) {
            break;
        }
    }
    return *current;
}

void ExternalForce::refreshBoneFilterCache(const PhysicsNode& node) {
    if (applyBoneFilter.empty() && ignoreBoneFilter.empty()) {
        boneFilterCacheValid = false;
        return;
    }

    const std::vector<ModifyBone>& bones = node.modifyBones;
    bool valid = boneFilterCacheValid && boneFilterCacheBoneNames.size() == bones.size() &&
                 boneFilterCacheResolvedIndices.size() == bones.size() &&
                 filterNamesEqual(boneFilterCacheApplyNames, applyBoneFilter) &&
                 filterNamesEqual(boneFilterCacheIgnoreNames, ignoreBoneFilter);

    for (std::size_t index = 0; valid && index < bones.size(); ++index) {
        const ModifyBone& bone = bones[index];
        const std::size_t resolvedIndex =
            static_cast<std::size_t>(&resolveFilterBone(bone, bones) - bones.data());
        valid = boneFilterCacheBoneNames[index] == bone.boneRef.name &&
                boneFilterCacheResolvedIndices[index] == static_cast<int32_t>(resolvedIndex);
    }
    if (valid) {
        return;
    }

    copyFilterNames(boneFilterCacheApplyNames, applyBoneFilter);
    copyFilterNames(boneFilterCacheIgnoreNames, ignoreBoneFilter);
    boneFilterCacheBoneNames.resize(bones.size());
    boneFilterCacheResolvedIndices.resize(bones.size());
    boneFilterCacheResults.assign(bones.size(), 0);
    for (std::size_t index = 0; index < bones.size(); ++index) {
        boneFilterCacheBoneNames[index] = bones[index].boneRef.name;
        const ModifyBone& resolved = resolveFilterBone(bones[index], bones);
        boneFilterCacheResolvedIndices[index] =
            static_cast<int32_t>(&resolved - bones.data());
        boneFilterCacheResults[index] = evaluateBoneFilters(bones[index], bones) ? 1 : 0;
    }
    boneFilterCacheValid = true;
}

bool ExternalForce::evaluateBoneFilters(const ModifyBone& bone) const {
    if (!applyBoneFilter.empty() && !containsBone(applyBoneFilter, bone.boneRef)) {
        return false;
    }
    if (!ignoreBoneFilter.empty() && containsBone(ignoreBoneFilter, bone.boneRef)) {
        return false;
    }
    return true;
}

bool ExternalForce::evaluateBoneFilters(const ModifyBone& bone, const std::vector<ModifyBone>& bones) const {
    return evaluateBoneFilters(resolveFilterBone(bone, bones));
}

bool ExternalForce::canApply(const ModifyBone& bone) const {
    if (applyBoneFilter.empty() && ignoreBoneFilter.empty()) {
        return true;
    }
    if (boneFilterCacheValid && bone.index >= 0 &&
        static_cast<std::size_t>(bone.index) < boneFilterCacheBoneNames.size() &&
        boneFilterCacheBoneNames[static_cast<std::size_t>(bone.index)] == bone.boneRef.name) {
        return boneFilterCacheResults[static_cast<std::size_t>(bone.index)] != 0;
    }
    return evaluateBoneFilters(bone);
}

Vec3 ExternalForce::convertExternalForceToComponentSpace(const ExternalForceContext& context,
                                                         const Vec3& inForce) const {
    if (forceSpace == ExternalForceSpace::WorldSpace) {
        return context.node.convertSimulationSpaceVector(
            context.frame, SimulationSpace::WorldSpace, SimulationSpace::ComponentSpace, inForce);
    }
    return inForce;
}

Vec3 ExternalForce::convertExternalForceToSimulationSpace(const ExternalForceContext& context,
                                                          const Vec3& inForce) const {
    // BoneSpace stays bone-local and is transformed once by BoneTM in apply.
    if (forceSpace == ExternalForceSpace::BoneSpace) {
        return inForce;
    }
    const SimulationSpace from = forceSpace == ExternalForceSpace::WorldSpace
                                     ? SimulationSpace::WorldSpace
                                     : SimulationSpace::ComponentSpace;
    return context.node.convertSimulationSpaceVector(context.frame, from,
                                                     context.node.simulationSpace, inForce);
}

Vec3 ExternalForce::convertComponentVectorToSimulationSpace(const ExternalForceContext& context,
                                                            const Vec3& inForce) const {
    return context.node.convertComponentVectorToSimulationSpace(context.frame, inForce);
}

void ExternalForce::storeConvertedForce(const ExternalForceContext& context, const Vec3& forceInForceSpace) {
    force = forceInForceSpace;
    forceInComponentSpace = convertExternalForceToComponentSpace(context, force);
    forceInSimulationSpace = convertExternalForceToSimulationSpace(context, force);
    forceInSimulationSpaceAtPreApply = forceInSimulationSpace;
    forcePreApplySerial = context.node.getExternalForcePreApplySerial();
}

} // namespace KawaiiPhysics
