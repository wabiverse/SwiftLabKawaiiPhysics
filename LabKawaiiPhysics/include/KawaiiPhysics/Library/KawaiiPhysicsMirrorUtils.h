#pragma once

#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsCollisionLimits.h>

#include <functional>
#include <vector>

namespace KawaiiPhysics::MirrorUtils {

Vec3 mirrorVector(const Vec3& vector, Axis mirrorAxis);
Quat mirrorQuat(const Quat& rotation, Axis mirrorAxis);

Vec3 mirrorOffsetLocation(const Vec3& offsetLocation, const Transform& sourceBoneRefCS,
                          const Transform& targetBoneRefCS, Axis mirrorAxis);
Quat mirrorOffsetRotation(const Quat& offsetRotation, const Quat& sourceBoneRefCS,
                          const Quat& targetBoneRefCS, Axis mirrorAxis);

void buildComponentSpaceRefTransforms(const SkeletonView& skeleton, std::vector<Transform>& outCSTransforms);
void buildComponentSpaceRefRotations(const SkeletonView& skeleton, std::vector<Quat>& outCSRotations);
void restoreMirroredPlanarHistory(const std::vector<PlanarLimit>& previousLimits,
                                  std::vector<PlanarLimit>& newLimits);

template <typename TLimit>
void appendMirroredLimits(const std::vector<TLimit>& sourceLimits,
                          const std::vector<TLimit>& existingA,
                          const std::vector<TLimit>& existingB,
                          bool skipExisting,
                          const std::function<BoneReference(const BoneReference&)>& resolveMirrorBone,
                          const std::vector<Transform>& csRefTransforms,
                          Axis mirrorAxis,
                          std::vector<TLimit>& outNewLimits) {
    auto hasExistingNonMirrorLimit = [](const std::vector<TLimit>& existingLimits, const std::string& targetBoneName) {
        for (const TLimit& existing : existingLimits) {
            if (existing.sourceType != CollisionSourceType::Mirror && existing.drivingBone.name == targetBoneName) {
                return true;
            }
        }
        return false;
    };

    for (const TLimit& source : sourceLimits) {
        const BoneReference targetBone = resolveMirrorBone(source.drivingBone);
        if (targetBone.name.empty()) {
            continue;
        }
        if (skipExisting && (hasExistingNonMirrorLimit(existingA, targetBone.name) ||
                             hasExistingNonMirrorLimit(existingB, targetBone.name))) {
            continue;
        }
        if (source.drivingBone.index < 0 || targetBone.index < 0 ||
            static_cast<std::size_t>(source.drivingBone.index) >= csRefTransforms.size() ||
            static_cast<std::size_t>(targetBone.index) >= csRefTransforms.size()) {
            continue;
        }

        TLimit newLimit = source;
        newLimit.drivingBone = targetBone;
        newLimit.sourceType = CollisionSourceType::Mirror;
        newLimit.offsetLocation = mirrorOffsetLocation(
            source.offsetLocation, csRefTransforms[static_cast<std::size_t>(source.drivingBone.index)],
            csRefTransforms[static_cast<std::size_t>(targetBone.index)], mirrorAxis);
        newLimit.offsetRotation = mirrorOffsetRotation(
            source.offsetRotation, csRefTransforms[static_cast<std::size_t>(source.drivingBone.index)].rotation,
            csRefTransforms[static_cast<std::size_t>(targetBone.index)].rotation, mirrorAxis);
        outNewLimits.push_back(newLimit);
    }
}

} // namespace KawaiiPhysics::MirrorUtils
