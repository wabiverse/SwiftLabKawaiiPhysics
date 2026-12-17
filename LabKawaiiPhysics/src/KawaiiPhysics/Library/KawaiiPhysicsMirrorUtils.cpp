#include "KawaiiPhysics/Library/KawaiiPhysicsMirrorUtils.h"

namespace KawaiiPhysics::MirrorUtils {

Vec3 mirrorVector(const Vec3& vector, Axis mirrorAxis) {
    switch (mirrorAxis) {
    case Axis::X:
        return {-vector.x, vector.y, vector.z};
    case Axis::Y:
        return {vector.x, -vector.y, vector.z};
    case Axis::Z:
        return {vector.x, vector.y, -vector.z};
    }
    return vector;
}

Quat mirrorQuat(const Quat& rotation, Axis mirrorAxis) {
    // Reflection conjugation keeps the axis component along the mirror axis
    // and negates the two perpendicular components (with w unchanged).
    switch (mirrorAxis) {
    case Axis::X:
        return {rotation.x, -rotation.y, -rotation.z, rotation.w};
    case Axis::Y:
        return {-rotation.x, rotation.y, -rotation.z, rotation.w};
    case Axis::Z:
        return {-rotation.x, -rotation.y, rotation.z, rotation.w};
    }
    return rotation;
}

Vec3 mirrorOffsetLocation(const Vec3& offsetLocation, const Transform& sourceBoneRefCS,
                          const Transform& targetBoneRefCS, Axis mirrorAxis) {
    const Vec3 sourceOffsetCS = sourceBoneRefCS.transformVector(offsetLocation);
    const Vec3 mirroredOffsetCS = mirrorVector(sourceOffsetCS, mirrorAxis);
    return targetBoneRefCS.inverseTransformVector(mirroredOffsetCS);
}

Quat mirrorOffsetRotation(const Quat& offsetRotation, const Quat& sourceBoneRefCS,
                          const Quat& targetBoneRefCS, Axis mirrorAxis) {
    Quat mirroredOffsetRotation =
        targetBoneRefCS.inverse() * mirrorQuat(sourceBoneRefCS * offsetRotation, mirrorAxis);
    return mirroredOffsetRotation.normalized();
}

void buildComponentSpaceRefTransforms(const SkeletonView& skeleton, std::vector<Transform>& outCSTransforms) {
    const int boneCount = skeleton.boneCount();
    outCSTransforms.resize(static_cast<std::size_t>(boneCount));
    for (int index = 0; index < boneCount; ++index) {
        const BoneIndex boneIndex = static_cast<BoneIndex>(index);
        const Transform local = skeleton.refPoseLocal(boneIndex);
        const BoneIndex parentIndex = skeleton.parent(boneIndex);
        if (parentIndex != kInvalidBone && static_cast<std::size_t>(parentIndex) < outCSTransforms.size()) {
            outCSTransforms[static_cast<std::size_t>(index)] =
                outCSTransforms[static_cast<std::size_t>(parentIndex)] * local;
        } else {
            outCSTransforms[static_cast<std::size_t>(index)] = local;
        }
        outCSTransforms[static_cast<std::size_t>(index)] = outCSTransforms[static_cast<std::size_t>(index)].withNormalizedRotation();
    }
}

void buildComponentSpaceRefRotations(const SkeletonView& skeleton, std::vector<Quat>& outCSRotations) {
    std::vector<Transform> transforms;
    buildComponentSpaceRefTransforms(skeleton, transforms);
    outCSRotations.resize(transforms.size());
    for (std::size_t index = 0; index < transforms.size(); ++index) {
        outCSRotations[index] = transforms[index].rotation;
    }
}

void restoreMirroredPlanarHistory(const std::vector<PlanarLimit>& previousLimits,
                                  std::vector<PlanarLimit>& newLimits) {
    auto matches = [](const PlanarLimit& a, const PlanarLimit& b) {
        return a.sourceType == CollisionSourceType::Mirror && b.sourceType == CollisionSourceType::Mirror &&
               a.drivingBone.name == b.drivingBone.name &&
               a.offsetLocation == b.offsetLocation && a.offsetRotation == b.offsetRotation;
    };
    for (std::size_t newIndex = 0; newIndex < newLimits.size(); ++newIndex) {
        PlanarLimit& newLimit = newLimits[newIndex];
        if (newLimit.sourceType != CollisionSourceType::Mirror) {
            continue;
        }
        newLimit.previousStepPlane = Plane{};
        newLimit.hasPreviousStepPlane = false;
        int matchingOrdinal = 0;
        for (std::size_t earlierIndex = 0; earlierIndex < newIndex; ++earlierIndex) {
            if (matches(newLimits[earlierIndex], newLimit)) {
                ++matchingOrdinal;
            }
        }
        int previousOrdinal = 0;
        for (const PlanarLimit& previous : previousLimits) {
            if (matches(previous, newLimit)) {
                if (previousOrdinal == matchingOrdinal) {
                    newLimit.previousStepPlane = previous.previousStepPlane;
                    newLimit.hasPreviousStepPlane = previous.hasPreviousStepPlane;
                    break;
                }
                ++previousOrdinal;
            }
        }
    }
}

} // namespace KawaiiPhysics::MirrorUtils
