#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"

#include <KawaiiPhysics/Integration/CollisionWorld.h>

#include "KawaiiPhysics/Library/KawaiiPhysicsAngleLimit.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>

namespace KawaiiPhysics {
namespace {

double planeDot(const Plane& plane, const Vec3& point) {
    return plane.normal.dot(point) - plane.w;
}

Plane makePlane(const Vec3& point, const Vec3& normal) {
    return Plane(normal, normal.dot(point));
}

Vec3 projectPointOnPlane(const Vec3& point, const Plane& plane) {
    return point - plane.normal * planeDot(plane, point);
}

bool segmentPlaneIntersection(const Vec3& start, const Vec3& end, const Plane& plane, Vec3& outPoint) {
    const double d1 = planeDot(plane, start);
    const double d2 = planeDot(plane, end);
    if ((d1 > 0.0 && d2 > 0.0) || (d1 < 0.0 && d2 < 0.0) || std::fabs(d1 - d2) <= kSmallNumber) {
        return false;
    }
    const double alpha = d1 / (d1 - d2);
    outPoint = start + (end - start) * alpha;
    return true;
}

Vec3 closestPointOnSegment(const Vec3& point, const Vec3& start, const Vec3& end) {
    const Vec3 segment = end - start;
    const double lengthSq = segment.lengthSquared();
    if (lengthSq <= static_cast<double>(kSmallNumber)) {
        return start;
    }
    const double t = clamp((point - start).dot(segment) / lengthSq, 0.0, 1.0);
    return start + segment * t;
}

bool sphereIntersectsBox(const Vec3& center, double radius, const Box& box) {
    const Vec3 closest{
        clamp(center.x, box.min.x, box.max.x),
        clamp(center.y, box.min.y, box.max.y),
        clamp(center.z, box.min.z, box.max.z),
    };
    return (center - closest).lengthSquared() <= radius * radius;
}

Vec3 absVector(const Vec3& value) {
    return {std::fabs(value.x), std::fabs(value.y), std::fabs(value.z)};
}

} // namespace

void PhysicsNode::updateLimitTransforms(const EvaluationContext& context) {
    auto findModifyBoneIndex = [this](const BoneReference& reference) -> int32_t {
        for (const ModifyBone& bone : modifyBones) {
            if ((reference.index != kInvalidBone && bone.boneRef.index == reference.index) ||
                (!reference.name.empty() && bone.boneRef.name == reference.name)) {
                return bone.index;
            }
        }
        return -1;
    };

    auto updateLimits = [&](auto& limits) {
        for (auto& limit : limits) {
            if (limit.drivingBone.name.empty() && limit.drivingBone.index == kInvalidBone) {
                if constexpr (std::is_same_v<std::decay_t<decltype(limit)>, PlanarLimit>) {
                    Transform offsetTransform;
                    offsetTransform.translation = limit.offsetLocation;
                    offsetTransform.rotation = limit.offsetRotation;
                    const Transform simTransform = convertSimulationSpaceTransform(
                        context, SimulationSpace::ComponentSpace, simulationSpace, offsetTransform);
                    limit.location = simTransform.translation;
                    limit.rotation = simTransform.rotation.normalized();
                    const Vec3 normal = limit.rotation.axisZ();
                    limit.cachedNormal = normal;
                    limit.plane = makePlane(limit.location, normal);
                }
                limit.enabled = true;
                continue;
            }
            const int32_t modifyBoneIndex = findModifyBoneIndex(limit.drivingBone);
            if (modifyBoneIndex < 0 || static_cast<std::size_t>(modifyBoneIndex) >= modifyBones.size()) {
                limit.enabled = false;
                continue;
            }
            const ModifyBone& bone = modifyBones[static_cast<std::size_t>(modifyBoneIndex)];
            limit.location = bone.poseLocation + bone.poseRotation.rotateVector(limit.offsetLocation);
            limit.rotation = (bone.poseRotation * limit.offsetRotation).normalized();
            limit.enabled = true;
            if constexpr (std::is_same_v<std::decay_t<decltype(limit)>, PlanarLimit>) {
                const Vec3 normal = limit.rotation.axisZ();
                limit.cachedNormal = normal;
                limit.plane = makePlane(limit.location, normal);
            }
        }
    };

    updateLimits(sphericalLimits);
    updateLimits(capsuleLimits);
    updateLimits(taperedCapsuleLimits);
    updateLimits(boxLimits);
    updateLimits(planarLimits);
    updateLimits(convexLimits);
}

void PhysicsNode::prepareCollisionShapeCaches() {
    auto update = [](auto& limits) {
        for (auto& limit : limits) {
            if (limit.enabled) {
                limit.updateRuntimeCache();
            }
        }
    };
    update(sphericalLimits);
    update(capsuleLimits);
    update(taperedCapsuleLimits);
    update(boxLimits);
    update(planarLimits);
    update(convexLimits);
    if (useSharedCollision) {
        update(sharedSphericalLimits);
        update(sharedCapsuleLimits);
        update(sharedTaperedCapsuleLimits);
        update(sharedBoxLimits);
        update(sharedPlanarLimits);
    }
}

void PhysicsNode::capturePlanarCollisionStep() {
    for (PlanarLimit& limit : planarLimits) {
        limit.previousStepPlane = limit.plane;
        limit.hasPreviousStepPlane = limit.enabled;
    }
}

void PhysicsNode::adjustBySphericalCollision(ModifyBone& bone, std::vector<SphericalLimit>& limits) {
    for (SphericalLimit& sphere : limits) {
        if (!sphere.enabled || sphere.radius <= 0.0f) {
            continue;
        }
        if (sphere.limitType == SphericalLimitType::Outer) {
            const double limitDistance = static_cast<double>(sphere.radius) + bone.physicsSettings.radius;
            const Vec3 delta = bone.location - sphere.location;
            const double distSq = delta.lengthSquared();
            if (distSq > limitDistance * limitDistance) {
                continue;
            }
            const double dist = std::sqrt(distSq);
            if (dist > static_cast<double>(kKindaSmallNumber)) {
                bone.location += delta * ((limitDistance - dist) / dist);
            }
        } else {
            const double limitDistance = std::max(static_cast<double>(sphere.radius) - bone.physicsSettings.radius, 0.0);
            const Vec3 delta = bone.location - sphere.location;
            const double distSq = delta.lengthSquared();
            if (distSq < limitDistance * limitDistance) {
                continue;
            }
            const double dist = std::sqrt(distSq);
            bone.location = dist > static_cast<double>(kKindaSmallNumber)
                                ? sphere.location + delta * (limitDistance / dist)
                                : sphere.location;
        }
    }
}

void PhysicsNode::adjustByCapsuleCollision(ModifyBone& bone, std::vector<CapsuleLimit>& limits) {
    for (CapsuleLimit& capsule : limits) {
        if (!capsule.enabled || capsule.radius <= 0.0f || capsule.length <= 0.0f) {
            continue;
        }
        const Vec3& start = capsule.cachedStartPoint;
        const Vec3& end = capsule.cachedEndPoint;
        const Vec3 closest = closestPointOnSegment(bone.location, start, end);
        const double limitDistance = bone.physicsSettings.radius + capsule.radius;
        const Vec3 delta = bone.location - closest;
        if (delta.lengthSquared() < limitDistance * limitDistance) {
            Vec3 pushDir = delta.safeNormalized(Vec3::zero());
            if (pushDir.isNearlyZero()) {
                pushDir = capsule.cachedFallbackPushDir;
            }
            bone.location = closest + pushDir * limitDistance;
        }
    }
}

void PhysicsNode::adjustByTaperedCapsuleCollision(ModifyBone& bone, std::vector<TaperedCapsuleLimit>& limits) {
    for (TaperedCapsuleLimit& tapered : limits) {
        if (!tapered.enabled) {
            continue;
        }
        const float radius0 = tapered.clampedRadius0();
        const float radius1 = tapered.clampedRadius1();
        if (radius0 <= 0.0f && radius1 <= 0.0f) {
            continue;
        }
        Vec3 closestPoint = tapered.location;
        double taperedRadius = tapered.fallbackSphereRadius();
        if (tapered.usesSphereFallback()) {
            closestPoint = tapered.fallbackSphereCenter();
        } else {
            const Vec3 start = tapered.cachedStartPoint;
            const Vec3 segment = tapered.cachedSegment;
            const double denominator = tapered.cachedSegmentSizeSq;
            const double t = denominator > static_cast<double>(kSmallNumber)
                                 ? clamp((bone.location - start).dot(segment) / denominator, 0.0, 1.0)
                                 : 0.0;
            closestPoint = start + segment * t;
            taperedRadius = lerp(static_cast<double>(radius0), static_cast<double>(radius1), t);
        }
        const double limitDistance = bone.physicsSettings.radius + taperedRadius;
        const Vec3 delta = bone.location - closestPoint;
        if (delta.lengthSquared() < limitDistance * limitDistance) {
            Vec3 pushDir = delta.safeNormalized(Vec3::zero());
            if (pushDir.isNearlyZero()) {
                pushDir = tapered.cachedFallbackPushDir;
            }
            bone.location = closestPoint + pushDir * limitDistance;
        }
    }
}

void PhysicsNode::adjustByBoxCollision(ModifyBone& bone, std::vector<BoxLimit>& limits) {
    for (BoxLimit& box : limits) {
        if (!box.enabled) {
            continue;
        }
        const Transform& boxTransform = box.cachedBoxTransform;
        const double sphereRadius = bone.physicsSettings.radius;
        const Vec3 localCenter = boxTransform.inverseTransformPosition(bone.location);
        const Box& localBox = box.cachedLocalBox;
        if (!sphereIntersectsBox(localCenter, sphereRadius, localBox)) {
            continue;
        }

        Vec3 closestPoint{
            clamp(localCenter.x, localBox.min.x, localBox.max.x),
            clamp(localCenter.y, localBox.min.y, localBox.max.y),
            clamp(localCenter.z, localBox.min.z, localBox.max.z),
        };
        const Vec3 pushOutVector = localCenter - closestPoint;
        const double distance = pushOutVector.length();
        const bool centerInsideOrOnBox = localBox.isValid() == false ? false : (distance <= static_cast<double>(kKindaSmallNumber) ||
            (localCenter.x >= localBox.min.x && localCenter.x <= localBox.max.x &&
             localCenter.y >= localBox.min.y && localCenter.y <= localBox.max.y &&
             localCenter.z >= localBox.min.z && localCenter.z <= localBox.max.z));
        if (centerInsideOrOnBox) {
            const Vec3 penetration = localBox.max - absVector(localCenter);
            int axis = 0;
            if (penetration.x <= penetration.y && penetration.x <= penetration.z) {
                axis = 0;
            } else if (penetration.y <= penetration.z) {
                axis = 1;
            } else {
                axis = 2;
            }
            const double sign = localCenter[axis] >= 0.0 ? 1.0 : -1.0;
            Vec3 newLocalCenter = localCenter;
            newLocalCenter[axis] = sign * (localBox.max[axis] + sphereRadius);
            bone.location = boxTransform.transformPosition(newLocalCenter);
            continue;
        }

        if (distance < sphereRadius) {
            const Vec3 pushOutDirection = pushOutVector.safeNormalized(Vec3::zero());
            const Vec3 newLocalCenter = closestPoint + pushOutDirection * sphereRadius;
            bone.location = boxTransform.transformPosition(newLocalCenter);
        }
    }
}

void PhysicsNode::adjustByConvexCollision(ModifyBone& bone, std::vector<ConvexLimit>& limits) {
    for (ConvexLimit& limit : limits) {
        if (!limit.enabled || limit.localPlanes.empty()) {
            continue;
        }
        const double sphereRadius = bone.physicsSettings.radius;
        const Transform& convexTransform = limit.cachedConvexTransform;
        const Vec3 localCenter = convexTransform.inverseTransformPosition(bone.location);
        if (!sphereIntersectsBox(localCenter, sphereRadius, limit.localBounds)) {
            continue;
        }
        double maxDistance = -std::numeric_limits<double>::lowest();
        Vec3 bestNormal{};
        for (const Plane& plane : limit.localPlanes) {
            const double distance = planeDot(plane, localCenter);
            if (distance > maxDistance) {
                maxDistance = distance;
                bestNormal = plane.normal;
            }
        }
        if (maxDistance < sphereRadius) {
            bone.location = convexTransform.transformPosition(
                localCenter + bestNormal * (sphereRadius - maxDistance));
        }
    }
}

void PhysicsNode::adjustByPlanarCollision(ModifyBone& bone, std::vector<PlanarLimit>& limits, bool onlyOvertake) {
    for (PlanarLimit& planar : limits) {
        if (!planar.enabled) {
            continue;
        }
        const bool overtaken = simulationSpace == SimulationSpace::WorldSpace &&
                               planar.hasPreviousStepPlane &&
                               planeDot(planar.previousStepPlane, bone.prevLocation) > 0.0 &&
                               planeDot(planar.plane, bone.location) < 0.0;
        if (onlyOvertake && !overtaken) {
            continue;
        }
        const Vec3 pointOnPlane = projectPointOnPlane(bone.location, planar.plane);
        const double distSq = (bone.location - pointOnPlane).lengthSquared();
        const double radius = bone.physicsSettings.radius;
        Vec3 intersection{};
        if (onlyOvertake || distSq < radius * radius ||
            segmentPlaneIntersection(bone.location, bone.prevLocation, planar.plane, intersection) ||
            overtaken) {
            bone.location = pointOnPlane + planar.cachedNormal * radius;
        }
    }
}

void PhysicsNode::adjustByAngleLimit(ModifyBone& bone, const ModifyBone& parentBone) {
    if (bone.physicsSettings.limitAngleMode == LimitAngleMode::PerAxis) {
        adjustByPerAxisAngleLimit(bone, parentBone);
        return;
    }
    if (bone.physicsSettings.limitAngle == 0.0f) {
        return;
    }
    const Vec3 boneOffset = bone.location - parentBone.location;
    const Vec3 boneDir = boneOffset.safeNormalized(Vec3::zero());
    const Vec3 poseDir = (bone.poseLocation - parentBone.poseLocation).safeNormalized(Vec3::zero());
    if (boneDir.isNearlyZero() || poseDir.isNearlyZero()) {
        return;
    }
    const Vec3 axis = poseDir.cross(boneDir);
    const double angle = std::atan2(axis.length(), poseDir.dot(boneDir));
    const double angleOverLimit = radiansToDegrees(angle) - bone.physicsSettings.limitAngle;
    if (angleOverLimit > 0.0) {
        Vec3 rotationAxis = axis.safeNormalized(Vec3::zero());
        if (rotationAxis.isNearlyZero()) {
            rotationAxis = parentBone.poseRotation.axisX();
        }
        const Vec3 clampedDirection =
            Quat::fromAxisAngle(rotationAxis, degreesToRadians(-angleOverLimit)).rotateVector(boneDir);
        bone.location = clampedDirection * boneOffset.length() + parentBone.location;
    }
}

void PhysicsNode::adjustByPerAxisAngleLimit(ModifyBone& bone, const ModifyBone& parentBone) {
    const Vec3 boneOffset = bone.location - parentBone.location;
    const Vec3 boneDirection = boneOffset.safeNormalized(Vec3::zero());
    const Vec3 poseDirection = (bone.poseLocation - parentBone.poseLocation).safeNormalized(Vec3::zero());
    if (boneDirection.isNearlyZero() || poseDirection.isNearlyZero()) {
        return;
    }
    const AngleLimit::SwingFrame frame =
        AngleLimit::makeSwingFrame(parentBone.poseRotation, boneForwardAxis, poseDirection);
    const AngleLimit::SwingLimit limit =
        AngleLimit::makeSwingLimit(bone.physicsSettings.perAxisLimitAngle, boneForwardAxis);
    Vec3 clampedDirection = boneDirection;
    if (AngleLimit::clampDirection(frame, poseDirection, limit, clampedDirection)) {
        bone.location = parentBone.location + clampedDirection * boneOffset.length();
    }
}

void PhysicsNode::adjustByPlanarConstraint(ModifyBone& bone, const ModifyBone& parentBone) {
    if (planarConstraint == PlanarConstraint::None) {
        return;
    }
    Vec3 normal{};
    switch (planarConstraint) {
    case PlanarConstraint::X:
        normal = parentBone.poseRotation.axisX();
        break;
    case PlanarConstraint::Y:
        normal = parentBone.poseRotation.axisY();
        break;
    case PlanarConstraint::Z:
        normal = parentBone.poseRotation.axisZ();
        break;
    case PlanarConstraint::None:
        return;
    }
    const Plane plane = makePlane(parentBone.location, normal);
    bone.location = projectPointOnPlane(bone.location, plane);
}

void PhysicsNode::restoreBoneLengthsAndLimits() {
    for (ModifyBone& bone : modifyBones) {
        if (!isAngleLimitTargetBone(bone)) {
            continue;
        }
        const int32_t parentIndex = getAngleLimitParentIndex(bone);
        if (parentIndex < 0 || static_cast<std::size_t>(parentIndex) >= modifyBones.size()) {
            continue;
        }
        const ModifyBone& parentBone = modifyBones[static_cast<std::size_t>(parentIndex)];
        adjustByAngleLimit(bone, parentBone);
        adjustByPlanarConstraint(bone, parentBone);
        const double boneLength = (bone.poseLocation - parentBone.poseLocation).length();
        const Vec3 direction = (bone.location - parentBone.location).safeNormalized(Vec3::zero());
        if (!direction.isNearlyZero()) {
            bone.location = direction * boneLength + parentBone.location;
        }
    }
}

void PhysicsNode::applyBoneConstraintsData(const BoneConstraintsData& data) {
    boneConstraintsData = data.generateBoneConstraints();
    for (ModifyBoneConstraint& constraint : boneConstraintsData) {
        if (cachedSkeleton && !constraint.bone1.name.empty()) {
            constraint.bone1.index = cachedSkeleton->findBone(constraint.bone1.name);
        }
        if (cachedSkeleton && !constraint.bone2.name.empty()) {
            constraint.bone2.index = cachedSkeleton->findBone(constraint.bone2.name);
        }
    }
}

void PhysicsNode::applyLimitsData(const SharedCollisionData& data) {
    sphericalLimits = data.sphericalLimits;
    capsuleLimits = data.capsuleLimits;
    taperedCapsuleLimits = data.taperedCapsuleLimits;
    boxLimits = data.boxLimits;
    planarLimits = data.planarLimits;
    convexLimits = data.convexLimits;
    if (cachedSkeleton) {
        initializeBoneReferences(*cachedSkeleton);
    }
}

void PhysicsNode::initBoneConstraints() {
    mergedBoneConstraints.clear();
    auto resolveIndex = [this](const BoneReference& reference) -> int32_t {
        for (const ModifyBone& bone : modifyBones) {
            if ((reference.index != kInvalidBone && bone.boneRef.index == reference.index) ||
                (!reference.name.empty() && bone.boneRef.name == reference.name)) {
                return bone.index;
            }
        }
        return -1;
    };
    auto appendConstraint = [&](const ModifyBoneConstraint& source) {
        ModifyBoneConstraint constraint = source;
        constraint.modifyBoneIndex1 = resolveIndex(constraint.bone1);
        constraint.modifyBoneIndex2 = resolveIndex(constraint.bone2);
        if (constraint.modifyBoneIndex1 < 0 || constraint.modifyBoneIndex2 < 0 ||
            constraint.modifyBoneIndex1 == constraint.modifyBoneIndex2) {
            return;
        }
        const std::size_t index1 = static_cast<std::size_t>(constraint.modifyBoneIndex1);
        const std::size_t index2 = static_cast<std::size_t>(constraint.modifyBoneIndex2);
        constraint.length = static_cast<float>((modifyBones[index1].poseLocation - modifyBones[index2].poseLocation).length());
        if (constraint.length <= kKindaSmallNumber) {
            constraint.length = static_cast<float>((modifyBones[index1].location - modifyBones[index2].location).length());
        }
        constraint.lambda = 0.0f;
        if (constraint.length > 0.0f) {
            mergedBoneConstraints.push_back(constraint);
        }
    };
    for (const ModifyBoneConstraint& constraint : boneConstraints) {
        appendConstraint(constraint);
    }
    for (const ModifyBoneConstraint& constraint : boneConstraintsData) {
        appendConstraint(constraint);
    }
}

void PhysicsNode::adjustByBoneConstraints() {
    static constexpr double complianceValues[] = {
        0.00000000004, 0.00000000016, 0.000000001, 0.000000002,
        0.0000001,     0.00002,       0.0001,
    };
    for (ModifyBoneConstraint& constraint : mergedBoneConstraints) {
        if (!constraint.isValid() || constraint.modifyBoneIndex1 < 0 || constraint.modifyBoneIndex2 < 0 ||
            static_cast<std::size_t>(constraint.modifyBoneIndex1) >= modifyBones.size() ||
            static_cast<std::size_t>(constraint.modifyBoneIndex2) >= modifyBones.size()) {
            continue;
        }
        ModifyBone& bone1 = modifyBones[static_cast<std::size_t>(constraint.modifyBoneIndex1)];
        ModifyBone& bone2 = modifyBones[static_cast<std::size_t>(constraint.modifyBoneIndex2)];
        const ComplianceType complianceType = constraint.overrideCompliance ? constraint.complianceType
                                                                            : globalComplianceType;
        Vec3 delta = bone2.location - bone1.location;
        const double deltaLength = delta.length();
        if (deltaLength <= kSmallNumber) {
            continue;
        }
        const int complianceIndex = clamp(static_cast<int>(complianceType), 0, 6);
        double compliance = complianceValues[complianceIndex];
        const double stepDt = std::max(stepDeltaTime, static_cast<double>(kKindaSmallNumber));
        compliance /= stepDt * stepDt;
        const double constraintError = deltaLength - static_cast<double>(constraint.length);
        const double deltaLambda = (constraintError - compliance * static_cast<double>(constraint.lambda)) /
                                   (2.0 + compliance);
        delta = delta * (deltaLambda / deltaLength);
        bone1.location += delta;
        bone2.location -= delta;
        constraint.lambda += static_cast<float>(deltaLambda);
    }
}

void PhysicsNode::updateSharedCollisionLimits(const EvaluationContext& context) {
    sharedSphericalLimits.clear();
    sharedCapsuleLimits.clear();
    sharedTaperedCapsuleLimits.clear();
    sharedBoxLimits.clear();
    sharedPlanarLimits.clear();
    if (!useSharedCollision || !context.services || !context.services->sharedCollision) {
        return;
    }
    SharedCollisionData merged;
    if (!context.services->sharedCollision->readMergedCollision(sharedCollisionGroup, merged)) {
        return;
    }

    auto convertLimits = [&](const auto& source, auto& destination, CollisionLimitType limitType) {
        destination.reserve(source.size());
        for (auto limit : source) {
            Transform worldTransform;
            worldTransform.translation = limit.location;
            worldTransform.rotation = limit.rotation;
            const Transform simTransform = convertSimulationSpaceTransform(
                context, SimulationSpace::WorldSpace, simulationSpace, worldTransform);
            limit.location = simTransform.translation;
            limit.rotation = simTransform.rotation;
            limit.enabled = true;
            limit.sourceType = CollisionSourceType::Shared;
            if constexpr (std::is_same_v<std::decay_t<decltype(limit)>, PlanarLimit>) {
                const Vec3 normal = limit.rotation.axisZ();
                limit.cachedNormal = normal;
                limit.plane = makePlane(limit.location, normal);
            }
            (void)limitType;
            destination.push_back(limit);
        }
    };
    convertLimits(merged.sphericalLimits, sharedSphericalLimits, CollisionLimitType::Spherical);
    convertLimits(merged.capsuleLimits, sharedCapsuleLimits, CollisionLimitType::Capsule);
    convertLimits(merged.taperedCapsuleLimits, sharedTaperedCapsuleLimits, CollisionLimitType::TaperedCapsule);
    convertLimits(merged.boxLimits, sharedBoxLimits, CollisionLimitType::Box);
    convertLimits(merged.planarLimits, sharedPlanarLimits, CollisionLimitType::Planar);
}

void PhysicsNode::applyGroundCollision(const EvaluationContext& context) {
    if (!useSimpleWorldCollision || !simpleWorldCollisionGroundCollision || !hasGroundSample ||
        !groundHit.hit || groundHit.noGround) {
        return;
    }
    const Vec3 groundWorldPoint = groundHit.location;
    const Vec3 groundWorldNormal = groundHit.normal.safeNormalized(Vec3::axisZ());
    const Vec3 groundSimPoint = convertSimulationSpaceLocation(
        context, SimulationSpace::WorldSpace, simulationSpace, groundWorldPoint);
    const Vec3 groundSimNormal = convertSimulationSpaceVector(
        context, SimulationSpace::WorldSpace, simulationSpace, groundWorldNormal).safeNormalized(Vec3::axisZ());

    for (ModifyBone& bone : modifyBones) {
        if (bone.skipSimulate) {
            continue;
        }
        const double signedDistance = groundSimNormal.dot(bone.location - groundSimPoint);
        const double radius = bone.physicsSettings.radius;
        if (signedDistance < radius) {
            bone.location += groundSimNormal * (radius - signedDistance);
        }
    }
}

void PhysicsNode::adjustByWorldCollision(const EvaluationContext& context, ModifyBone& bone) {
    if (!allowWorldCollision || !context.services || !context.services->collisionWorld) {
        return;
    }
    if (bone.physicsSettings.radius <= kKindaSmallNumber) {
        return;
    }
    const Vec3 startWorld = convertSimulationSpaceLocation(
        context, simulationSpace, SimulationSpace::WorldSpace, bone.prevLocation);
    const Vec3 endWorld = convertSimulationSpaceLocation(
        context, simulationSpace, SimulationSpace::WorldSpace, bone.location);
    SphereSweepQuery query;
    query.start = startWorld;
    query.end = endWorld;
    query.radius = bone.physicsSettings.radius;
    query.filter.ignoreBones = ignoreBones;
    query.filter.ignoreBonePrefixes = ignoreBoneNamePrefix;

    std::vector<CollisionHit> hits;
    if (!context.services->collisionWorld->sweepSphere(query, hits)) {
        return;
    }
    for (const CollisionHit& hit : hits) {
        if (!hit.blocking) {
            continue;
        }
        if (!hit.hitBoneName.empty()) {
            if (hit.hitBoneName == bone.boneRef.name) {
                continue;
            }
            bool ignored = false;
            for (const BoneReference& ignoreBone : ignoreBones) {
                if (hit.hitBoneName == ignoreBone.name) {
                    ignored = true;
                    break;
                }
            }
            for (const std::string& prefix : ignoreBoneNamePrefix) {
                if (!prefix.empty() && hit.hitBoneName.rfind(prefix, 0) == 0) {
                    ignored = true;
                    break;
                }
            }
            if (ignored) {
                continue;
            }
        }
        const Vec3 resolvedWorld = hit.startPenetrating
                                       ? endWorld + hit.normal * hit.penetrationDepth
                                       : hit.location;
        bone.location = convertSimulationSpaceLocation(
            context, SimulationSpace::WorldSpace, simulationSpace, resolvedWorld);
        break;
    }
}

} // namespace KawaiiPhysics
