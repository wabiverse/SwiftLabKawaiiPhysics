#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"

#include <KawaiiPhysics/Integration/Diagnostics.h>
#include <KawaiiPhysics/Integration/Wind.h>

#include <algorithm>
#include <cmath>

namespace KawaiiPhysics {
namespace {

Transform makeBoneTransform(const ModifyBone& bone) {
    Transform transform;
    transform.translation = bone.outputLocation;
    transform.rotation = bone.poseRotation;
    transform.scale = bone.poseScale;
    return transform;
}

} // namespace

bool PhysicsNode::initialize(const SkeletonView& skeleton, Services& services) {
    cachedSkeleton = &skeleton;
    cachedServices = &services;
    initializeBoneReferences(skeleton);
    bonesNeedReinit = true;
    poseSubstepInitialized = false;
    hasEvaluated = false;
    hasPreviousMotion = false;
    externalForcePreApplySerial = 0;
    for (ExternalForcePtr& force : externalForces) {
        if (force) {
            force->initialize(skeleton, services);
        }
    }
    return true;
}

void PhysicsNode::cacheBones(const SkeletonView& skeleton) {
    cachedSkeleton = &skeleton;
    initializeBoneReferences(skeleton);
    bonesNeedReinit = true;
}

void PhysicsNode::resetDynamics() {
    modifyBones.clear();
    bonesNeedReinit = true;
    poseSubstepInitialized = false;
    substepAccumulator = 0.0;
    hasEvaluated = false;
    hasPreviousMotion = false;
    needWarmUp = useWarmUpWhenResetDynamics && warmUpFrames > 0;
}

void PhysicsNode::preUpdate(const PreUpdateContext& context) {
    if (context.services && context.services->groundProvider) {
        groundHit = context.services->groundProvider->sampleGround(0, context.motion.componentToWorld);
        hasGroundSample = true;
    } else {
        groundHit = GroundHit{};
        hasGroundSample = false;
    }
    if (!context.services || !context.services->windProvider) {
        hasWindCenterSample = false;
        windBoneDirections.clear();
        windBoneSpeeds.clear();
        return;
    }
    WindProvider& provider = *context.services->windProvider;
    EvaluationContext evaluationContext;
    evaluationContext.skeleton = context.skeleton;
    evaluationContext.time = context.time;
    evaluationContext.motion = context.motion;
    evaluationContext.services = context.services;

    Vec3 centerSimulation{};
    if (!modifyBones.empty()) {
        for (const ModifyBone& bone : modifyBones) {
            centerSimulation += bone.poseLocation;
        }
        centerSimulation = centerSimulation / static_cast<double>(modifyBones.size());
    }
    const Vec3 centerComponent = convertSimulationSpaceLocation(
        evaluationContext, simulationSpace, SimulationSpace::ComponentSpace, centerSimulation);
    const Vec3 centerWorld = context.motion.componentToWorld.transformPosition(centerComponent);
    const WindSample centerSample = provider.sampleWind(centerWorld);
    hasWindCenterSample = true;
    windCenterDirection = centerSample.direction;
    windCenterSpeed = static_cast<float>(centerSample.speed);

    windBoneDirections.clear();
    windBoneSpeeds.clear();
    if (windSampleMode == WindSampleMode::PerBone) {
        windBoneDirections.resize(modifyBones.size());
        windBoneSpeeds.resize(modifyBones.size());
        for (std::size_t index = 0; index < modifyBones.size(); ++index) {
            const Vec3 boneComponent = convertSimulationSpaceLocation(
                evaluationContext, simulationSpace, SimulationSpace::ComponentSpace,
                modifyBones[index].poseLocation);
            const Vec3 boneWorld = context.motion.componentToWorld.transformPosition(boneComponent);
            const WindSample sample = provider.sampleWind(boneWorld);
            windBoneDirections[index] = sample.direction;
            windBoneSpeeds[index] = static_cast<float>(sample.speed);
        }
    }
}

void PhysicsNode::updateSkelCompMove(const ComponentMotion& motion) {
    teleportThisFrame = false;
    if (!hasPreviousMotion) {
        previousMotion = motion;
        hasPreviousMotion = true;
        skelCompMoveVector = Vec3::zero();
        skelCompMoveRotation = Quat::identity();
        return;
    }

    const Transform& current = motion.componentToWorld;
    const Transform& previous = previousMotion.componentToWorld;
    skelCompMoveVector = current.inverseTransformPosition(previous.translation) * skelCompMoveScale;
    skelCompMoveRotation = (current.rotation.inverse() * previous.rotation).normalized();

    if (teleportDistanceThreshold > 0.0f) {
        const double distanceSq = skelCompMoveVector.lengthSquared();
        if (distanceSq > static_cast<double>(teleportDistanceThreshold) * teleportDistanceThreshold) {
            teleportThisFrame = true;
        }
    }
    if (teleportRotationThreshold > 0.0f) {
        const double w = clamp(std::fabs(skelCompMoveRotation.w), 0.0, 1.0);
        const double angleDegrees = radiansToDegrees(2.0 * std::acos(w));
        if (angleDegrees > teleportRotationThreshold) {
            teleportThisFrame = true;
        }
    }
    if (teleportThisFrame) {
        skelCompMoveVector = Vec3::zero();
        skelCompMoveRotation = Quat::identity();
    }
}

void PhysicsNode::applyWorldMoveFollowNonBaseBone(ModifyBone& bone) {
    if (simulationSpace == SimulationSpace::WorldSpace || teleportThisFrame) {
        return;
    }
    bone.location += skelCompMoveVector * (1.0 - static_cast<double>(bone.physicsSettings.worldDampingLocation));
    const Vec3 rotated = skelCompMoveRotation.rotateVector(bone.prevLocation);
    bone.location += (rotated - bone.prevLocation) *
                     (1.0 - static_cast<double>(bone.physicsSettings.worldDampingRotation));
}

Vec3 PhysicsNode::getWindVelocity(const EvaluationContext& context, const ModifyBone& bone) const {
    if (windScale == 0.0f) {
        return Vec3::zero();
    }
    Vec3 windDirection{};
    float windSpeed = 0.0f;
    if (!getWindSample(bone.index, windDirection, windSpeed)) {
        return Vec3::zero();
    }
    Vec3 simDirection = convertSimulationSpaceVector(
        context, SimulationSpace::WorldSpace, simulationSpace, windDirection);
    if (windDirectionNoiseAngle > 0.0f && context.services && context.services->random) {
        simDirection = context.services->random->randomCone(
            simDirection, degreesToRadians(static_cast<double>(windDirectionNoiseAngle)));
    }
    return simDirection * static_cast<double>(windSpeed) * static_cast<double>(windScale);
}

Vec3 PhysicsNode::computeVerletStepVelocity(ModifyBone& bone, const Vec3& windVelocity) const {
    Vec3 velocity = (bone.location - bone.prevLocation) / std::max(deltaTimeOld, static_cast<double>(kKindaSmallNumber));
    bone.prevLocation = bone.location;
    velocity = velocity * (1.0 - static_cast<double>(bone.physicsSettings.damping));
    velocity += windVelocity;
    if (!useLegacyGravity) {
        velocity += gravityInSimSpace * stepDeltaTime;
    } else {
        bone.location += gravityInSimSpace * (0.5 * stepDeltaTime * stepDeltaTime);
    }
    return velocity;
}

void PhysicsNode::simulateBone(ModifyBone& bone, EvaluationContext& context,
                               const ModifyBone& parentBone, double exponent) {
    Vec3 windVelocity{};
    if (enableWind) {
        windVelocity = getWindVelocity(context, bone) * static_cast<double>(std::max(1, targetFramerate));
    }
    Vec3 velocity = computeVerletStepVelocity(bone, windVelocity);

    ExternalForceContext forceContext{*this, context};
    for (ExternalForcePtr& force : externalForces) {
        if (force && force->enabled) {
            force->applyToVelocity(bone, forceContext, velocity);
        }
    }

    bone.location += velocity * stepDeltaTime;
    if (!simpleExternalForce.isNearlyZero()) {
        bone.location += simpleExternalForceInSimSpace * stepDeltaTime;
    }
    applyWorldMoveFollowNonBaseBone(bone);

    Transform boneTM;
    boneTM.translation = bone.poseLocation;
    boneTM.rotation = bone.poseRotation;
    boneTM.scale = bone.poseScale;
    for (ExternalForcePtr& force : externalForces) {
        if (force && force->enabled) {
            force->apply(bone, forceContext, force->forceSpace == ExternalForceSpace::BoneSpace ? boneTM : Transform::identity());
        }
    }

    // Stiffness pull toward the pre-physics shape relative to the parent.
    const Vec3 baseLocation = parentBone.location + (bone.poseLocation - parentBone.poseLocation);
    const double stiffness = clamp(static_cast<double>(bone.physicsSettings.stiffness), 0.0, 1.0);
    const double factor = 1.0 - std::pow(1.0 - stiffness, exponent);
    bone.location += (baseLocation - bone.location) * factor;
}

void PhysicsNode::simulateOnce(EvaluationContext& context) {
    // Kinematic root bones follow the interpolated/input pose each step.
    for (ModifyBone& bone : modifyBones) {
        if (bone.parentIndex < 0 && !bone.bridgeDummy && !(bone.boneRef.index < 0 && !bone.dummy)) {
            bone.prevLocation = bone.location;
            bone.location = bone.poseLocation;
        }
    }

    const double exponent = static_cast<double>(std::max(1, targetFramerate)) * stepDeltaTime;
    for (ModifyBone& bone : modifyBones) {
        if (bone.skipSimulate || bone.bridgeDummy) {
            continue;
        }
        const int32_t parentIndex = getAngleLimitParentIndex(bone);
        if (parentIndex < 0 || static_cast<std::size_t>(parentIndex) >= modifyBones.size()) {
            continue;
        }
        simulateBone(bone, context, modifyBones[static_cast<std::size_t>(parentIndex)], exponent);
    }

    // Post-apply and one-shot removal.
    for (std::size_t index = 0; index < externalForces.size();) {
        if (!externalForces[index]) {
            externalForces.erase(externalForces.begin() + static_cast<std::ptrdiff_t>(index));
            continue;
        }
        ExternalForceContext forceContext{*this, context};
        externalForces[index]->postApply(forceContext);
        if (externalForces[index]->removalRequestedAfterPostApply()) {
            externalForces.erase(externalForces.begin() + static_cast<std::ptrdiff_t>(index));
            continue;
        }
        ++index;
    }

    // Bone constraints before collision.
    if (boneConstraintIterationCountBeforeCollision > 0) {
        for (ModifyBoneConstraint& constraint : mergedBoneConstraints) {
            constraint.lambda = 0.0f;
        }
        for (int32_t iteration = 0; iteration < boneConstraintIterationCountBeforeCollision; ++iteration) {
            adjustByBoneConstraints();
        }
    }

    prepareCollisionShapeCaches();
    for (ModifyBone& bone : modifyBones) {
        if (bone.skipSimulate) {
            continue;
        }
        adjustBySphericalCollision(bone, sphericalLimits);
        adjustByCapsuleCollision(bone, capsuleLimits);
        adjustByTaperedCapsuleCollision(bone, taperedCapsuleLimits);
        adjustByBoxCollision(bone, boxLimits);
        adjustByPlanarCollision(bone, planarLimits);
        adjustByConvexCollision(bone, convexLimits);
        if (useSharedCollision) {
            adjustBySphericalCollision(bone, sharedSphericalLimits);
            adjustByCapsuleCollision(bone, sharedCapsuleLimits);
            adjustByTaperedCapsuleCollision(bone, sharedTaperedCapsuleLimits);
            adjustByBoxCollision(bone, sharedBoxLimits);
            adjustByPlanarCollision(bone, sharedPlanarLimits);
        }
        if (allowWorldCollision) {
            adjustByWorldCollision(context, bone);
        }
    }

    if (boneConstraintIterationCountAfterCollision > 0) {
        for (ModifyBoneConstraint& constraint : mergedBoneConstraints) {
            constraint.lambda = 0.0f;
        }
        for (int32_t iteration = 0; iteration < boneConstraintIterationCountAfterCollision; ++iteration) {
            adjustByBoneConstraints();
        }
    }

    restoreBoneLengthsAndLimits();
    if (boneConstraintIterationCountAfterCollision > 0) {
        // Extra constraint projection after length/angle restoration so distance
        // constraints remain effective in the simplified iterative solver.
        adjustByBoneConstraints();
    }
    applyGroundCollision(context);
    capturePlanarCollisionStep();
}

void PhysicsNode::stepSubsteps(EvaluationContext& context, const ComponentMotion& motion) {
    (void)motion;
    resolveSkipSimulateFlags();
    if (frameDeltaTime <= 0.0) {
        return;
    }

    const bool useFixed = cachedServices && cachedServices->settings
                              ? cachedServices->settings->useFixedSubstepping
                              : true;
    const int32_t maxSubsteps = cachedServices && cachedServices->settings
                                    ? std::max(1, cachedServices->settings->maxSubsteps)
                                    : 4;
    const int32_t targetFps = std::max(1, targetFramerate);

    if (!useFixed) {
        substepAccumulator = 0.0;
        stepDeltaTime = frameDeltaTime;
        deltaTimeOld = frameDeltaTime;
        simulateOnce(context);
        return;
    }

    const double fixedDt = 1.0 / static_cast<double>(targetFps);
    substepAccumulator += frameDeltaTime;
    int32_t steps = static_cast<int32_t>(std::floor(substepAccumulator / fixedDt));
    substepAccumulator -= static_cast<double>(steps) * fixedDt;
    if (steps > maxSubsteps) {
        steps = maxSubsteps;
        substepAccumulator = 0.0;
    }
    if (steps <= 0) {
        return;
    }
    stepDeltaTime = fixedDt;
    deltaTimeOld = fixedDt;
    for (int32_t step = 0; step < steps; ++step) {
        simulateOnce(context);
    }
}

bool PhysicsNode::evaluate(EvaluationContext& context, std::vector<BoneTransform>& outBoneTransforms) {
    outBoneTransforms.clear();
    if (!context.skeleton || !context.pose) {
        return false;
    }
    cachedServices = context.services;
    bool rebuilt = false;
    if (cachedSkeleton != context.skeleton || bonesNeedReinit || modifyBones.empty()) {
        cachedSkeleton = context.skeleton;
        initializeBoneReferences(*context.skeleton);
        initModifyBones(context);
        bonesNeedReinit = false;
        poseSubstepInitialized = false;
        rebuilt = true;
    }
    updateModifyBonesPoseTransform(context);
    if (rebuilt) {
        initSyncBones(context);
        initBoneConstraints();
    } else {
        initSyncBones(context);
    }
    applySyncBones(context);
    updateLimitTransforms(context);
    updateSharedCollisionLimits(context);
    prepareCollisionShapeCaches();

    frameTimeScale = isFinite(timeScale) ? clamp(static_cast<double>(timeScale), 0.01, 10.0) : 1.0;
    frameDeltaTime = std::max(0.0, context.time.deltaTime) * frameTimeScale;
    stepDeltaTime = frameDeltaTime;

    // Gravity and simple external force in simulation space.
    const SimulationSpace gravitySource = useWorldSpaceGravity ? SimulationSpace::WorldSpace
                                                               : SimulationSpace::ComponentSpace;
    gravityInSimSpace = convertSimulationSpaceVector(context, gravitySource, simulationSpace, gravity);
    if (useDefaultGravityZProjectSetting) {
        double gravityMagnitude = 980.0;
        if (cachedServices && cachedServices->settings) {
            const Vec3& worldGravity = cachedServices->settings->worldGravity;
            gravityMagnitude = std::fabs(worldGravity.z) > 0.0 ? std::fabs(worldGravity.z)
                                                               : worldGravity.length();
        }
        gravityInSimSpace *= gravityMagnitude;
    }
    simpleExternalForceInSimSpace =
        useWorldSpaceSimpleExternalForce
            ? convertSimulationSpaceVector(context, SimulationSpace::WorldSpace, simulationSpace,
                                           simpleExternalForce)
            : simpleExternalForce;

    updateSkelCompMove(context.motion);

    // External forces: one PreApply per evaluation, before substeps.
    if (++externalForcePreApplySerial == 0) {
        ++externalForcePreApplySerial;
    }
    externalForcePreApplySerial = externalForcePreApplySerial == 0 ? 1 : externalForcePreApplySerial;
    stepDeltaTime = frameDeltaTime;
    ExternalForceContext forceContext{*this, context};
    for (ExternalForcePtr& force : externalForces) {
        if (force && force->enabled) {
            force->preApply(forceContext);
        }
    }

    // Warm-up pass (keeps the node's persistent state and forces intact).
    if (needWarmUp && warmUpFrames > 0) {
        warmingUp = true;
        stepDeltaTime = 1.0 / static_cast<double>(std::max(1, targetFramerate));
        deltaTimeOld = stepDeltaTime;
        for (int32_t frame = 0; frame < warmUpFrames; ++frame) {
            simulateOnce(context);
        }
        warmingUp = false;
        needWarmUp = false;
        substepAccumulator = 0.0;
        stepDeltaTime = frameDeltaTime;
    }

    stepSubsteps(context, context.motion);
    updateOutputLocations();
    applySimulateResult(context, outBoneTransforms);

    hasEvaluated = true;
    previousMotion = context.motion;
    hasPreviousMotion = true;
    return true;
}

void PhysicsNode::updateOutputLocations() {
    for (ModifyBone& bone : modifyBones) {
        bone.outputLocation = bone.location;
    }
}

void PhysicsNode::applySimulateResult(EvaluationContext& context,
                                      std::vector<BoneTransform>& outBoneTransforms) {
    std::vector<Transform> simTransforms(modifyBones.size());
    for (std::size_t index = 0; index < modifyBones.size(); ++index) {
        simTransforms[index] = makeBoneTransform(modifyBones[index]);
    }

    // Orient a parent toward its single child's simulated displacement.
    for (std::size_t index = 0; index < modifyBones.size(); ++index) {
        const ModifyBone& bone = modifyBones[index];
        if (bone.parentIndex < 0 || static_cast<std::size_t>(bone.parentIndex) >= modifyBones.size()) {
            continue;
        }
        const std::size_t parentIndex = static_cast<std::size_t>(bone.parentIndex);
        ModifyBone& parent = modifyBones[parentIndex];
        if (parent.childIndices.size() > 1 || parent.boneRef.index < 0) {
            continue;
        }
        Vec3 poseVector = bone.poseLocation - parent.poseLocation;
        Vec3 simulateVector = bone.outputLocation - parent.outputLocation;
        const Vec3 poseDir = poseVector.safeNormalized(Vec3::zero());
        const Vec3 simulateDir = simulateVector.safeNormalized(Vec3::zero());
        if (poseDir.isNearlyZero() || simulateDir.isNearlyZero() || poseDir == simulateDir) {
            continue;
        }
        if (boneForwardAxis == BoneForwardAxis::XNegative ||
            boneForwardAxis == BoneForwardAxis::YNegative ||
            boneForwardAxis == BoneForwardAxis::ZNegative) {
            poseVector = -poseVector;
            simulateVector = -simulateVector;
        }
        const Quat delta = Quat::findBetweenNormals(poseVector, simulateVector);
        simTransforms[parentIndex].rotation = (delta * parent.poseRotation).normalized();
    }

    for (std::size_t index = 0; index < modifyBones.size(); ++index) {
        const ModifyBone& bone = modifyBones[index];
        if (bone.boneRef.index == kInvalidBone || bone.dummy) {
            continue;
        }
        Transform componentTransform = convertSimulationSpaceTransform(
            context, simulationSpace, SimulationSpace::ComponentSpace, simTransforms[index]);
        outBoneTransforms.push_back(BoneTransform{bone.boneRef.index, componentTransform});
    }
    std::sort(outBoneTransforms.begin(), outBoneTransforms.end(),
              [](const BoneTransform& a, const BoneTransform& b) { return a.bone < b.bone; });
}

void PhysicsNode::buildRuntimeInfo(RuntimeNodeInfo& outInfo) const {
    outInfo = RuntimeNodeInfo{};
    outInfo.evaluated = hasEvaluated;
    outInfo.simulationSpace = simulationSpace;
    outInfo.rootBone = rootBone.name;
    outInfo.nodeIndex = 0;
    outInfo.bones.reserve(modifyBones.size());
    for (const ModifyBone& bone : modifyBones) {
        RuntimeBoneInfo info;
        info.boneName = bone.dummy ? std::string() : bone.boneRef.name;
        info.dummyType = bone.bridgeDummy ? DummyBoneType::Bridge
                                          : (bone.interBoneDummy ? DummyBoneType::InterBone
                                                                 : (bone.dummy ? DummyBoneType::Tip : DummyBoneType::None));
        info.index = bone.index;
        info.parentIndex = bone.parentIndex;
        info.location = bone.outputLocation;
        info.poseLocation = bone.poseLocation;
        info.radius = bone.physicsSettings.radius;
        info.lengthRateFromRoot = bone.lengthRateFromRoot;
        info.skipSimulate = bone.skipSimulate;
        outInfo.bones.push_back(info);
    }
    auto appendLimitInfo = [&outInfo](const auto& limits, const char* arrayName) {
        for (const auto& limit : limits) {
            RuntimeLimitInfo info;
            info.sourceArrayName = arrayName;
            info.enabled = limit.enabled;
            info.sourceType = limit.sourceType;
            info.drivingBone = limit.drivingBone.name;
            info.location = limit.location;
            info.rotation = limit.rotation;
            outInfo.limits.push_back(info);
        }
    };
    appendLimitInfo(sphericalLimits, "SphericalLimits");
    appendLimitInfo(capsuleLimits, "CapsuleLimits");
    appendLimitInfo(taperedCapsuleLimits, "TaperedCapsuleLimits");
    appendLimitInfo(boxLimits, "BoxLimits");
    appendLimitInfo(planarLimits, "PlanarLimits");
}

} // namespace KawaiiPhysics
