#pragma once

#include <KawaiiPhysics/Integration/ExternalForce.h>
#include <KawaiiPhysics/Integration/Ground.h>
#include <KawaiiPhysics/Integration/Pose.h>
#include <KawaiiPhysics/Integration/SharedCollision.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintsDataAsset.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsCollisionLimits.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsRuntimeInfoTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSyncBone.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsTypes.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace KawaiiPhysics {

// Portable engine node: chain construction, pseudo-physics simulation,
// collision/limit handling, external forces, sync bones and output transforms.
class PhysicsNode {
public:
    // --- Chain construction / bones ---
    BoneReference rootBone;
    std::vector<BoneReference> excludeBones;
    std::vector<RootBoneSetting> additionalRootBones;
    float dummyBoneLength = 0.0f;
    int32_t boneSubdivisionCount = 0;
    bool boneSubdivisionCollisionOnly = true;
    bool boneSubdivisionDensifyByRadius = false;
    int32_t boneConstraintSubdivisionCount = 0;
    float boneConstraintSubdivisionFeedbackScale = 1.0f;

    // --- Simulation settings ---
    PhysicsSettings physicsSettings;
    SimulationSpace simulationSpace = SimulationSpace::ComponentSpace;
    BoneReference simulationBaseBone;
    Transform baseBoneSpace2ComponentSpace{};
    BoneForwardAxis boneForwardAxis = BoneForwardAxis::XPositive;
    PlanarConstraint planarConstraint = PlanarConstraint::None;
    int32_t targetFramerate = 60;
    float timeScale = 1.0f;
    int32_t warmUpFrames = 0;
    bool useWarmUpWhenResetDynamics = true;
    bool needWarmUp = false;
    float teleportDistanceThreshold = 300.0f;
    float teleportRotationThreshold = 10.0f;
    Vec3 skelCompMoveScale = Vec3::one();
    bool updatePhysicsSettingsInGame = true;
    bool resetBoneTransformWhenBoneNotFound = false;

    // --- Limits and constraints ---
    std::vector<SphericalLimit> sphericalLimits;
    std::vector<CapsuleLimit> capsuleLimits;
    std::vector<TaperedCapsuleLimit> taperedCapsuleLimits;
    std::vector<BoxLimit> boxLimits;
    std::vector<PlanarLimit> planarLimits;
    std::vector<ConvexLimit> convexLimits;
    std::vector<SyncBone> syncBones;
    std::vector<ModifyBoneConstraint> boneConstraints;
    std::vector<ModifyBoneConstraint> boneConstraintsData;
    std::vector<ModifyBoneConstraint> mergedBoneConstraints;
    ComplianceType globalComplianceType = ComplianceType::Leather;
    bool autoAddChildDummyBoneConstraint = true;
    int32_t boneConstraintIterationCountBeforeCollision = 1;
    int32_t boneConstraintIterationCountAfterCollision = 1;

    // --- Gravity / wind / external forces ---
    Vec3 gravity{};
    bool useLegacyGravity = false;
    bool useDefaultGravityZProjectSetting = false;
    bool useWorldSpaceGravity = true;
    bool enableWind = false;
    float windScale = 1.0f;
    float windDirectionNoiseAngle = 0.0f;
    Vec3 simpleExternalForce{};
    bool useWorldSpaceSimpleExternalForce = true;

    // World collision configuration surface (world sweep handled through contracts).
    bool allowWorldCollision = false;
    bool ignoreSelfComponent = true;
    std::vector<BoneReference> ignoreBones;
    std::vector<std::string> ignoreBoneNamePrefix;
    bool useSharedCollision = false;
    bool useSimpleWorldCollision = false;
    bool simpleWorldCollisionGroundCollision = true;
    SharedGroupKey sharedCollisionGroup{};

    // Portable shared/simple-world collision working arrays (simulation space).
    std::vector<SphericalLimit> sharedSphericalLimits;
    std::vector<CapsuleLimit> sharedCapsuleLimits;
    std::vector<TaperedCapsuleLimit> sharedTaperedCapsuleLimits;
    std::vector<BoxLimit> sharedBoxLimits;
    std::vector<PlanarLimit> sharedPlanarLimits;

    GroundHit groundHit{};
    bool hasGroundSample = false;

    // --- Runtime state ---
    std::vector<ModifyBone> modifyBones;
    std::vector<ExternalForcePtr> externalForces;

    double stepDeltaTime = 0.0;
    bool warmingUp = false;
    bool usingBaseBoneStepTransforms = false;
    uint32_t externalForcePreApplySerial = 0;
    uint32_t sharedWindClockGeneration = 0;
    std::optional<double> sharedWindGameTimeSeconds;

    // Wind samples supplied by preUpdate (or tests) for the Wind force.
    WindSampleMode windSampleMode = WindSampleMode::NodeCenter;
    bool hasWindCenterSample = false;
    Vec3 windCenterDirection{};
    float windCenterSpeed = 0.0f;
    std::vector<Vec3> windBoneDirections;
    std::vector<float> windBoneSpeeds;

    // --- Lifecycle ---
    bool initialize(const SkeletonView& skeleton, Services& services);
    void cacheBones(const SkeletonView& skeleton);
    void resetDynamics();
    void preUpdate(const PreUpdateContext& context);
    bool evaluate(EvaluationContext& context, std::vector<BoneTransform>& outBoneTransforms);

    bool addExternalForce(ExternalForcePtr force);
    bool removeExternalForcesByOwner(uint64_t ownerTag);
    void clearExternalForces() { externalForces.clear(); }
    void applyBoneConstraintsData(const BoneConstraintsData& data);
    void applyLimitsData(const SharedCollisionData& data);

    void buildRuntimeInfo(RuntimeNodeInfo& outInfo) const;

    // --- Shared helper accessors (used by forces and tests) ---
    double getStepDeltaTime() const { return stepDeltaTime; }
    bool isWarmingUp() const { return warmingUp; }
    bool isUsingBaseBoneStepTransforms() const { return usingBaseBoneStepTransforms; }
    uint32_t getExternalForcePreApplySerial() const { return externalForcePreApplySerial; }
    uint32_t getSharedWindClockGeneration() const { return sharedWindClockGeneration; }
    std::optional<double> getSharedWindGameTimeSeconds() const { return sharedWindGameTimeSeconds; }
    const Transform& getBaseBoneSpace2ComponentSpace() const { return baseBoneSpace2ComponentSpace; }

    bool getWindSample(int32_t boneIndex, Vec3& outDirection, float& outSpeed) const;

    Vec3 convertSimulationSpaceVector(const EvaluationContext& frame, SimulationSpace from,
                                      SimulationSpace to, const Vec3& inVector) const;
    Vec3 convertSimulationSpaceLocation(const EvaluationContext& frame, SimulationSpace from,
                                        SimulationSpace to, const Vec3& inLocation) const;
    Vec3 convertComponentVectorToSimulationSpace(const EvaluationContext& frame, const Vec3& inVector) const;
    Transform convertSimulationSpaceTransform(const EvaluationContext& frame, SimulationSpace from,
                                              SimulationSpace to, const Transform& inTransform) const;

    bool isAngleLimitTargetBone(const ModifyBone& bone) const;
    int32_t getAngleLimitParentIndex(const ModifyBone& bone) const;

private:
    // Split implementation helpers (upstream file grouping).
    void initializeBoneReferences(const SkeletonView& skeleton);
    void initModifyBones(const EvaluationContext& context);
    void updateModifyBonesPoseTransform(const EvaluationContext& context);
    void resolveSkipSimulateFlags();
    void initSyncBones(const EvaluationContext& context);
    void applySyncBones(const EvaluationContext& context);
    void updateLimitTransforms(const EvaluationContext& context);
    void prepareCollisionShapeCaches();
    void updateSharedCollisionLimits(const EvaluationContext& context);
    void initBoneConstraints();
    void adjustByBoneConstraints();
    void applyGroundCollision(const EvaluationContext& context);
    void adjustByWorldCollision(const EvaluationContext& context, ModifyBone& bone);

    void simulateModifyBones(EvaluationContext& context, const ComponentMotion& motion);
    void stepSubsteps(EvaluationContext& context, const ComponentMotion& motion);
    void simulateOnce(EvaluationContext& context);
    void simulateBone(ModifyBone& bone, EvaluationContext& context, const ModifyBone& parentBone, double exponent);
    void updateOutputLocations();
    void applySimulateResult(EvaluationContext& context, std::vector<BoneTransform>& outBoneTransforms);
    void capturePlanarCollisionStep();

    void updateSkelCompMove(const ComponentMotion& motion);
    void applyWorldMoveFollowNonBaseBone(ModifyBone& bone);

    Vec3 computeVerletStepVelocity(ModifyBone& bone, const Vec3& windVelocity) const;
    Vec3 getWindVelocity(const EvaluationContext& context, const ModifyBone& bone) const;

    void adjustBySphericalCollision(ModifyBone& bone, std::vector<SphericalLimit>& limits);
    void adjustByCapsuleCollision(ModifyBone& bone, std::vector<CapsuleLimit>& limits);
    void adjustByTaperedCapsuleCollision(ModifyBone& bone, std::vector<TaperedCapsuleLimit>& limits);
    void adjustByBoxCollision(ModifyBone& bone, std::vector<BoxLimit>& limits);
    void adjustByPlanarCollision(ModifyBone& bone, std::vector<PlanarLimit>& limits, bool onlyOvertake = false);
    void adjustByConvexCollision(ModifyBone& bone, std::vector<ConvexLimit>& limits);
    void adjustByAngleLimit(ModifyBone& bone, const ModifyBone& parentBone);
    void adjustByPerAxisAngleLimit(ModifyBone& bone, const ModifyBone& parentBone);
    void adjustByPlanarConstraint(ModifyBone& bone, const ModifyBone& parentBone);
    void restoreBoneLengthsAndLimits();

    Transform spaceToComponentTransform(const EvaluationContext& frame, SimulationSpace space) const;
    Transform componentToSpaceTransform(const EvaluationContext& frame, SimulationSpace space) const;

    // Runtime data.
    const SkeletonView* cachedSkeleton = nullptr;
    Services* cachedServices = nullptr;
    bool bonesNeedReinit = true;
    bool poseSubstepInitialized = false;
    bool hasEvaluated = false;
    bool teleportThisFrame = false;
    double deltaTimeOld = 0.0;
    double substepAccumulator = 0.0;
    double frameDeltaTime = 0.0;
    double fixedStepDeltaTime = 0.0;
    int32_t maxSubstepsCached = 4;
    bool useFixedSubsteppingCached = true;

    ComponentMotion previousMotion{};
    bool hasPreviousMotion = false;
    Vec3 skelCompMoveVector{};
    Quat skelCompMoveRotation{};
    Vec3 gravityInSimSpace{};
    Vec3 simpleExternalForceInSimSpace{};
    Vec3 fullSkelCompMove{};
    Quat fullSkelCompRotation{};
    double frameTimeScale = 1.0;
};

} // namespace KawaiiPhysics
