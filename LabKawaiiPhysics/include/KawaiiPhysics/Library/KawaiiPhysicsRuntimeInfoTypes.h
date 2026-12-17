#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsCollisionLimits.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.h>
#include <KawaiiPhysics/Library/KawaiiPhysicsTypes.h>

#include <cstdint>
#include <string>
#include <vector>

namespace KawaiiPhysics {

enum class DummyBoneType : uint8_t {
    None,
    Tip,
    InterBone,
    Bridge,
};

enum class ConstraintSourceType : uint8_t {
    AnimNode,
    DataAsset,
    AutoDummy,
};

// One bone used by the latest evaluation, in component space.
struct RuntimeBoneInfo {
    std::string boneName; // empty for dummy bones
    DummyBoneType dummyType = DummyBoneType::None;
    int32_t index = -1;
    int32_t parentIndex = -1;
    Vec3 location{};
    Vec3 poseLocation{};
    float radius = 0.0f;
    float lengthRateFromRoot = 0.0f;
    bool skipSimulate = false;
};

// One collision limit used in the latest evaluation (component space).
struct RuntimeLimitInfo {
    CollisionLimitType limitType = CollisionLimitType::None;
    CollisionSourceType sourceType = CollisionSourceType::AnimNode;
    std::string sourceArrayName;
    int32_t sourceIndex = -1;
    std::string drivingBone;
    bool enabled = false;
    Vec3 location{};
    Quat rotation{};
    Vec3 start{};
    Vec3 end{};
    float radius0 = 0.0f;
    float radius1 = 0.0f;
    Vec3 extent{};
    Vec3 planeNormal{};
    bool innerSphere = false;
};

// One bone constraint used in the latest evaluation.
struct RuntimeConstraintInfo {
    int32_t boneIndex1 = -1;
    int32_t boneIndex2 = -1;
    std::string boneName1;
    std::string boneName2;
    ConstraintSourceType sourceType = ConstraintSourceType::AnimNode;
};

// Diagnostic snapshot of one PhysicsNode for tuning/auditing tools.
struct RuntimeNodeInfo {
    std::string animInstanceClassName;
    int32_t nodeIndex = -1;
    std::string rootBone;
    std::string tag;
    SimulationSpace simulationSpace = SimulationSpace::ComponentSpace;
    bool evaluated = false;
    bool nonUniformScale = false;
    Transform simulationToComponent{};
    std::vector<RuntimeBoneInfo> bones;
    std::vector<RuntimeLimitInfo> limits;
    std::vector<RuntimeConstraintInfo> constraints;
    int32_t numConvexLimits = 0;
    SimpleWorldConvexFallbackShape convexFallbackShape = SimpleWorldConvexFallbackShape::ConvexHull;
};

} // namespace KawaiiPhysics
