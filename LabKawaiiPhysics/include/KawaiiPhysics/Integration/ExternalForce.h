#pragma once

#include <KawaiiPhysics/Integration/Evaluation.h>
#include <KawaiiPhysics/Integration/Skeleton.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace KawaiiPhysics {

class PhysicsNode;
struct ModifyBone;

enum class ExternalForceSpace : uint8_t {
    ComponentSpace,
    WorldSpace,
    BoneSpace,
};

struct ExternalForceContext {
    PhysicsNode& node;
    const EvaluationContext& frame;
};

// Portable replacement for the upstream external-force base and its
// instanced force container. Forces are owned polymorphically and cloneable
// for transient copies.
class ExternalForce {
public:
    virtual ~ExternalForce() = default;
    virtual std::unique_ptr<ExternalForce> clone() const = 0;

    virtual void initialize(const SkeletonView& skeleton, Services& services) {
        (void)skeleton;
        (void)services;
    }
    virtual void preApply(ExternalForceContext& context);
    virtual void apply(ModifyBone& bone, ExternalForceContext& context, const Transform& boneTM) {
        (void)bone;
        (void)context;
        (void)boneTM;
    }
    virtual void applyToVelocity(ModifyBone& bone, ExternalForceContext& context, Vec3& inOutVelocity) {
        (void)bone;
        (void)context;
        (void)inOutVelocity;
    }
    virtual void postApply(ExternalForceContext& context);
    virtual bool isDebugEnabled(bool inPersona = false) const { (void)inPersona; return false; }

    // Common portable properties mirroring upstream base force fields.
    bool enabled = true;
    bool drawDebug = false;
    std::vector<BoneReference> applyBoneFilter;
    std::vector<BoneReference> ignoreBoneFilter;
    ExternalForceSpace forceSpace = ExternalForceSpace::WorldSpace;
    IntervalF randomForceScaleRange{1.0f, 1.0f};
    uint64_t ownerTag = 0; // opaque replacement for the upstream owner object pointer
    bool isOneShot = false;

    // Evaluated force output for diagnostics/tests. Derived built-in forces
    // update these during preApply/apply; forceSpace follows the configured
    // force space, component/simulation variants hold converted results.
    Vec3 force{};
    Vec3 forceInComponentSpace{};
    Vec3 forceInSimulationSpace{};
    Vec3 forceInSimulationSpaceAtPreApply{};
    uint32_t forcePreApplySerial = 0;

    bool removalRequestedAfterPostApply() const { return removalRequestedAfterPostApply_; }

protected:
    bool supportsRandomForceScaleRange = true;
    bool canSelectForceSpace = true;
    float randomizedForceScale = 1.0f;
    Transform componentTransform{};

    // Per-bone filter result cache rebuilt by refreshBoneFilterCache().
    bool boneFilterCacheValid = false;
    std::vector<std::string> boneFilterCacheBoneNames;
    std::vector<int32_t> boneFilterCacheResolvedIndices;
    std::vector<std::string> boneFilterCacheApplyNames;
    std::vector<std::string> boneFilterCacheIgnoreNames;
    std::vector<uint8_t> boneFilterCacheResults;

    bool canApply(const ModifyBone& bone) const;
    bool evaluateBoneFilters(const ModifyBone& bone) const;
    bool evaluateBoneFilters(const ModifyBone& bone, const std::vector<ModifyBone>& bones) const;
    static const ModifyBone& resolveFilterBone(const ModifyBone& bone, const std::vector<ModifyBone>& bones);
    void refreshBoneFilterCache(const PhysicsNode& node);

    Vec3 convertExternalForceToComponentSpace(const ExternalForceContext& context, const Vec3& inForce) const;
    Vec3 convertExternalForceToSimulationSpace(const ExternalForceContext& context, const Vec3& inForce) const;
    Vec3 convertComponentVectorToSimulationSpace(const ExternalForceContext& context, const Vec3& inForce) const;
    void storeConvertedForce(const ExternalForceContext& context, const Vec3& forceInForceSpace);

    bool removalRequestedAfterPostApply_ = false;
};

using ExternalForcePtr = std::unique_ptr<ExternalForce>;

} // namespace KawaiiPhysics
