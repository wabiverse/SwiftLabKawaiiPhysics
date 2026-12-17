#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <string>
#include <string_view>

namespace KawaiiPhysics {

// Name-plus-resolved-index replacement for an upstream bone reference.
struct BoneReference {
    std::string name;
    BoneIndex index = kInvalidBone;
};

struct BoneTransform {
    BoneIndex bone = kInvalidBone;
    Transform transform; // component-space transform
};

// Host-provided read-only view of a skeleton hierarchy and reference pose.
class SkeletonView {
public:
    virtual ~SkeletonView() = default;
    virtual int boneCount() const = 0;
    virtual std::string_view boneName(BoneIndex bone) const = 0;
    virtual BoneIndex parent(BoneIndex bone) const = 0; // kInvalidBone for roots
    virtual Transform refPoseLocal(BoneIndex bone) const = 0;
    virtual BoneIndex findBone(std::string_view name) const = 0;
};

// Resolve BoneReference::index from BoneReference::name. Missing names leave
// the reference invalid (kInvalidBone), matching upstream skip/log behavior.
inline bool initializeBoneReference(BoneReference& reference, const SkeletonView& skeleton) {
    reference.index = skeleton.findBone(reference.name);
    return reference.index != kInvalidBone;
}

} // namespace KawaiiPhysics
