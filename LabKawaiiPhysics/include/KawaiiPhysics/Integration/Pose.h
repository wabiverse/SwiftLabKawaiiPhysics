#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

namespace KawaiiPhysics {

// Mutable pose storage owned by the host (engine component pose, LabGL skeleton pose, or a
// test array). The engine reads current transforms and writes modified bone
// transforms through this interface, with local/component-space conversions
// implemented by the host adapter or core helpers built on SkeletonView.
class PoseBuffer {
public:
    virtual ~PoseBuffer() = default;
    virtual Transform getLocalSpace(BoneIndex bone) const = 0;
    virtual void setLocalSpace(BoneIndex bone, const Transform& transform) = 0;
    virtual Transform getComponentSpace(BoneIndex bone) const = 0;
    virtual void setComponentSpace(BoneIndex bone, const Transform& transform) = 0;
};

} // namespace KawaiiPhysics
