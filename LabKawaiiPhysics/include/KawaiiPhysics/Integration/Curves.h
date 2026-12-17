#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

namespace KawaiiPhysics {

// Host curve contracts replacing upstream runtime/rich curve evaluation.
// Hosts wrap their native curve type (engine rich curve, LabGL curve, or the
// portable keyframe curve provided by the library) as needed.
class Curve1D {
public:
    virtual ~Curve1D() = default;
    virtual bool isEmpty() const = 0;
    virtual float evaluate(float x, float defaultValue = 0.0f) const = 0;
};

class Curve3D {
public:
    virtual ~Curve3D() = default;
    virtual Vec3 evaluate(float x, Vec3 defaultValue = Vec3::zero()) const = 0;
    // Last key time / domain end. Zero means unknown/no looping bound.
    virtual float maxDomain() const { return 0.0f; }
};

} // namespace KawaiiPhysics
