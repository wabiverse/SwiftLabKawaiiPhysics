#pragma once

#include <KawaiiPhysics/Library/KawaiiPhysicsTypes.h>

namespace KawaiiPhysics::AngleLimit {

// Allowed ranges of the two active axes around the pose direction, in degrees.
// Min <= 0 <= Max for each axis.
struct SwingLimit {
    float minA = 0.0f;
    float maxA = 0.0f;
    float minB = 0.0f;
    float maxB = 0.0f;
};

// Pair of rotation axes orthogonal to the pose direction, in simulation space.
struct SwingFrame {
    Vec3 axisA = Vec3::axisY();
    Vec3 axisB = Vec3::axisZ();
};

// Returns the twist axis and the two limit axes for a bone forward axis.
Axis getTwistAxis(BoneForwardAxis forwardAxis);
void getSwingAxes(BoneForwardAxis forwardAxis, Axis& outAxisA, Axis& outAxisB);

// Extracts the two active axis ranges from per-axis settings.
SwingLimit makeSwingLimit(const PerAxisLimitAngle& limit, BoneForwardAxis forwardAxis);

// Scales and clamps per-axis ranges. A scale of 0 locks every axis.
PerAxisLimitAngle scalePerAxisLimitAngle(const PerAxisLimitAngle& limit, float scale);

// Returns rotation axes after aligning the parent bone's forward axis with the
// pose direction. The sign of the twist axis does not affect the result.
SwingFrame makeSwingFrame(const Quat& parentPoseRotation, BoneForwardAxis forwardAxis,
                          const Vec3& poseDirection);

// Whether the parent bone's forward axis roughly follows the pose direction.
bool isForwardAxisAligned(const Quat& parentPoseRotation, BoneForwardAxis forwardAxis,
                          const Vec3& poseDirection);

// Decomposes the current direction into swing angles (A, B) in degrees around
// the swing frame axes. Near the opposite of pose the widest allowed direction
// is chosen because the rotation axis is undefined there.
Vec2 decomposeSwing(const SwingFrame& frame, const Vec3& poseDirection,
                    const Vec3& boneDirection, const SwingLimit& limit);

// Builds a direction from rotation angles (A, B) in degrees.
Vec3 composeSwing(const SwingFrame& frame, const Vec3& poseDirection, const Vec2& swing);

// Pulls swing angles inside the allowed limit shape, returning the nearest
// point on the shape boundary when outside.
Vec2 clampSwing(const Vec2& swing, const SwingLimit& limit);

// Pulls a direction inside the limit and returns true when changed. A hinge
// (exactly one locked axis) projects onto the hinge plane and clamps in-plane.
bool clampDirection(const SwingFrame& frame, const Vec3& poseDirection,
                    const SwingLimit& limit, Vec3& inOutBoneDirection);

// Whether the limit allows every direction.
bool isUnlimited(const SwingLimit& limit);

// Returns a point on the limit shape boundary. Alpha cycles 0..1 around it.
Vec2 evaluateLimitBoundary(const SwingLimit& limit, float alpha);

} // namespace KawaiiPhysics::AngleLimit
