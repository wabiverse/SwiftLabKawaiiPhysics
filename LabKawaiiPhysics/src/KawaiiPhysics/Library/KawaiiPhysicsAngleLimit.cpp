#include "KawaiiPhysics/Library/KawaiiPhysicsAngleLimit.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace KawaiiPhysics::AngleLimit {
namespace {

// Ranges at or below this are treated as locked; avoids numerical instability
// in very thin ellipses.
constexpr float kLockedExtentDegrees = 0.01f;

// Double precision converges in <= 12 iterations even for thin ellipses
// (180 deg / 0.02 deg) or axis-grazing points. A circle converges on iteration 1.
constexpr int kMaxClosestPointIterations = 12;
constexpr double kClosestPointTolerance = 1.0e-9;

// Allowed mismatch between forward axis and pose direction is 45 degrees.
constexpr double kMinForwardAxisAlignment = 0.70710678;

// Near anti-parallel, the cross-product direction depends on rounding error;
// do not trust the rotation axis below this sine threshold.
constexpr double kAntiParallelSine = 1.0e-4;

bool isLockedAxis(float minValue, float maxValue) {
    return maxValue <= kLockedExtentDegrees && -minValue <= kLockedExtentDegrees;
}

bool isFreeExtent(float extent) {
    return extent >= 180.0f - kLockedExtentDegrees;
}

Vec3 getRotationAxis(const Quat& rotation, Axis axis) {
    switch (axis) {
    case Axis::Y:
        return rotation.axisY();
    case Axis::Z:
        return rotation.axisZ();
    default:
        return rotation.axisX();
    }
}

const AxisAngleRange& getAxisRange(const PerAxisLimitAngle& limit, Axis axis) {
    switch (axis) {
    case Axis::Y:
        return limit.y;
    case Axis::Z:
        return limit.z;
    default:
        return limit.x;
    }
}

AxisAngleRange scaleAxisRange(const AxisAngleRange& range, float scale) {
    AxisAngleRange scaled;
    scaled.min = clamp(range.min * scale, -180.0f, 0.0f);
    scaled.max = clamp(range.max * scale, 0.0f, 180.0f);
    return scaled;
}

double findDeltaAngleDegrees(double angle1, double angle2) {
    double delta = angle2 - angle1;
    if (delta > 180.0) {
        delta -= 360.0;
    } else if (delta < -180.0) {
        delta += 360.0;
    }
    return delta;
}

double signOf(double value) {
    return value > 0.0 ? 1.0 : (value < 0.0 ? -1.0 : 0.0);
}

bool vectorsEqual(const Vec3& a, const Vec3& b, double tolerance) {
    return std::fabs(a.x - b.x) <= tolerance && std::fabs(a.y - b.y) <= tolerance &&
           std::fabs(a.z - b.z) <= tolerance;
}

double max3(double a, double b, double c) {
    return std::max(a, std::max(b, c));
}

// Finds the closest point on an ellipse for a first-quadrant point outside it
// (Eberly's root function solved by Newton's method). The root of an outside
// point is positive and the start is a lower bound, so denominators stay away
// from zero. The function is convex and approaches monotonically.
Vec2 findClosestPointOnEllipse(double pointX, double pointY, double extentX, double extentY) {
    const bool swapAxes = extentX < extentY;
    if (swapAxes) {
        std::swap(pointX, pointY);
        std::swap(extentX, extentY);
    }

    double closestX = 0.0;
    double closestY = 0.0;
    if (pointY <= 0.0) {
        closestX = extentX;
        closestY = 0.0;
    } else if (pointX <= 0.0) {
        closestX = 0.0;
        closestY = extentY;
    } else {
        const double normalizedX = pointX / extentX;
        const double normalizedY = pointY / extentY;
        const double extentRatio = extentX / extentY;
        const double extentRatioSquared = extentRatio * extentRatio;

        double root = max3(0.0, normalizedY - 1.0, extentRatioSquared * (normalizedX - 1.0));
        for (int iteration = 0; iteration < kMaxClosestPointIterations; ++iteration) {
            const double denominatorX = root + extentRatioSquared;
            const double denominatorY = root + 1.0;
            const double termX = extentRatioSquared * normalizedX / denominatorX;
            const double termY = normalizedY / denominatorY;
            const double value = termX * termX + termY * termY - 1.0;
            if (value <= kClosestPointTolerance) {
                break;
            }
            const double slope = -2.0 * (termX * termX / denominatorX + termY * termY / denominatorY);
            root -= value / slope;
        }

        closestX = extentRatioSquared * pointX / (root + extentRatioSquared);
        closestY = pointY / (root + 1.0);

        // Project back onto the boundary to remove residual error.
        const double boundaryScale =
            1.0 / std::sqrt((closestX / extentX) * (closestX / extentX) +
                            (closestY / extentY) * (closestY / extentY));
        closestX *= boundaryScale;
        closestY *= boundaryScale;
    }

    return swapAxes ? Vec2{closestY, closestX} : Vec2{closestX, closestY};
}

// Clamps a hinge rotating around a single axis. Projects onto the hinge plane
// and uses the in-plane angle, avoiding rotation-vector decomposition near the
// opposite of pose.
bool clampHingeDirection(const Vec3& hingeAxis, const Vec3& poseDirection, float minAngle,
                         float maxAngle, Vec3& inOutBoneDirection) {
    const Vec3 tangent = hingeAxis.cross(poseDirection);
    const double angleDegrees = radiansToDegrees(
        std::atan2(inOutBoneDirection.dot(tangent), inOutBoneDirection.dot(poseDirection)));

    double clampedAngle = angleDegrees;
    if (angleDegrees < static_cast<double>(minAngle) || angleDegrees > static_cast<double>(maxAngle)) {
        const double toMin = std::fabs(findDeltaAngleDegrees(angleDegrees, static_cast<double>(minAngle)));
        const double toMax = std::fabs(findDeltaAngleDegrees(angleDegrees, static_cast<double>(maxAngle)));
        clampedAngle = toMin < toMax ? static_cast<double>(minAngle) : static_cast<double>(maxAngle);
    }
    const double clampedRadians = degreesToRadians(clampedAngle);

    const Vec3 clamped = poseDirection * std::cos(clampedRadians) + tangent * std::sin(clampedRadians);
    if (vectorsEqual(clamped, inOutBoneDirection, static_cast<double>(kSmallNumber))) {
        return false;
    }

    inOutBoneDirection = clamped;
    return true;
}

} // namespace

Axis getTwistAxis(BoneForwardAxis forwardAxis) {
    switch (forwardAxis) {
    case BoneForwardAxis::YPositive:
    case BoneForwardAxis::YNegative:
        return Axis::Y;
    case BoneForwardAxis::ZPositive:
    case BoneForwardAxis::ZNegative:
        return Axis::Z;
    default:
        return Axis::X;
    }
}

void getSwingAxes(BoneForwardAxis forwardAxis, Axis& outAxisA, Axis& outAxisB) {
    switch (getTwistAxis(forwardAxis)) {
    case Axis::Y:
        outAxisA = Axis::X;
        outAxisB = Axis::Z;
        break;
    case Axis::Z:
        outAxisA = Axis::X;
        outAxisB = Axis::Y;
        break;
    default:
        outAxisA = Axis::Y;
        outAxisB = Axis::Z;
        break;
    }
}

SwingLimit makeSwingLimit(const PerAxisLimitAngle& limit, BoneForwardAxis forwardAxis) {
    Axis axisA = Axis::X;
    Axis axisB = Axis::Y;
    getSwingAxes(forwardAxis, axisA, axisB);

    const AxisAngleRange& rangeA = getAxisRange(limit, axisA);
    const AxisAngleRange& rangeB = getAxisRange(limit, axisB);

    SwingLimit swingLimit;
    swingLimit.minA = rangeA.min;
    swingLimit.maxA = rangeA.max;
    swingLimit.minB = rangeB.min;
    swingLimit.maxB = rangeB.max;
    return swingLimit;
}

PerAxisLimitAngle scalePerAxisLimitAngle(const PerAxisLimitAngle& limit, float scale) {
    const float clampedScale = scale > 0.0f ? scale : 0.0f;
    PerAxisLimitAngle scaled;
    scaled.x = scaleAxisRange(limit.x, clampedScale);
    scaled.y = scaleAxisRange(limit.y, clampedScale);
    scaled.z = scaleAxisRange(limit.z, clampedScale);
    return scaled;
}

SwingFrame makeSwingFrame(const Quat& parentPoseRotation, BoneForwardAxis forwardAxis,
                          const Vec3& poseDirection) {
    Vec3 forward = getRotationAxis(parentPoseRotation, getTwistAxis(forwardAxis));
    if (forward.dot(poseDirection) < 0.0) {
        // Near anti-parallel the between-vectors axis is undefined; use the nearer sign.
        forward = -forward;
    }

    const Quat alignment = Quat::findBetweenNormals(forward, poseDirection);

    Axis axisA = Axis::X;
    Axis axisB = Axis::Y;
    getSwingAxes(forwardAxis, axisA, axisB);

    SwingFrame frame;
    frame.axisA = alignment.rotateVector(getRotationAxis(parentPoseRotation, axisA));
    frame.axisB = alignment.rotateVector(getRotationAxis(parentPoseRotation, axisB));
    return frame;
}

bool isForwardAxisAligned(const Quat& parentPoseRotation, BoneForwardAxis forwardAxis,
                          const Vec3& poseDirection) {
    const Vec3 forward = getRotationAxis(parentPoseRotation, getTwistAxis(forwardAxis));
    return std::fabs(forward.dot(poseDirection)) >= kMinForwardAxisAlignment;
}

Vec2 decomposeSwing(const SwingFrame& frame, const Vec3& poseDirection,
                    const Vec3& boneDirection, const SwingLimit& limit) {
    const Vec3 cross = poseDirection.cross(boneDirection);
    const double sinAngle = cross.length();
    const double cosAngle = poseDirection.dot(boneDirection);

    if (cosAngle >= 0.0 && sinAngle <= static_cast<double>(kSmallNumber)) {
        return Vec2{0.0, 0.0};
    }

    const double angleDegrees = radiansToDegrees(std::atan2(sinAngle, cosAngle));

    if (cosAngle < 0.0 && sinAngle <= kAntiParallelSine) {
        // Exactly opposite pose can be reached by any rotation axis; choose widest allowed.
        const double angle = angleDegrees;
        const Vec2 candidates[] = {
            {angle, 0.0},
            {-angle, 0.0},
            {0.0, angle},
            {0.0, -angle},
        };
        const double extents[] = {
            static_cast<double>(limit.maxA),
            -static_cast<double>(limit.minA),
            static_cast<double>(limit.maxB),
            -static_cast<double>(limit.minB),
        };

        int widestIndex = 0;
        for (int index = 1; index < 4; ++index) {
            if (extents[index] > extents[widestIndex]) {
                widestIndex = index;
            }
        }
        return candidates[widestIndex];
    }

    const Vec3 rotationVector = cross * (angleDegrees / sinAngle);
    return Vec2{rotationVector.dot(frame.axisA), rotationVector.dot(frame.axisB)};
}

Vec3 composeSwing(const SwingFrame& frame, const Vec3& poseDirection, const Vec2& swing) {
    const Vec3 rotationVector = frame.axisA * swing.x + frame.axisB * swing.y;
    const double angleDegrees = rotationVector.length();
    if (angleDegrees <= static_cast<double>(kSmallNumber)) {
        return poseDirection;
    }

    const Vec3 axis = rotationVector / angleDegrees;
    return Quat::fromAxisAngle(axis, degreesToRadians(angleDegrees)).rotateVector(poseDirection);
}

Vec2 clampSwing(const Vec2& swing, const SwingLimit& limit) {
    // The allowed extent in each quadrant; continuous across axes because the
    // extent switches at 0.
    const double extentA = swing.x >= 0.0 ? static_cast<double>(limit.maxA)
                                          : -static_cast<double>(limit.minA);
    const double extentB = swing.y >= 0.0 ? static_cast<double>(limit.maxB)
                                          : -static_cast<double>(limit.minB);
    const double absA = std::fabs(swing.x);
    const double absB = std::fabs(swing.y);

    Vec2 clamped;
    if (extentA <= static_cast<double>(kLockedExtentDegrees)) {
        clamped = Vec2{0.0, std::min(absB, extentB)};
    } else if (extentB <= static_cast<double>(kLockedExtentDegrees)) {
        clamped = Vec2{std::min(absA, extentA), 0.0};
    } else {
        if ((absA / extentA) * (absA / extentA) + (absB / extentB) * (absB / extentB) <= 1.0) {
            return swing;
        }
        // Nearest point on the ellipse (shrinking toward the center would pull
        // back too much on thin ellipses).
        clamped = findClosestPointOnEllipse(absA, absB, extentA, extentB);
    }

    return Vec2{signOf(swing.x) * clamped.x, signOf(swing.y) * clamped.y};
}

bool clampDirection(const SwingFrame& frame, const Vec3& poseDirection,
                    const SwingLimit& limit, Vec3& inOutBoneDirection) {
    const bool lockedA = isLockedAxis(limit.minA, limit.maxA);
    const bool lockedB = isLockedAxis(limit.minB, limit.maxB);
    if (lockedA != lockedB) {
        return lockedA
                   ? clampHingeDirection(frame.axisB, poseDirection, limit.minB, limit.maxB,
                                         inOutBoneDirection)
                   : clampHingeDirection(frame.axisA, poseDirection, limit.minA, limit.maxA,
                                         inOutBoneDirection);
    }

    const Vec2 swing = decomposeSwing(frame, poseDirection, inOutBoneDirection, limit);
    const Vec2 clampedSwing = clampSwing(swing, limit);
    if (clampedSwing == swing) {
        return false;
    }

    inOutBoneDirection = composeSwing(frame, poseDirection, clampedSwing);
    return true;
}

bool isUnlimited(const SwingLimit& limit) {
    return isFreeExtent(limit.maxA) && isFreeExtent(-limit.minA) &&
           isFreeExtent(limit.maxB) && isFreeExtent(-limit.minB);
}

Vec2 evaluateLimitBoundary(const SwingLimit& limit, float alpha) {
    const double angle = static_cast<double>(alpha) * kTwoPi;
    const double cosAngle = std::cos(angle);
    const double sinAngle = std::sin(angle);
    const double extentA = cosAngle >= 0.0 ? static_cast<double>(limit.maxA)
                                           : -static_cast<double>(limit.minA);
    const double extentB = sinAngle >= 0.0 ? static_cast<double>(limit.maxB)
                                           : -static_cast<double>(limit.minB);
    return Vec2{extentA * cosAngle, extentB * sinAngle};
}

} // namespace KawaiiPhysics::AngleLimit
