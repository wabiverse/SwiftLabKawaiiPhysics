#include "KawaiiPhysics/Library/CoreTypes.h"

#include <algorithm>
#include <cmath>

namespace KawaiiPhysics {

// --- Vec2 --------------------------------------------------------------------

double Vec2::length() const {
    return std::sqrt(lengthSquared());
}

Vec2 Vec2::normalized() const {
    const double len = length();
    if (len <= static_cast<double>(kSmallNumber)) {
        return {};
    }
    return {x / len, y / len};
}

// --- Vec3 --------------------------------------------------------------------

double Vec3::length() const {
    return std::sqrt(lengthSquared());
}

Vec3 Vec3::normalized() const {
    return safeNormalized(Vec3::zero());
}

Vec3 Vec3::safeNormalized(const Vec3& fallback, double tolerance) const {
    const double len = length();
    if (len <= tolerance) {
        return fallback;
    }
    return {x / len, y / len, z / len};
}

// --- Quat --------------------------------------------------------------------

Quat Quat::fromAxisAngle(const Vec3& axis, double radians) {
    const Vec3 normalizedAxis = axis.safeNormalized(Vec3::axisZ());
    const double halfAngle = radians * 0.5;
    const double sinHalf = std::sin(halfAngle);
    return {
        normalizedAxis.x * sinHalf,
        normalizedAxis.y * sinHalf,
        normalizedAxis.z * sinHalf,
        std::cos(halfAngle),
    };
}

Quat Quat::findBetweenNormals(const Vec3& from, const Vec3& to) {
    const Vec3 a = from.safeNormalized(Vec3::axisX());
    const Vec3 b = to.safeNormalized(a);
    const double cosine = clamp(a.dot(b), -1.0, 1.0);
    if (cosine >= 1.0 - static_cast<double>(kSmallNumber)) {
        return Quat::identity();
    }
    if (cosine <= -1.0 + static_cast<double>(kSmallNumber)) {
        Vec3 axis = a.cross(Vec3::axisX());
        if (axis.lengthSquared() <= static_cast<double>(kSmallNumber)) {
            axis = a.cross(Vec3::axisY());
        }
        axis = axis.safeNormalized(Vec3::axisY());
        return Quat{axis.x, axis.y, axis.z, 0.0};
    }
    const Vec3 axis = a.cross(b);
    return Quat{axis.x, axis.y, axis.z, 1.0 + cosine}.normalized();
}

double Quat::length() const {
    return std::sqrt(lengthSquared());
}

Quat Quat::normalized() const {
    const double len = length();
    if (len <= static_cast<double>(kSmallNumber)) {
        return Quat::identity();
    }
    return {x / len, y / len, z / len, w / len};
}

Quat Quat::inverse() const {
    const double lenSq = lengthSquared();
    if (lenSq <= static_cast<double>(kSmallNumber)) {
        return Quat::identity();
    }
    return {-x / lenSq, -y / lenSq, -z / lenSq, w / lenSq};
}

Vec3 Quat::rotateVector(const Vec3& v) const {
    const Vec3 u{x, y, z};
    const Vec3 uv = u.cross(v);
    const Vec3 uuv = u.cross(uv);
    return v + (uv * w + uuv) * 2.0;
}

Quat quatSlerp(const Quat& a, const Quat& b, double alpha) {
    Quat from = a.normalized();
    Quat to = b.normalized();
    double cosine = from.dot(to);
    if (cosine < 0.0) {
        to = -to;
        cosine = -cosine;
    }
    cosine = clamp(cosine, -1.0, 1.0);
    if (cosine > 0.9995) {
        return Quat{
            lerp(from.x, to.x, alpha),
            lerp(from.y, to.y, alpha),
            lerp(from.z, to.z, alpha),
            lerp(from.w, to.w, alpha),
        }.normalized();
    }
    const double theta = std::acos(cosine);
    const double sinTheta = std::sin(theta);
    const double weightFrom = std::sin((1.0 - alpha) * theta) / sinTheta;
    const double weightTo = std::sin(alpha * theta) / sinTheta;
    return Quat{
        from.x * weightFrom + to.x * weightTo,
        from.y * weightFrom + to.y * weightTo,
        from.z * weightFrom + to.z * weightTo,
        from.w * weightFrom + to.w * weightTo,
    }.normalized();
}

// --- Transform ---------------------------------------------------------------

Transform Transform::operator*(const Transform& local) const {
    const Transform result{
        translation + rotation.rotateVector(Vec3{scale.x * local.translation.x, scale.y * local.translation.y, scale.z * local.translation.z}),
        (rotation * local.rotation).normalized(),
        {scale.x * local.scale.x, scale.y * local.scale.y, scale.z * local.scale.z},
    };
    return result;
}

Transform Transform::inverse() const {
    Transform result;
    result.rotation = rotation.inverse().normalized();
    result.scale = {1.0 / scale.x, 1.0 / scale.y, 1.0 / scale.z};
    result.translation = -result.rotation.rotateVector(Vec3{translation.x * result.scale.x, translation.y * result.scale.y, translation.z * result.scale.z});
    return result;
}

Transform Transform::withNormalizedRotation() const {
    Transform result = *this;
    result.rotation = rotation.normalized();
    return result;
}

} // namespace KawaiiPhysics
