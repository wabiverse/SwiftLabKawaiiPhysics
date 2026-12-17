#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

// Portable core vocabulary for KawaiiPhysicsLib.
//
// Conventions:
// - Geometry uses double precision (matching upstream engine double-precision vector/transform types);
//   simulation tuning parameters may remain float where upstream declares float.
// - Units follow upstream call sites: centimeters, seconds, and degrees in
//   settings (converted to radians by conversion helpers).
// - Transform composition `a * b` treats `b` as local/inner and `a` as the
//   parent/outer transform (affine translation + rotation + non-uniform scale,
//   no shear). See docs/architecture.md and docs/abstraction.md.

namespace KawaiiPhysics {

using BoneIndex = int32_t;
inline constexpr BoneIndex kInvalidBone = -1;

enum class Axis : uint8_t {
    X,
    Y,
    Z,
};

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kTwoPi = 6.28318530717958647692;
inline constexpr float kKindaSmallNumber = 1.0e-4f;
inline constexpr float kSmallNumber = 1.0e-8f;

// --- Generic math helpers ----------------------------------------------------

template <typename T>
constexpr T clamp(T value, T low, T high) {
    return value < low ? low : (value > high ? high : value);
}

template <typename T, typename U>
constexpr T lerp(const T& a, const T& b, U alpha) {
    return static_cast<T>(a + (b - a) * alpha);
}

inline constexpr float saturate(float value) { return clamp(value, 0.0f, 1.0f); }
inline constexpr double saturate(double value) { return clamp(value, 0.0, 1.0); }

template <typename T>
bool isFinite(T value) {
    return std::isfinite(static_cast<double>(value)) != 0;
}

template <typename T, typename U>
constexpr bool isNearlyEqual(T a, T b, U tolerance) {
    const T diff = a > b ? a - b : b - a;
    return diff <= static_cast<T>(tolerance);
}

template <typename T>
constexpr T degreesToRadians(T degrees) {
    return static_cast<T>(static_cast<double>(degrees) * (kPi / 180.0));
}

template <typename T>
constexpr T radiansToDegrees(T radians) {
    return static_cast<T>(static_cast<double>(radians) * (180.0 / kPi));
}

// --- Vectors -----------------------------------------------------------------

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Vec2() = default;
    constexpr Vec2(double inX, double inY) : x(inX), y(inY) {}

    constexpr Vec2 operator+(const Vec2& other) const { return {x + other.x, y + other.y}; }
    constexpr Vec2 operator-(const Vec2& other) const { return {x - other.x, y - other.y}; }
    constexpr Vec2 operator*(double scalar) const { return {x * scalar, y * scalar}; }
    constexpr Vec2 operator/(double scalar) const { return {x / scalar, y / scalar}; }
    constexpr Vec2 operator-() const { return {-x, -y}; }
    Vec2& operator+=(const Vec2& other) { x += other.x; y += other.y; return *this; }
    Vec2& operator-=(const Vec2& other) { x -= other.x; y -= other.y; return *this; }
    constexpr bool operator==(const Vec2& other) const { return x == other.x && y == other.y; }
    constexpr bool operator!=(const Vec2& other) const { return !(*this == other); }

    constexpr double dot(const Vec2& other) const { return x * other.x + y * other.y; }
    constexpr double lengthSquared() const { return dot(*this); }
    double length() const;
    Vec2 normalized() const;
    bool isNearlyZero(double tolerance = static_cast<double>(kSmallNumber)) const {
        return std::fabs(x) <= tolerance && std::fabs(y) <= tolerance;
    }
};

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double inX, double inY, double inZ) : x(inX), y(inY), z(inZ) {}
    explicit constexpr Vec3(double value) : x(value), y(value), z(value) {}

    static constexpr Vec3 zero() { return {0.0, 0.0, 0.0}; }
    static constexpr Vec3 one() { return {1.0, 1.0, 1.0}; }
    static constexpr Vec3 axisX() { return {1.0, 0.0, 0.0}; }
    static constexpr Vec3 axisY() { return {0.0, 1.0, 0.0}; }
    static constexpr Vec3 axisZ() { return {0.0, 0.0, 1.0}; }

    constexpr Vec3 operator+(const Vec3& other) const { return {x + other.x, y + other.y, z + other.z}; }
    constexpr Vec3 operator-(const Vec3& other) const { return {x - other.x, y - other.y, z - other.z}; }
    constexpr Vec3 operator*(double scalar) const { return {x * scalar, y * scalar, z * scalar}; }
    constexpr Vec3 operator*(const Vec3& other) const { return {x * other.x, y * other.y, z * other.z}; }
    constexpr Vec3 operator/(double scalar) const { return {x / scalar, y / scalar, z / scalar}; }
    constexpr Vec3 operator/(const Vec3& other) const { return {x / other.x, y / other.y, z / other.z}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3& operator+=(const Vec3& other) { x += other.x; y += other.y; z += other.z; return *this; }
    Vec3& operator-=(const Vec3& other) { x -= other.x; y -= other.y; z -= other.z; return *this; }
    Vec3& operator*=(double scalar) { x *= scalar; y *= scalar; z *= scalar; return *this; }
    Vec3& operator/=(double scalar) { x /= scalar; y /= scalar; z /= scalar; return *this; }
    constexpr bool operator==(const Vec3& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
    constexpr bool operator!=(const Vec3& other) const { return !(*this == other); }

    double operator[](int index) const { return index == 0 ? x : (index == 1 ? y : z); }
    double& operator[](int index) { return index == 0 ? x : (index == 1 ? y : z); }

    constexpr double dot(const Vec3& other) const { return x * other.x + y * other.y + z * other.z; }
    constexpr Vec3 cross(const Vec3& other) const {
        return {y * other.z - z * other.y, z * other.x - x * other.z, x * other.y - y * other.x};
    }
    constexpr double lengthSquared() const { return dot(*this); }
    double length() const;
    Vec3 normalized() const;
    Vec3 safeNormalized(const Vec3& fallback = Vec3::zero(), double tolerance = static_cast<double>(kSmallNumber)) const;
    bool isNearlyZero(double tolerance = static_cast<double>(kSmallNumber)) const {
        return std::fabs(x) <= tolerance && std::fabs(y) <= tolerance && std::fabs(z) <= tolerance;
    }
};

inline constexpr Vec3 operator*(double scalar, const Vec3& v) { return v * scalar; }

// --- Matrices ----------------------------------------------------------------
// Row-major 4x4 matrix. Only the basic storage/identity type is provided in the
// scaffold; algorithm tasks add specialized operations alongside their port.

struct Mat4 {
    double m[4][4] = {
        {1.0, 0.0, 0.0, 0.0},
        {0.0, 1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0, 0.0},
        {0.0, 0.0, 0.0, 1.0},
    };

    static constexpr Mat4 identity() { return Mat4{}; }
};

// --- Quaternions -------------------------------------------------------------

struct Quat {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;

    constexpr Quat() = default;
    constexpr Quat(double inX, double inY, double inZ, double inW) : x(inX), y(inY), z(inZ), w(inW) {}

    static constexpr Quat identity() { return Quat{}; }
    static Quat fromAxisAngle(const Vec3& axis, double radians);
    // Shortest-arc rotation between two directions (normalizes both inputs).
    static Quat findBetweenNormals(const Vec3& from, const Vec3& to);

    constexpr Quat operator*(const Quat& other) const {
        return {
            w * other.x + x * other.w + y * other.z - z * other.y,
            w * other.y - x * other.z + y * other.w + z * other.x,
            w * other.z + x * other.y - y * other.x + z * other.w,
            w * other.w - x * other.x - y * other.y - z * other.z,
        };
    }
    constexpr Quat operator-() const { return {-x, -y, -z, -w}; }
    constexpr bool operator==(const Quat& other) const {
        return x == other.x && y == other.y && z == other.z && w == other.w;
    }
    constexpr bool operator!=(const Quat& other) const { return !(*this == other); }

    constexpr double dot(const Quat& other) const { return x * other.x + y * other.y + z * other.z + w * other.w; }
    constexpr double lengthSquared() const { return dot(*this); }
    double length() const;
    Quat normalized() const;
    Quat conjugate() const { return {-x, -y, -z, w}; }
    Quat inverse() const;

    Vec3 rotateVector(const Vec3& v) const;
    Vec3 inverseRotateVector(const Vec3& v) const { return conjugate().rotateVector(v); }

    Vec3 axisX() const { return rotateVector({1.0, 0.0, 0.0}); }
    Vec3 axisY() const { return rotateVector({0.0, 1.0, 0.0}); }
    Vec3 axisZ() const { return rotateVector({0.0, 0.0, 1.0}); }

    bool isNearlyZero(double tolerance = static_cast<double>(kSmallNumber)) const {
        const Quat identity{};
        return std::fabs(x - identity.x) <= tolerance && std::fabs(y - identity.y) <= tolerance &&
               std::fabs(z - identity.z) <= tolerance && std::fabs(w - identity.w) <= tolerance;
    }

    // Rotate a direction vector by this unit quaternion (same as rotateVector).
    Vec3 rotateDirection(const Vec3& direction) const { return rotateVector(direction); }
};

Quat quatSlerp(const Quat& a, const Quat& b, double alpha);

// --- Transforms --------------------------------------------------------------

struct Transform {
    Vec3 translation{0.0, 0.0, 0.0};
    Quat rotation{};
    Vec3 scale{1.0, 1.0, 1.0};

    static Transform identity() { return Transform{}; }

    Transform operator*(const Transform& local) const;
    Transform inverse() const;

    Vec3 transformPosition(const Vec3& position) const {
        return translation + rotation.rotateVector(Vec3{scale.x * position.x, scale.y * position.y, scale.z * position.z});
    }
    Vec3 transformVector(const Vec3& vector) const {
        return rotation.rotateVector(Vec3{scale.x * vector.x, scale.y * vector.y, scale.z * vector.z});
    }
    Vec3 inverseTransformVector(const Vec3& vector) const {
        const Vec3 unrotated = rotation.inverseRotateVector(vector);
        return {unrotated.x / scale.x, unrotated.y / scale.y, unrotated.z / scale.z};
    }
    Vec3 inverseTransformPosition(const Vec3& position) const {
        return inverseTransformVector(position - translation);
    }
    Transform withNormalizedRotation() const;
};

// --- Geometric primitives and small value types -----------------------------

struct Plane {
    Vec3 normal{0.0, 0.0, 0.0};
    double w = 0.0;

    constexpr Plane() = default;
    constexpr Plane(double inX, double inY, double inZ, double inW) : normal(inX, inY, inZ), w(inW) {}
    constexpr Plane(const Vec3& inNormal, double inW) : normal(inNormal), w(inW) {}
};

struct Box {
    Vec3 min{0.0, 0.0, 0.0};
    Vec3 max{0.0, 0.0, 0.0};

    constexpr Box() = default;
    constexpr Box(const Vec3& inMin, const Vec3& inMax) : min(inMin), max(inMax) {}
    constexpr Box operator+(const Vec3& offset) const { return {min + offset, max + offset}; }
    bool isValid() const { return min.x <= max.x && min.y <= max.y && min.z <= max.z; }
    Vec3 center() const { return (min + max) * 0.5; }
    Vec3 extent() const { return (max - min) * 0.5; }
};

struct Sphere {
    Vec3 center{0.0, 0.0, 0.0};
    double radius = 0.0;

    constexpr Sphere() = default;
    constexpr Sphere(const Vec3& inCenter, double inRadius) : center(inCenter), radius(inRadius) {}
};

struct BoxSphereBounds {
    Vec3 origin{0.0, 0.0, 0.0};
    double boxExtent = 0.0;
    double sphereRadius = 0.0;

    constexpr BoxSphereBounds() = default;
    constexpr BoxSphereBounds(const Vec3& inOrigin, double inBoxExtent, double inSphereRadius)
        : origin(inOrigin), boxExtent(inBoxExtent), sphereRadius(inSphereRadius) {}
};

struct IntervalF {
    float min = 0.0f;
    float max = 0.0f;
};

struct Color {
    float r = 0.0f;
    float g = 0.0f;
    float b = 0.0f;
    float a = 1.0f;

    constexpr Color() = default;
    constexpr Color(float inR, float inG, float inB, float inA = 1.0f) : r(inR), g(inG), b(inB), a(inA) {}
};

} // namespace KawaiiPhysics
