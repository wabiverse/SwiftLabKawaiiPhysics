#pragma once

#include <KawaiiPhysics/Library/CoreTypes.h>

#include <string_view>

namespace KawaiiPhysics {

enum class LogLevel : uint8_t {
    debug,
    info,
    warning,
    error,
};

class Logger {
public:
    virtual ~Logger() = default;
    virtual void log(LogLevel level, std::string_view category, std::string_view message) = 0;
};

// Optional debug visualization hook. Host adapters implement it with engine
// DrawDebug/PDI or the LabGL overlay; null in Services disables debug drawing.
class DebugRenderer {
public:
    virtual ~DebugRenderer() = default;
    virtual void line(const Vec3& from, const Vec3& to, const Color& color) = 0;
    virtual void sphere(const Vec3& center, double radius, const Color& color) = 0;
    virtual void capsule(const Vec3& start, const Vec3& end, double radius, const Color& color) {
        (void)start; (void)end; (void)radius; (void)color;
    }
    virtual void box(const Transform& transform, const Vec3& extent, const Color& color) {
        (void)transform; (void)extent; (void)color;
    }
    virtual void arrow(const Vec3& origin, const Vec3& direction, double length, const Color& color) {
        (void)origin; (void)direction; (void)length; (void)color;
    }
};

// Injected randomness replacing engine global random helpers. Core provides a
// deterministic seeded default; hosts/tests may inject their own implementation.
class RandomSource {
public:
    virtual ~RandomSource() = default;
    virtual double uniform01() = 0;
    virtual double range(double low, double high) = 0;
    virtual Vec3 randomUnitVector() = 0;
    virtual Vec3 randomCone(const Vec3& direction, double angleRadians) = 0;
};

} // namespace KawaiiPhysics
