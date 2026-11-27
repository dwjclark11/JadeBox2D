#pragma once

#include "jade/b2d/FunctionRef.hpp"
#include "jade/b2d/Geometry.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Vec2.hpp"

#include <array>
#include <optional>
#include <span>

namespace jade::b2d
{
    // Closest ray hit, the other fields are only valid when hit is true
    struct RayResult
    {
        ShapeId shapeId{};
        Vec2 point{};
        Vec2 normal{};
        float fraction{ 0.0f };
        int nodeVisits{ 0 };
        int leafVisits{ 0 };
        bool hit{ false };
    };

    // Result of casting a ray against one shape
    struct CastOutput
    {
        Vec2 normal{};
        Vec2 point{};
        float fraction{ 0.0f };
        int iterations{ 0 };
        bool hit{ false };

        [[nodiscard]] constexpr bool operator==(const CastOutput&) const noexcept = default;
    };

    // One hit passed to a cast callback
    struct CastHit
    {
        ShapeId shapeId{};
        Vec2 point{};
        // Zero for a shape cast that starts overlapping
        Vec2 normal{};
        float fraction{ 0.0f };
    };

    // Broad phase traversal counters
    struct TreeStats
    {
        int nodeVisits{ 0 };
        int leafVisits{ 0 };
    };

    // Convex point cloud with a radius, used for overlap and shape cast queries
    class ShapeProxy
    {
    public:
        constexpr ShapeProxy() noexcept = default;

        // 1 to MaxPolygonVertices points and a non-negative radius, otherwise empty
        [[nodiscard]] static std::optional<ShapeProxy> FromPoints(std::span<const Vec2> points,
                                                                  float radius = 0.0f) noexcept;
        [[nodiscard]] static ShapeProxy FromCircle(const Circle& circle) noexcept;
        [[nodiscard]] static ShapeProxy FromCapsule(const Capsule& capsule) noexcept;
        [[nodiscard]] static ShapeProxy FromPolygon(const Polygon& polygon) noexcept;

        [[nodiscard]] constexpr std::span<const Vec2> GetPoints() const noexcept
        {
            return { m_Points.data(), static_cast<std::size_t>(m_Count) };
        }

        [[nodiscard]] constexpr float GetRadius() const noexcept
        {
            return m_Radius;
        }

    private:
        std::array<Vec2, MaxPolygonVertices> m_Points{};
        int m_Count{ 0 };
        float m_Radius{ 0.0f };
    };

    // Return false to stop the query
    using OverlapCallback = FunctionRef<bool(ShapeId)>;

    // Return -1 to ignore the shape, 0 to stop, a fraction to clip the cast, 1 to continue unclipped
    using CastCallback = FunctionRef<float(const CastHit&)>;

} // namespace jade::b2d
