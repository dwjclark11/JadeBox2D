#include "jade/b2d/Geometry.hpp"

#include "Convert.hpp"

namespace jade::b2d
{
    Polygon Polygon::MakeSquare(float halfWidth) noexcept
    {
        return detail::FromC(b2MakeSquare(halfWidth));
    }

    Polygon Polygon::MakeBox(float halfWidth, float halfHeight) noexcept
    {
        return detail::FromC(b2MakeBox(halfWidth, halfHeight));
    }

    Polygon Polygon::MakeRoundedBox(float halfWidth, float halfHeight, float radius) noexcept
    {
        return detail::FromC(b2MakeRoundedBox(halfWidth, halfHeight, radius));
    }

    Polygon Polygon::MakeOffsetBox(float halfWidth, float halfHeight, Vec2 center, Rot rotation) noexcept
    {
        return detail::FromC(b2MakeOffsetBox(halfWidth, halfHeight, detail::ToC(center), detail::ToC(rotation)));
    }

    Polygon Polygon::MakeOffsetRoundedBox(float halfWidth, float halfHeight, Vec2 center, Rot rotation,
                                          float radius) noexcept
    {
        return detail::FromC(
            b2MakeOffsetRoundedBox(halfWidth, halfHeight, detail::ToC(center), detail::ToC(rotation), radius));
    }

    std::optional<Polygon> Polygon::FromPoints(std::span<const Vec2> points, float radius) noexcept
    {
        if (points.size() < 3 || points.size() > static_cast<std::size_t>(MaxPolygonVertices) ||
            !detail::IsValidFloat(radius) || radius < 0.0f)
        {
            return std::nullopt;
        }

        for (const Vec2 point : points)
        {
            if (!detail::IsValidVec2(point))
            {
                return std::nullopt;
            }
        }

        const b2Hull hull =
            b2ComputeHull(reinterpret_cast<const b2Vec2*>(points.data()), static_cast<int>(points.size()));
        if (hull.count == 0)
        {
            return std::nullopt;
        }

        return detail::FromC(b2MakePolygon(&hull, radius));
    }

    Polygon Polygon::Transformed(const Transform& transform) const noexcept
    {
        const b2Polygon source = detail::ToC(*this);
        return detail::FromC(b2TransformPolygon(detail::ToC(transform), &source));
    }

} // namespace jade::b2d
