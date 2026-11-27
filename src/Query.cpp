#include "jade/b2d/Query.hpp"

#include "ConvertWorld.hpp"

namespace jade::b2d
{
    std::optional<ShapeProxy> ShapeProxy::FromPoints(std::span<const Vec2> points, float radius) noexcept
    {
        if (points.empty() || points.size() > static_cast<std::size_t>(MaxPolygonVertices) ||
            !detail::IsValidFloat(radius) || radius < 0.0f)
        {
            return std::nullopt;
        }

        ShapeProxy proxy;
        for (std::size_t i = 0; i < points.size(); ++i)
        {
            if (!detail::IsValidVec2(points[i]))
            {
                return std::nullopt;
            }

            proxy.m_Points[i] = points[i];
        }

        proxy.m_Count = static_cast<int>(points.size());
        proxy.m_Radius = radius;
        return proxy;
    }

    ShapeProxy ShapeProxy::FromCircle(const Circle& circle) noexcept
    {
        ShapeProxy proxy;
        proxy.m_Points[0] = circle.center;
        proxy.m_Count = 1;
        proxy.m_Radius = circle.radius;
        return proxy;
    }

    ShapeProxy ShapeProxy::FromCapsule(const Capsule& capsule) noexcept
    {
        ShapeProxy proxy;
        proxy.m_Points[0] = capsule.center1;
        proxy.m_Points[1] = capsule.center2;
        proxy.m_Count = 2;
        proxy.m_Radius = capsule.radius;
        return proxy;
    }

    ShapeProxy ShapeProxy::FromPolygon(const Polygon& polygon) noexcept
    {
        ShapeProxy proxy;
        const std::span<const Vec2> vertices = polygon.GetVertices();
        for (std::size_t i = 0; i < vertices.size(); ++i)
        {
            proxy.m_Points[i] = vertices[i];
        }

        proxy.m_Count = polygon.GetCount();
        proxy.m_Radius = polygon.GetRadius();
        return proxy;
    }

} // namespace jade::b2d
