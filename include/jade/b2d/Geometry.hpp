#pragma once

#include "jade/b2d/Rot.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"

#include <array>
#include <concepts>
#include <optional>
#include <span>

namespace jade::b2d
{
    inline constexpr int MaxPolygonVertices{ 8 };

    struct Circle
    {
        Vec2 center{};
        float radius{ 0.0f };

        [[nodiscard]] constexpr bool operator==(const Circle&) const noexcept = default;
    };

    struct Capsule
    {
        Vec2 center1{};
        Vec2 center2{};
        float radius{ 0.0f };

        [[nodiscard]] constexpr bool operator==(const Capsule&) const noexcept = default;
    };

    struct Segment
    {
        Vec2 point1{};
        Vec2 point2{};

        [[nodiscard]] constexpr bool operator==(const Segment&) const noexcept = default;
    };

    // One sided line segment with ghost points on each end to avoid ghost collisions
    struct ChainSegment
    {
        // Point before segment.point1
        Vec2 ghost1{};
        Segment segment{};
        // Point after segment.point2
        Vec2 ghost2{};

        [[nodiscard]] constexpr bool operator==(const ChainSegment&) const noexcept = default;
    };

    struct MassData
    {
        float mass{ 0.0f };
        Vec2 center{};
        float rotationalInertia{ 0.0f };

        [[nodiscard]] constexpr bool operator==(const MassData&) const noexcept = default;
    };

    class Polygon
    {
    public:
        constexpr Polygon() noexcept = default;

        [[nodiscard]] static Polygon MakeSquare(float halfWidth) noexcept;
        [[nodiscard]] static Polygon MakeBox(float halfWidth, float halfHeight) noexcept;
        [[nodiscard]] static Polygon MakeRoundedBox(float halfWidth, float halfHeight, float radius) noexcept;
        [[nodiscard]] static Polygon MakeOffsetBox(float halfWidth, float halfHeight, Vec2 center,
                                                   Rot rotation = {}) noexcept;
        [[nodiscard]] static Polygon MakeOffsetRoundedBox(float halfWidth, float halfHeight, Vec2 center, Rot rotation,
                                                          float radius) noexcept;
        [[nodiscard]] static std::optional<Polygon> FromPoints(std::span<const Vec2> points,
                                                               float radius = 0.0f) noexcept;

        [[nodiscard]] Polygon Transformed(const Transform& transform) const noexcept;

        [[nodiscard]] constexpr int GetCount() const noexcept
        {
            return m_Count;
        }

        [[nodiscard]] constexpr std::span<const Vec2> GetVertices() const noexcept
        {
            return { m_Vertices.data(), static_cast<std::size_t>(m_Count) };
        }

        [[nodiscard]] constexpr std::span<const Vec2> GetNormals() const noexcept
        {
            return { m_Normals.data(), static_cast<std::size_t>(m_Count) };
        }

        [[nodiscard]] constexpr Vec2 GetCentroid() const noexcept
        {
            return m_Centroid;
        }

        [[nodiscard]] constexpr float GetRadius() const noexcept
        {
            return m_Radius;
        }

    private:
        std::array<Vec2, MaxPolygonVertices> m_Vertices{};
        std::array<Vec2, MaxPolygonVertices> m_Normals{};
        Vec2 m_Centroid{};
        float m_Radius{ 0.0f };
        int m_Count{ 0 };
    };

    template <typename T>
    concept ShapeGeometry =
        std::same_as<T, Circle> || std::same_as<T, Capsule> || std::same_as<T, Segment> || std::same_as<T, Polygon>;

} // namespace jade::b2d
