#pragma once

#include "jade/b2d/Rot.hpp"
#include "jade/b2d/Vec2.hpp"

namespace jade::b2d
{
    struct Transform
    {
        Vec2 p{};
        Rot q{};

        [[nodiscard]] static constexpr Transform Identity() noexcept
        {
            return {};
        }

        [[nodiscard]] constexpr Vec2 TransformPoint(Vec2 point) const noexcept
        {
            return { (q.c * point.x - q.s * point.y) + p.x, (q.s * point.x + q.c * point.y) + p.y };
        }

        [[nodiscard]] constexpr Vec2 InverseTransformPoint(Vec2 point) const noexcept
        {
            const float vx = point.x - p.x;
            const float vy = point.y - p.y;
            return { q.c * vx + q.s * vy, -q.s * vx + q.c * vy };
        }

        [[nodiscard]] constexpr bool operator==(const Transform&) const noexcept = default;
    };
} // namespace jade::b2d
