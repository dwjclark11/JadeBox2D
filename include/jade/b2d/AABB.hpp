#pragma once

#include "jade/b2d/Vec2.hpp"

namespace jade::b2d
{
    struct AABB
    {
        Vec2 lower{};
        Vec2 upper{};

        [[nodiscard]] constexpr Vec2 GetCenter() const noexcept
        {
            return { 0.5f * (lower.x + upper.x), 0.5f * (lower.y + upper.y) };
        }

        [[nodiscard]] constexpr Vec2 GetExtents() const noexcept
        {
            return { 0.5f * (upper.x - lower.x), 0.5f * (upper.y - lower.y) };
        }

        [[nodiscard]] constexpr bool IsValid() const noexcept
        {
            return upper.x >= lower.x && upper.y >= lower.y;
        }

        [[nodiscard]] constexpr bool Contains(const AABB& other) const noexcept
        {
            return lower.x <= other.lower.x && lower.y <= other.lower.y && other.upper.x <= upper.x &&
                   other.upper.y <= upper.y;
        }

        [[nodiscard]] constexpr bool Contains(Vec2 point) const noexcept
        {
            return lower.x <= point.x && point.x <= upper.x && lower.y <= point.y && point.y <= upper.y;
        }

        [[nodiscard]] constexpr bool Overlaps(const AABB& other) const noexcept
        {
            return !(other.lower.x > upper.x || other.lower.y > upper.y || lower.x > other.upper.x ||
                     lower.y > other.upper.y);
        }

        [[nodiscard]] constexpr AABB Union(const AABB& other) const noexcept
        {
            return { Min(lower, other.lower), Max(upper, other.upper) };
        }

        [[nodiscard]] constexpr bool operator==(const AABB&) const noexcept = default;
    };
} // namespace jade::b2d
