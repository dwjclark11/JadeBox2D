#pragma once

#include "jade/b2d/Vec2.hpp"

namespace jade::b2d
{
    struct Rot
    {
        float c{ 1.0f };
        float s{ 0.0f };

        [[nodiscard]] static constexpr Rot Identity() noexcept
        {
            return {};
        }

        [[nodiscard]] static Rot FromAngle(float radians) noexcept;

        [[nodiscard]] static constexpr Rot FromUnitVector(Vec2 unit) noexcept
        {
            return { unit.x, unit.y };
        }

        [[nodiscard]] float GetAngle() const noexcept;

        [[nodiscard]] constexpr Vec2 GetXAxis() const noexcept
        {
            return { c, s };
        }

        [[nodiscard]] constexpr Vec2 GetYAxis() const noexcept
        {
            return { -s, c };
        }

        [[nodiscard]] constexpr Vec2 Rotate(Vec2 v) const noexcept
        {
            return { c * v.x - s * v.y, s * v.x + c * v.y };
        }

        [[nodiscard]] constexpr Vec2 InverseRotate(Vec2 v) const noexcept
        {
            return { c * v.x + s * v.y, -s * v.x + c * v.y };
        }

        [[nodiscard]] constexpr bool operator==(const Rot&) const noexcept = default;
    };

    [[nodiscard]] constexpr Rot operator*(Rot q, Rot r) noexcept
    {
        return { q.c * r.c - q.s * r.s, q.s * r.c + q.c * r.s };
    }

    [[nodiscard]] constexpr Rot InverseMultiply(Rot q, Rot r) noexcept
    {
        return { q.c * r.c + q.s * r.s, q.c * r.s - q.s * r.c };
    }
} // namespace jade::b2d
