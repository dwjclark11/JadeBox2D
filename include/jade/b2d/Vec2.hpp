#pragma once

#include <algorithm>
#include <cmath>

namespace jade::b2d
{
    struct Vec2
    {
        float x{ 0.0f };
        float y{ 0.0f };

        [[nodiscard]] constexpr Vec2 operator-() const noexcept
        {
            return { -x, -y };
        }

        constexpr Vec2& operator+=(Vec2 rhs) noexcept
        {
            x += rhs.x;
            y += rhs.y;
            return *this;
        }

        constexpr Vec2& operator-=(Vec2 rhs) noexcept
        {
            x -= rhs.x;
            y -= rhs.y;
            return *this;
        }

        constexpr Vec2& operator*=(float s) noexcept
        {
            x *= s;
            y *= s;
            return *this;
        }

        constexpr Vec2& operator/=(float s) noexcept
        {
            x /= s;
            y /= s;
            return *this;
        }

        [[nodiscard]] constexpr bool operator==(const Vec2&) const noexcept = default;
    };

    [[nodiscard]] constexpr Vec2 operator+(Vec2 a, Vec2 b) noexcept
    {
        return { a.x + b.x, a.y + b.y };
    }

    [[nodiscard]] constexpr Vec2 operator-(Vec2 a, Vec2 b) noexcept
    {
        return { a.x - b.x, a.y - b.y };
    }

    [[nodiscard]] constexpr Vec2 operator*(Vec2 v, float s) noexcept
    {
        return { v.x * s, v.y * s };
    }

    [[nodiscard]] constexpr Vec2 operator*(float s, Vec2 v) noexcept
    {
        return { s * v.x, s * v.y };
    }

    [[nodiscard]] constexpr Vec2 operator/(Vec2 v, float s) noexcept
    {
        return { v.x / s, v.y / s };
    }

    [[nodiscard]] constexpr float Dot(Vec2 a, Vec2 b) noexcept
    {
        return a.x * b.x + a.y * b.y;
    }

    [[nodiscard]] constexpr float Cross(Vec2 a, Vec2 b) noexcept
    {
        return a.x * b.y - a.y * b.x;
    }

    [[nodiscard]] constexpr Vec2 Cross(Vec2 v, float s) noexcept
    {
        return { s * v.y, -s * v.x };
    }

    [[nodiscard]] constexpr Vec2 Cross(float s, Vec2 v) noexcept
    {
        return { -s * v.y, s * v.x };
    }

    [[nodiscard]] constexpr Vec2 LeftPerp(Vec2 v) noexcept
    {
        return { -v.y, v.x };
    }

    [[nodiscard]] constexpr Vec2 RightPerp(Vec2 v) noexcept
    {
        return { v.y, -v.x };
    }

    [[nodiscard]] constexpr Vec2 Lerp(Vec2 a, Vec2 b, float t) noexcept
    {
        return { (1.0f - t) * a.x + t * b.x, (1.0f - t) * a.y + t * b.y };
    }

    [[nodiscard]] constexpr Vec2 Min(Vec2 a, Vec2 b) noexcept
    {
        return { a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y };
    }

    [[nodiscard]] constexpr Vec2 Max(Vec2 a, Vec2 b) noexcept
    {
        return { a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y };
    }

    [[nodiscard]] constexpr float LengthSquared(Vec2 v) noexcept
    {
        return v.x * v.x + v.y * v.y;
    }

    [[nodiscard]] constexpr float DistanceSquared(Vec2 a, Vec2 b) noexcept
    {
        return LengthSquared(b - a);
    }

    [[nodiscard]] inline float Length(Vec2 v) noexcept
    {
        return std::sqrt(v.x * v.x + v.y * v.y);
    }

    [[nodiscard]] inline float Distance(Vec2 a, Vec2 b) noexcept
    {
        return Length(b - a);
    }

    [[nodiscard]] inline Vec2 Normalize(Vec2 v) noexcept
    {
        const float length = Length(v);
        if (length < 1.1920929e-7f)
        {
            return {};
        }

        const float invLength = 1.0f / length;
        return { invLength * v.x, invLength * v.y };
    }
} // namespace jade::b2d
