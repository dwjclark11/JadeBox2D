#pragma once

#include "jade/b2d/Vec2.hpp"

#include <array>
#include <cstdint>

namespace jade::b2d
{
    struct ManifoldPoint
    {
        // Contact point relative to body A center of mass, in world space
        Vec2 anchorA{};
        // Same for body B
        Vec2 anchorB{};
        // Negative when penetrating
        float separation{ 0.0f };
        // Impulse along the manifold normal
        float normalImpulse{ 0.0f };
        // Friction impulse
        float tangentImpulse{ 0.0f };
        // Normal impulse over all sub-steps and restitution
        float totalNormalImpulse{ 0.0f };
        // Relative normal speed before solving, negative when approaching
        float normalVelocity{ 0.0f };
        // Separation cached for contact recycling
        float baseSeparation{ 0.0f };
        // Identifies the point between two shapes
        std::uint16_t id{ 0 };
        // Existed on the previous step
        bool persisted{ false };

        [[nodiscard]] constexpr bool operator==(const ManifoldPoint&) const noexcept = default;
    };

    struct Manifold
    {
        // Unit normal in world space, from shape A to shape B
        Vec2 normal{};
        // Angular impulse from rolling resistance
        float rollingImpulse{ 0.0f };
        // At most two points in 2D
        std::array<ManifoldPoint, 2> points{};
        // 0, 1 or 2
        int pointCount{ 0 };

        [[nodiscard]] constexpr bool operator==(const Manifold&) const noexcept = default;
    };

} // namespace jade::b2d
