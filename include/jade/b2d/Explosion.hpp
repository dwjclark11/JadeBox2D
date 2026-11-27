#pragma once

#include "jade/b2d/Filter.hpp"
#include "jade/b2d/Vec2.hpp"

#include <cstdint>

namespace jade::b2d
{
    // Radial impulse on circles, capsules and polygons, shape geometry decides the impulse
    struct ExplosionDef
    {
        // Only shapes whose category is in the mask are affected
        std::uint64_t maskBits{ DefaultMaskBits };
        // Center in world space
        Vec2 position{};
        // Full impulse inside this radius (m)
        float radius{ 0.0f };
        // Distance past the radius where the impulse fades to zero (m)
        float falloff{ 0.0f };
        // Impulse per unit of perimeter facing the blast, negative implodes
        float impulsePerLength{ 0.0f };

        [[nodiscard]] static ExplosionDef Default();

        [[nodiscard]] constexpr bool operator==(const ExplosionDef&) const noexcept = default;
    };
} // namespace jade::b2d
