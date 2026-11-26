#pragma once

#include "jade/b2d/Enums.hpp"
#include "jade/b2d/Filter.hpp"
#include "jade/b2d/Geometry.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/ShapeDef.hpp"
#include "jade/b2d/Vec2.hpp"

#include <cstdint>
#include <optional>

namespace jade::b2d
{
    // Surface properties of a shape
    struct SurfaceMaterial
    {
        // Coulomb friction, usually 0 to 1
        float friction{ 0.6f };
        // Bounciness, usually 0 to 1
        float restitution{ 0.0f };
        // Resistance to rolling, usually 0 to 1
        float rollingResistance{ 0.0f };
        // Surface speed along the tangent, for conveyor belts
        float tangentSpeed{ 0.0f };
        // Your own material id, passed to query results and mixing callbacks, unused by Box2D
        std::uint64_t userMaterialId{ 0 };
        // Debug draw color override
        std::uint32_t customColor{ 0 };

        [[nodiscard]] constexpr bool operator==(const SurfaceMaterial&) const noexcept = default;
    };

    struct ShapeDef
    {
        // Opaque user pointer stored on the shape
        void* userData{ nullptr };
        // Friction, restitution and related surface settings
        SurfaceMaterial material{};
        // Interior density (kg/m^2), drives body mass
        float density{ 1.0f };
        // Collision category, mask and group
        Filter filter{};
        // Run the custom filter callback, only one shape of a pair needs it
        bool enableCustomFiltering{ false };
        // Reports overlaps but never collides, still adds mass if density is non-zero
        bool isSensor{ false };
        // Sensor events for this shape, both shapes of a pair need it, off even for sensors
        bool enableSensorEvents{ false };
        // Contact begin and end events, moving bodies only, one shape of a pair needs it
        bool enableContactEvents{ false };
        // Hit events above the world hit threshold, moving bodies only, one shape of a pair needs it
        bool enableHitEvents{ false };
        // Pre-solve callback, dynamic bodies only, expensive and must be thread safe
        bool enablePreSolveEvents{ false };
        // Scan for contacts on the next step, turn off to speed up creating many static shapes
        bool invokeContactCreation{ true };
        // Recompute body mass on creation, if false call UpdateMassFromShapes or SetMassData before stepping
        bool updateBodyMass{ true };

        [[nodiscard]] static ShapeDef Default();

        [[nodiscard]] bool operator==(const ShapeDef&) const noexcept = default;
    };
} // namespace jade::b2d
