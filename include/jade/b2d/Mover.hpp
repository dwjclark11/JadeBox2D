#pragma once

#include "jade/b2d/FunctionRef.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Vec2.hpp"

#include <limits>
#include <span>

namespace jade::b2d
{
    // Plane with a unit normal, separation = dot(normal, point) - offset
    // Planes from CollideMover are relative to the mover, so a point is a translation of the mover
    struct Plane
    {
        Vec2 normal{};
        float offset{ 0.0f };

        [[nodiscard]] constexpr float Separation(Vec2 point) const noexcept
        {
            return (normal.x * point.x + normal.y * point.y) - offset;
        }

        [[nodiscard]] constexpr bool operator==(const Plane&) const noexcept = default;
    };

    // Plane gathered by CollideMover
    struct PlaneResult
    {
        Plane plane{};
        // Collision point on the shape, Box2D 3.2 reports it in the shape's local frame
        Vec2 point{};
        // False means the plane should be ignored
        bool hit{ false };
    };

    // Input to SolvePlanes and ClipVector, usually built from a PlaneResult
    struct CollisionPlane
    {
        Plane plane{};
        // Most the solver may push the mover out (m), the default is as rigid as possible
        float pushLimit{ std::numeric_limits<float>::max() };
        // Push the solver applied (m), written by SolvePlanes
        float push{ 0.0f };
        // Clip velocity against this plane, turn off for soft planes
        bool clipVelocity{ true };
    };

    struct PlaneSolverResult
    {
        // Final translation of the mover
        Vec2 delta{};
        // Solver iterations used, for diagnostics
        int iterationCount{ 0 };
    };

    // Return false to stop gathering planes
    using PlaneCallback = FunctionRef<bool(ShapeId, const PlaneResult&)>;

    // Finds the translation closest to targetDelta that satisfies the planes, updates push on each plane
    [[nodiscard]] PlaneSolverResult SolvePlanes(Vec2 targetDelta, std::span<CollisionPlane> planes) noexcept;

    // Removes the velocity component into each plane that pushed and has clipVelocity set
    [[nodiscard]] Vec2 ClipVector(Vec2 vector, std::span<const CollisionPlane> planes) noexcept;
} // namespace jade::b2d
