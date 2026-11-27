#pragma once

#include "jade/b2d/AABB.hpp"
#include "jade/b2d/Mover.hpp"
#include "jade/b2d/Rot.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"

namespace jade::b2d
{
    struct CosSin
    {
        float cosine{ 1.0f };
        float sine{ 0.0f };

        [[nodiscard]] constexpr bool operator==(const CosSin&) const noexcept = default;
    };

    // Box2D approximations, identical on every platform so they are safe for deterministic code
    [[nodiscard]] float Atan2(float y, float x) noexcept;
    [[nodiscard]] CosSin ComputeCosSin(float radians) noexcept;

    // Both inputs must be unit length, otherwise the identity rotation is returned
    [[nodiscard]] Rot ComputeRotationBetweenUnitVectors(Vec2 v1, Vec2 v2) noexcept;

    // Not NaN or infinity and upper is not below lower
    [[nodiscard]] bool IsValidAABB(const AABB& aabb) noexcept;
    // Unit normal and a finite offset
    [[nodiscard]] bool IsValidPlane(const Plane& plane) noexcept;
    // Not NaN or infinity
    [[nodiscard]] bool IsValidPosition(Vec2 position) noexcept;
    // Finite position and a normalized rotation
    [[nodiscard]] bool IsValidWorldTransform(const Transform& transform) noexcept;

} // namespace jade::b2d
