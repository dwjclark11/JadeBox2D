#include "jade/b2d/Math.hpp"

#include "ConvertMover.hpp"
#include "ConvertWorld.hpp"

#include <cfloat>
#include <cmath>

namespace jade::b2d
{
    namespace detail
    {
        static_assert(sizeof(CosSin) == sizeof(b2CosSin));
        static_assert(offsetof(CosSin, cosine) == offsetof(b2CosSin, cosine));
        static_assert(offsetof(CosSin, sine) == offsetof(b2CosSin, sine));
    } // namespace detail

    float Atan2(float y, float x) noexcept
    {
        return b2Atan2(y, x);
    }

    CosSin ComputeCosSin(float radians) noexcept
    {
        return detail::Cast<CosSin>(b2ComputeCosSin(radians));
    }

    Rot ComputeRotationBetweenUnitVectors(Vec2 v1, Vec2 v2) noexcept
    {
        constexpr float tolerance = 100.0f * FLT_EPSILON;
        const bool unit1 = detail::IsValidVec2(v1) && std::abs(1.0f - std::sqrt(v1.x * v1.x + v1.y * v1.y)) < tolerance;
        const bool unit2 = detail::IsValidVec2(v2) && std::abs(1.0f - std::sqrt(v2.x * v2.x + v2.y * v2.y)) < tolerance;
        if (!unit1 || !unit2)
        {
            return Rot{};
        }

        return detail::FromC(b2ComputeRotationBetweenUnitVectors(detail::ToC(v1), detail::ToC(v2)));
    }

    bool IsValidAABB(const AABB& aabb) noexcept
    {
        return b2IsValidAABB(detail::ToC(aabb));
    }

    bool IsValidPlane(const Plane& plane) noexcept
    {
        return b2IsValidPlane(detail::ToC(plane));
    }

    bool IsValidPosition(Vec2 position) noexcept
    {
        return b2IsValidPos(detail::ToC(position));
    }

    bool IsValidWorldTransform(const Transform& transform) noexcept
    {
        return b2IsValidWorldTransform(detail::ToC(transform));
    }
} // namespace jade::b2d
