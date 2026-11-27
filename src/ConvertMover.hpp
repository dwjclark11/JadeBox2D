#pragma once

#include "Convert.hpp"

#include "jade/b2d/Explosion.hpp"
#include "jade/b2d/Mover.hpp"

#include <cstddef>

namespace jade::b2d::detail
{
    static_assert(sizeof(Plane) == sizeof(b2Plane) && alignof(Plane) == alignof(b2Plane));
    static_assert(offsetof(Plane, normal) == offsetof(b2Plane, normal));
    static_assert(offsetof(Plane, offset) == offsetof(b2Plane, offset));

    [[nodiscard]] inline b2Plane ToC(const Plane& p) noexcept
    {
        return Cast<b2Plane>(p);
    }

    [[nodiscard]] inline Plane FromC(const b2Plane& p) noexcept
    {
        return Cast<Plane>(p);
    }

    [[nodiscard]] inline PlaneResult FromC(const b2PlaneResult& r) noexcept
    {
        return { FromC(r.plane), FromC(r.point), r.hit };
    }

    [[nodiscard]] inline b2CollisionPlane ToC(const CollisionPlane& p) noexcept
    {
        return { ToC(p.plane), p.pushLimit, p.push, p.clipVelocity };
    }

    [[nodiscard]] inline CollisionPlane FromC(const b2CollisionPlane& p) noexcept
    {
        return { FromC(p.plane), p.pushLimit, p.push, p.clipVelocity };
    }

    [[nodiscard]] inline b2ExplosionDef ToC(const ExplosionDef& def) noexcept
    {
        b2ExplosionDef out = b2DefaultExplosionDef();
        out.maskBits = def.maskBits;
        out.position = ToC(def.position);
        out.radius = def.radius;
        out.falloff = def.falloff;
        out.impulsePerLength = def.impulsePerLength;
        return out;
    }

    [[nodiscard]] inline ExplosionDef FromC(const b2ExplosionDef& def) noexcept
    {
        return { def.maskBits, FromC(def.position), def.radius, def.falloff, def.impulsePerLength };
    }

    [[nodiscard]] inline bool IsValid(const ExplosionDef& def) noexcept
    {
        return IsValidVec2(def.position) && IsValidFloat(def.radius) && def.radius >= 0.0f &&
               IsValidFloat(def.falloff) && def.falloff >= 0.0f && IsValidFloat(def.impulsePerLength);
    }

    // Box2D asserts the mover radius is above twice the linear slop
    [[nodiscard]] inline bool IsValidMover(const Capsule& mover) noexcept
    {
        return IsValidVec2(mover.center1) && IsValidVec2(mover.center2) && IsValidFloat(mover.radius) &&
               mover.radius > 2.0f * 0.005f * b2GetLengthUnitsPerMeter();
    }
} // namespace jade::b2d::detail
