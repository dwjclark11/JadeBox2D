#pragma once

#include "Convert.hpp"

#include "jade/b2d/Events.hpp"
#include "jade/b2d/Manifold.hpp"
#include "jade/b2d/Query.hpp"

#include <cstddef>
#include <span>

namespace jade::b2d::detail
{
    static_assert(sizeof(ManifoldPoint) == sizeof(b2ManifoldPoint));
    static_assert(offsetof(ManifoldPoint, anchorA) == offsetof(b2ManifoldPoint, anchorA));
    static_assert(offsetof(ManifoldPoint, anchorB) == offsetof(b2ManifoldPoint, anchorB));
    static_assert(offsetof(ManifoldPoint, separation) == offsetof(b2ManifoldPoint, separation));
    static_assert(offsetof(ManifoldPoint, normalImpulse) == offsetof(b2ManifoldPoint, normalImpulse));
    static_assert(offsetof(ManifoldPoint, tangentImpulse) == offsetof(b2ManifoldPoint, tangentImpulse));
    static_assert(offsetof(ManifoldPoint, totalNormalImpulse) == offsetof(b2ManifoldPoint, totalNormalImpulse));
    static_assert(offsetof(ManifoldPoint, normalVelocity) == offsetof(b2ManifoldPoint, normalVelocity));
    static_assert(offsetof(ManifoldPoint, baseSeparation) == offsetof(b2ManifoldPoint, baseSeparation));
    static_assert(offsetof(ManifoldPoint, id) == offsetof(b2ManifoldPoint, id));
    static_assert(offsetof(ManifoldPoint, persisted) == offsetof(b2ManifoldPoint, persisted));
    static_assert(sizeof(Manifold) == sizeof(b2Manifold) && alignof(Manifold) == alignof(b2Manifold));
    static_assert(offsetof(Manifold, normal) == offsetof(b2Manifold, normal));
    static_assert(offsetof(Manifold, rollingImpulse) == offsetof(b2Manifold, rollingImpulse));
    static_assert(offsetof(Manifold, points) == offsetof(b2Manifold, points));
    static_assert(offsetof(Manifold, pointCount) == offsetof(b2Manifold, pointCount));

    static_assert(sizeof(ContactBeginTouchEvent) == sizeof(b2ContactBeginTouchEvent));
    static_assert(offsetof(ContactBeginTouchEvent, shapeIdA) == offsetof(b2ContactBeginTouchEvent, shapeIdA));
    static_assert(offsetof(ContactBeginTouchEvent, shapeIdB) == offsetof(b2ContactBeginTouchEvent, shapeIdB));
    static_assert(offsetof(ContactBeginTouchEvent, contactId) == offsetof(b2ContactBeginTouchEvent, contactId));
    static_assert(sizeof(ContactEndTouchEvent) == sizeof(b2ContactEndTouchEvent));
    static_assert(offsetof(ContactEndTouchEvent, shapeIdA) == offsetof(b2ContactEndTouchEvent, shapeIdA));
    static_assert(offsetof(ContactEndTouchEvent, shapeIdB) == offsetof(b2ContactEndTouchEvent, shapeIdB));
    static_assert(offsetof(ContactEndTouchEvent, contactId) == offsetof(b2ContactEndTouchEvent, contactId));
    static_assert(sizeof(ContactHitEvent) == sizeof(b2ContactHitEvent));
    static_assert(offsetof(ContactHitEvent, shapeIdA) == offsetof(b2ContactHitEvent, shapeIdA));
    static_assert(offsetof(ContactHitEvent, shapeIdB) == offsetof(b2ContactHitEvent, shapeIdB));
    static_assert(offsetof(ContactHitEvent, contactId) == offsetof(b2ContactHitEvent, contactId));
    static_assert(offsetof(ContactHitEvent, point) == offsetof(b2ContactHitEvent, point));
    static_assert(offsetof(ContactHitEvent, normal) == offsetof(b2ContactHitEvent, normal));
    static_assert(offsetof(ContactHitEvent, approachSpeed) == offsetof(b2ContactHitEvent, approachSpeed));
    static_assert(sizeof(SensorBeginTouchEvent) == sizeof(b2SensorBeginTouchEvent));
    static_assert(offsetof(SensorBeginTouchEvent, sensorShapeId) == offsetof(b2SensorBeginTouchEvent, sensorShapeId));
    static_assert(offsetof(SensorBeginTouchEvent, visitorShapeId) == offsetof(b2SensorBeginTouchEvent, visitorShapeId));
    static_assert(sizeof(SensorEndTouchEvent) == sizeof(b2SensorEndTouchEvent));
    static_assert(offsetof(SensorEndTouchEvent, sensorShapeId) == offsetof(b2SensorEndTouchEvent, sensorShapeId));
    static_assert(offsetof(SensorEndTouchEvent, visitorShapeId) == offsetof(b2SensorEndTouchEvent, visitorShapeId));
    static_assert(sizeof(BodyMoveEvent) == sizeof(b2BodyMoveEvent));
    static_assert(offsetof(BodyMoveEvent, userData) == offsetof(b2BodyMoveEvent, userData));
    static_assert(offsetof(BodyMoveEvent, transform) == offsetof(b2BodyMoveEvent, transform));
    static_assert(offsetof(BodyMoveEvent, bodyId) == offsetof(b2BodyMoveEvent, bodyId));
    static_assert(offsetof(BodyMoveEvent, fellAsleep) == offsetof(b2BodyMoveEvent, fellAsleep));

    static_assert(sizeof(QueryFilter) == sizeof(b2QueryFilter));
    static_assert(offsetof(QueryFilter, categoryBits) == offsetof(b2QueryFilter, categoryBits));
    static_assert(offsetof(QueryFilter, maskBits) == offsetof(b2QueryFilter, maskBits));
    static_assert(sizeof(ShapeProxy) == sizeof(b2ShapeProxy) && alignof(ShapeProxy) == alignof(b2ShapeProxy));

    [[nodiscard]] inline b2Manifold ToC(const Manifold& m) noexcept
    {
        return Cast<b2Manifold>(m);
    }

    [[nodiscard]] inline Manifold FromC(const b2Manifold& m) noexcept
    {
        return Cast<Manifold>(m);
    }

    [[nodiscard]] inline b2QueryFilter ToC(const QueryFilter& f) noexcept
    {
        return Cast<b2QueryFilter>(f);
    }

    [[nodiscard]] inline b2ShapeProxy ToC(const ShapeProxy& p) noexcept
    {
        return Cast<b2ShapeProxy>(p);
    }

    [[nodiscard]] inline ShapeProxy FromC(const b2ShapeProxy& p) noexcept
    {
        return Cast<ShapeProxy>(p);
    }

    [[nodiscard]] inline b2AABB ToC(const AABB& box) noexcept
    {
        return Cast<b2AABB>(box);
    }

    [[nodiscard]] inline RayResult FromC(const b2RayResult& r) noexcept
    {
        return { FromC(r.shapeId), FromC(r.point), FromC(r.normal), r.fraction, r.nodeVisits, r.leafVisits, r.hit };
    }

    [[nodiscard]] inline TreeStats FromC(const b2TreeStats& s) noexcept
    {
        return { s.nodeVisits, s.leafVisits };
    }

    [[nodiscard]] inline bool IsValid(const AABB& box) noexcept
    {
        return IsValidVec2(box.lower) && IsValidVec2(box.upper) && box.IsValid();
    }

    // Layout is checked above, the event arrays are read in place without copying
    template <typename To, typename From>
    [[nodiscard]] std::span<const To> MakeSpan(const From* pData, int count) noexcept
    {
        static_assert(sizeof(To) == sizeof(From) && alignof(To) == alignof(From));
        if (pData == nullptr || count <= 0)
        {
            return {};
        }

        return { reinterpret_cast<const To*>(pData), static_cast<std::size_t>(count) };
    }
} // namespace jade::b2d::detail
