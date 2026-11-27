#pragma once

#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Manifold.hpp"
#include "jade/b2d/Vec2.hpp"

#include <functional>

namespace jade::b2d
{
    // The callbacks below can run on worker threads during Step, so they must be thread safe,
    // must not throw and must not modify or query the world

    // Return false to disable collision, only called when a shape has enableCustomFiltering
    using CustomFilterCallback = std::move_only_function<bool(ShapeId shapeIdA, ShapeId shapeIdB)>;

    // May edit the manifold, set pointCount to 0 to disable the contact, only for shapes with enablePreSolveEvents
    using PreSolveCallback = std::move_only_function<void(ShapeId shapeIdA, ShapeId shapeIdB, Manifold& manifold)>;

    // Return false to skip a continuous collision event, only for shapes with enablePreSolveEvents
    using PreContinuousCallback =
        std::move_only_function<bool(ShapeId shapeIdA, ShapeId shapeIdB, Vec2 point, Vec2 normal)>;

} // namespace jade::b2d
