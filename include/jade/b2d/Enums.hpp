#pragma once

namespace jade::b2d
{
    enum class BodyType : int
    {
        Static = 0,
        Kinematic = 1,
        Dynamic = 2
    };

    enum class ShapeType : int
    {
        Circle = 0,
        Capsule = 1,
        Segment = 2,
        Polygon = 3,
        ChainSegment = 4
    };
} // namespace jade::b2d
