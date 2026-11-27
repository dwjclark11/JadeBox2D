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

    enum class JointType : int
    {
        Distance = 0,
        Filter = 1,
        Motor = 2,
        Mover = 3,
        Pogo = 4,
        Prismatic = 5,
        Revolute = 6,
        Weld = 7,
        Wheel = 8
    };
} // namespace jade::b2d
