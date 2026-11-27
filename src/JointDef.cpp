#include "jade/b2d/JointDef.hpp"

#include "ConvertJoint.hpp"

namespace jade::b2d
{
    DistanceJointDef DistanceJointDef::Default()
    {
        return detail::FromC(b2DefaultDistanceJointDef());
    }

    FilterJointDef FilterJointDef::Default()
    {
        return detail::FromC(b2DefaultFilterJointDef());
    }

    MotorJointDef MotorJointDef::Default()
    {
        return detail::FromC(b2DefaultMotorJointDef());
    }

    MoverJointDef MoverJointDef::Default()
    {
        return detail::FromC(b2DefaultMoverJointDef());
    }

    PogoJointDef PogoJointDef::Default()
    {
        return detail::FromC(b2DefaultPogoJointDef());
    }

    PrismaticJointDef PrismaticJointDef::Default()
    {
        return detail::FromC(b2DefaultPrismaticJointDef());
    }

    RevoluteJointDef RevoluteJointDef::Default()
    {
        return detail::FromC(b2DefaultRevoluteJointDef());
    }

    WeldJointDef WeldJointDef::Default()
    {
        return detail::FromC(b2DefaultWeldJointDef());
    }

    WheelJointDef WheelJointDef::Default()
    {
        return detail::FromC(b2DefaultWheelJointDef());
    }
} // namespace jade::b2d
