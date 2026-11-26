#include "jade/b2d/BodyDef.hpp"
#include "jade/b2d/ShapeDef.hpp"
#include "jade/b2d/WorldDef.hpp"

#include "Convert.hpp"

namespace jade::b2d
{
    WorldDef WorldDef::Default()
    {
        return detail::FromC(b2DefaultWorldDef());
    }

    BodyDef BodyDef::Default()
    {
        return detail::FromC(b2DefaultBodyDef());
    }

    ShapeDef ShapeDef::Default()
    {
        return detail::FromC(b2DefaultShapeDef());
    }
} // namespace jade::b2d
