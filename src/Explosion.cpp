#include "jade/b2d/Explosion.hpp"
#include "jade/b2d/World.hpp"

#include "ConvertMover.hpp"

namespace jade::b2d
{
    ExplosionDef ExplosionDef::Default()
    {
        return detail::FromC(b2DefaultExplosionDef());
    }

    void WorldRef::Explode(const ExplosionDef& def) const noexcept
    {
        if (!detail::IsValid(def))
        {
            return;
        }

        const b2ExplosionDef cDef = detail::ToC(def);
        b2World_Explode(detail::ToC(m_Id), &cDef);
    }
} // namespace jade::b2d
