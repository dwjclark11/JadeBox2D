#include "jade/b2d/Rot.hpp"

#include "Convert.hpp"

namespace jade::b2d
{
    Rot Rot::FromAngle(float radians) noexcept
    {
        return detail::FromC(b2MakeRot(radians));
    }

    float Rot::GetAngle() const noexcept
    {
        return b2Rot_GetAngle(detail::ToC(*this));
    }

} // namespace jade::b2d
