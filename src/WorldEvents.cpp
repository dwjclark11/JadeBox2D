#include "jade/b2d/World.hpp"

#include "ConvertWorld.hpp"

namespace jade::b2d
{
    BodyEvents WorldRef::GetBodyEvents() const noexcept
    {
        const b2BodyEvents events = b2World_GetBodyEvents(detail::ToC(m_Id));
        return { detail::MakeSpan<BodyMoveEvent>(events.moveEvents, events.moveCount) };
    }

    SensorEvents WorldRef::GetSensorEvents() const noexcept
    {
        const b2SensorEvents events = b2World_GetSensorEvents(detail::ToC(m_Id));
        return { detail::MakeSpan<SensorBeginTouchEvent>(events.beginEvents, events.beginCount),
                 detail::MakeSpan<SensorEndTouchEvent>(events.endEvents, events.endCount) };
    }

    ContactEvents WorldRef::GetContactEvents() const noexcept
    {
        const b2ContactEvents events = b2World_GetContactEvents(detail::ToC(m_Id));
        return { detail::MakeSpan<ContactBeginTouchEvent>(events.beginEvents, events.beginCount),
                 detail::MakeSpan<ContactEndTouchEvent>(events.endEvents, events.endCount),
                 detail::MakeSpan<ContactHitEvent>(events.hitEvents, events.hitCount) };
    }

} // namespace jade::b2d
