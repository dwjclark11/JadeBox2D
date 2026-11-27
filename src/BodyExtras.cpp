#include "jade/b2d/Body.hpp"

#include "ConvertWorld.hpp"

#include <vector>

namespace jade::b2d
{
    std::vector<ContactData> BodyRef::GetContacts() const
    {
        const int capacity = b2Body_GetContactCapacity(detail::ToC(m_Id));
        if (capacity <= 0)
        {
            return {};
        }

        std::vector<b2ContactData> data(static_cast<std::size_t>(capacity));
        const int count = b2Body_GetContactData(detail::ToC(m_Id), data.data(), capacity);

        std::vector<ContactData> result;
        result.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i)
        {
            result.push_back(detail::Cast<ContactData>(data[static_cast<std::size_t>(i)]));
        }

        return result;
    }

    void BodyRef::EnableContactEvents(bool enable) const noexcept
    {
        b2Body_EnableContactEvents(detail::ToC(m_Id), enable);
    }

    void BodyRef::EnableHitEvents(bool enable) const noexcept
    {
        b2Body_EnableHitEvents(detail::ToC(m_Id), enable);
    }

    bool BodyRef::IsContactRecyclingEnabled() const noexcept
    {
        return b2Body_IsContactRecyclingEnabled(detail::ToC(m_Id));
    }

    void BodyRef::EnableContactRecycling(bool enable) const noexcept
    {
        b2Body_EnableContactRecycling(detail::ToC(m_Id), enable);
    }

    float BodyRef::GetMinExtent() const noexcept
    {
        return b2Body_GetMinExtent(detail::ToC(m_Id));
    }

    float BodyRef::GetMaxExtent() const noexcept
    {
        return b2Body_GetMaxExtent(detail::ToC(m_Id));
    }

    float BodyRef::GetMaxExtentFromOrigin() const noexcept
    {
        return b2Body_GetMaxExtentFromOrigin(detail::ToC(m_Id));
    }

    float BodyRef::GetSafetyFactor() const noexcept
    {
        return b2Body_GetSafetyFactor(detail::ToC(m_Id));
    }

    void BodyRef::SetSafetyFactor(float safetyFactor) const noexcept
    {
        if (!detail::IsValidFloat(safetyFactor) || safetyFactor < 0.0f)
        {
            return;
        }

        b2Body_SetSafetyFactor(detail::ToC(m_Id), safetyFactor);
    }

    void BodyRef::SetTargetTransform(const Transform& target, float timeStep, bool wake) const noexcept
    {
        if (!b2IsValidWorldTransform(detail::ToC(target)) || !detail::IsValidFloat(timeStep))
        {
            return;
        }

        b2Body_SetTargetTransform(detail::ToC(m_Id), detail::ToC(target), timeStep, wake);
    }

    void BodyRef::WakeTouching() const noexcept
    {
        b2Body_WakeTouching(detail::ToC(m_Id));
    }
} // namespace jade::b2d
