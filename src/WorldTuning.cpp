#include "jade/b2d/World.hpp"

#include "ConvertWorld.hpp"

#include <algorithm>

namespace jade::b2d
{
    namespace detail
    {
        static_assert(sizeof(ContactTuning) == 3 * sizeof(float));
        static_assert(sizeof(Profile) == sizeof(b2Profile));
        static_assert(offsetof(Profile, step) == offsetof(b2Profile, step));
        static_assert(offsetof(Profile, solve) == offsetof(b2Profile, solve));
        static_assert(offsetof(Profile, relaxImpulses) == offsetof(b2Profile, relaxImpulses));
        static_assert(offsetof(Profile, refit) == offsetof(b2Profile, refit));
        static_assert(offsetof(Profile, sensors) == offsetof(b2Profile, sensors));
    } // namespace detail

    void WorldRef::SetWorkerCount(int count) const noexcept
    {
        b2World_SetWorkerCount(detail::ToC(m_Id), std::clamp(count, 1, B2_MAX_WORKERS));
    }

    ContactTuning WorldRef::GetContactTuning() const noexcept
    {
        ContactTuning tuning;
        b2World_GetContactTuning(detail::ToC(m_Id), &tuning.hertz, &tuning.dampingRatio, &tuning.pushSpeed);
        return tuning;
    }

    void WorldRef::SetContactTuning(const ContactTuning& tuning) const noexcept
    {
        if (!detail::IsValidFloat(tuning.hertz) || !detail::IsValidFloat(tuning.dampingRatio) ||
            !detail::IsValidFloat(tuning.pushSpeed))
        {
            return;
        }

        b2World_SetContactTuning(detail::ToC(m_Id), tuning.hertz, tuning.dampingRatio, tuning.pushSpeed);
    }

    float WorldRef::GetContactRecycleDistance() const noexcept
    {
        return b2World_GetContactRecycleDistance(detail::ToC(m_Id));
    }

    void WorldRef::SetContactRecycleDistance(float distance) const noexcept
    {
        if (!detail::IsValidFloat(distance))
        {
            return;
        }

        b2World_SetContactRecycleDistance(detail::ToC(m_Id), distance);
    }

    int WorldRef::GetRestitutionIterations() const noexcept
    {
        return b2World_GetRestitutionIterations(detail::ToC(m_Id));
    }

    void WorldRef::SetRestitutionIterations(int iterations) const noexcept
    {
        if (iterations < 0)
        {
            return;
        }

        b2World_SetRestitutionIterations(detail::ToC(m_Id), iterations);
    }

    bool WorldRef::IsRestitutionPropagationEnabled() const noexcept
    {
        return b2World_IsRestitutionPropagationEnabled(detail::ToC(m_Id));
    }

    void WorldRef::EnableRestitutionPropagation(bool enable) const noexcept
    {
        b2World_EnableRestitutionPropagation(detail::ToC(m_Id), enable);
    }

    bool WorldRef::IsWarmStartingEnabled() const noexcept
    {
        return b2World_IsWarmStartingEnabled(detail::ToC(m_Id));
    }

    void WorldRef::EnableWarmStarting(bool enable) const noexcept
    {
        b2World_EnableWarmStarting(detail::ToC(m_Id), enable);
    }

    void WorldRef::EnableSse2Fallback(bool enable) const noexcept
    {
        b2World_EnableSSE2Fallback(detail::ToC(m_Id), enable);
    }

    void WorldRef::SetFrictionCallback(MixingCallback* pCallback) const noexcept
    {
        b2World_SetFrictionCallback(detail::ToC(m_Id), pCallback);
    }

    void WorldRef::SetRestitutionCallback(MixingCallback* pCallback) const noexcept
    {
        b2World_SetRestitutionCallback(detail::ToC(m_Id), pCallback);
    }

    AABB WorldRef::GetBounds() const noexcept
    {
        return detail::FromC(b2World_GetBounds(detail::ToC(m_Id)));
    }

    Profile WorldRef::GetProfile() const noexcept
    {
        return detail::Cast<Profile>(b2World_GetProfile(detail::ToC(m_Id)));
    }

    Capacity WorldRef::GetMaxCapacity() const noexcept
    {
        return detail::FromC(b2World_GetMaxCapacity(detail::ToC(m_Id)));
    }

    void WorldRef::RebuildStaticTree() const noexcept
    {
        b2World_RebuildStaticTree(detail::ToC(m_Id));
    }

    void WorldRef::DumpMemoryStats() const noexcept
    {
        b2World_DumpMemoryStats(detail::ToC(m_Id));
    }
} // namespace jade::b2d
