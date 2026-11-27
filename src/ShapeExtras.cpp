#include "jade/b2d/Shape.hpp"

#include "Convert.hpp"
#include "ConvertChain.hpp"
#include "ConvertWorld.hpp"

#include <vector>

namespace jade::b2d
{
    namespace detail
    {
        static_assert(sizeof(CastOutput) == sizeof(b2CastOutput));
        static_assert(offsetof(CastOutput, normal) == offsetof(b2CastOutput, normal));
        static_assert(offsetof(CastOutput, point) == offsetof(b2CastOutput, point));
        static_assert(offsetof(CastOutput, fraction) == offsetof(b2CastOutput, fraction));
        static_assert(offsetof(CastOutput, iterations) == offsetof(b2CastOutput, iterations));
        static_assert(offsetof(CastOutput, hit) == offsetof(b2CastOutput, hit));
    } // namespace detail

    CastOutput ShapeRef::CastRay(Vec2 origin, Vec2 translation) const noexcept
    {
        if (!detail::IsValidVec2(origin) || !detail::IsValidVec2(translation))
        {
            return {};
        }

        return detail::Cast<CastOutput>(
            b2Shape_CastRay(detail::ToC(m_Id), detail::ToC(origin), detail::ToC(translation)));
    }

    Vec2 ShapeRef::GetClosestPoint(Vec2 worldTarget) const noexcept
    {
        if (!detail::IsValidVec2(worldTarget))
        {
            return {};
        }

        return detail::FromC(b2Shape_GetClosestPoint(detail::ToC(m_Id), detail::ToC(worldTarget)));
    }

    AABB ShapeRef::GetBounds() const noexcept
    {
        return detail::FromC(b2Shape_GetBounds(detail::ToC(m_Id)));
    }

    MassData ShapeRef::ComputeMassData() const noexcept
    {
        return detail::FromC(b2Shape_ComputeMassData(detail::ToC(m_Id)));
    }

    std::vector<ContactData> ShapeRef::GetContacts() const
    {
        const int capacity = b2Shape_GetContactCapacity(detail::ToC(m_Id));
        if (capacity <= 0)
        {
            return {};
        }

        std::vector<b2ContactData> data(static_cast<std::size_t>(capacity));
        const int count = b2Shape_GetContactData(detail::ToC(m_Id), data.data(), capacity);

        std::vector<ContactData> result;
        result.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i)
        {
            result.push_back(detail::Cast<ContactData>(data[static_cast<std::size_t>(i)]));
        }

        return result;
    }

    SurfaceMaterial ShapeRef::GetSurfaceMaterial() const noexcept
    {
        return detail::FromC(b2Shape_GetSurfaceMaterial(detail::ToC(m_Id)));
    }

    bool ShapeRef::SetSurfaceMaterial(const SurfaceMaterial& material) const noexcept
    {
        if (!detail::IsValid(material))
        {
            return false;
        }

        const b2SurfaceMaterial cMaterial = detail::ToC(material);
        b2Shape_SetSurfaceMaterial(detail::ToC(m_Id), &cMaterial);
        return true;
    }

    std::uint64_t ShapeRef::GetUserMaterial() const noexcept
    {
        return b2Shape_GetUserMaterial(detail::ToC(m_Id));
    }

    void ShapeRef::SetUserMaterial(std::uint64_t material) const noexcept
    {
        b2Shape_SetUserMaterial(detail::ToC(m_Id), material);
    }

    void ShapeRef::ApplyWind(Vec2 wind, float drag, float lift, bool wake) const noexcept
    {
        if (!detail::IsValidVec2(wind) || !detail::IsValidFloat(drag) || !detail::IsValidFloat(lift))
        {
            return;
        }

        b2Shape_ApplyWind(detail::ToC(m_Id), detail::ToC(wind), drag, lift, wake);
    }

    bool ShapeRef::SetGeometry(const Circle& circle) const noexcept
    {
        if (!detail::IsValid(circle))
        {
            return false;
        }

        const b2Circle cGeometry = detail::ToC(circle);
        b2Shape_SetCircle(detail::ToC(m_Id), &cGeometry);
        return true;
    }

    bool ShapeRef::SetGeometry(const Capsule& capsule) const noexcept
    {
        if (!detail::IsValid(capsule))
        {
            return false;
        }

        const b2Capsule cGeometry = detail::ToC(capsule);
        b2Shape_SetCapsule(detail::ToC(m_Id), &cGeometry);
        return true;
    }

    bool ShapeRef::SetGeometry(const Segment& segment) const noexcept
    {
        if (!detail::IsValid(segment))
        {
            return false;
        }

        const b2Segment cGeometry = detail::ToC(segment);
        b2Shape_SetSegment(detail::ToC(m_Id), &cGeometry);
        return true;
    }

    bool ShapeRef::SetGeometry(const Polygon& polygon) const noexcept
    {
        if (!detail::IsValid(polygon))
        {
            return false;
        }

        const b2Polygon cGeometry = detail::ToC(polygon);
        b2Shape_SetPolygon(detail::ToC(m_Id), &cGeometry);
        return true;
    }

    bool ShapeRef::SetGeometry(const ChainSegment& chainSegment) const noexcept
    {
        if (!detail::IsValid(chainSegment))
        {
            return false;
        }

        const b2ChainSegment cGeometry = detail::ToC(chainSegment);
        b2Shape_SetChainSegment(detail::ToC(m_Id), &cGeometry);
        return true;
    }
} // namespace jade::b2d
