#include "jade/b2d/World.hpp"

#include "ConvertWorld.hpp"

namespace jade::b2d
{
    namespace
    {
        // A throwing callback terminates here, exceptions must not cross the C frames
        bool OverlapTrampoline(b2ShapeId shapeId, void* pContext) noexcept
        {
            return (*static_cast<OverlapCallback*>(pContext))(detail::FromC(shapeId));
        }

        float CastTrampoline(b2ShapeId shapeId, b2Pos point, b2Vec2 normal, float fraction, void* pContext) noexcept
        {
            const CastHit hit{ detail::FromC(shapeId), detail::FromC(point), detail::FromC(normal), fraction };
            return (*static_cast<CastCallback*>(pContext))(hit);
        }

        bool IsValidRay(Vec2 origin, Vec2 translation) noexcept
        {
            return detail::IsValidVec2(origin) && detail::IsValidVec2(translation);
        }
    } // namespace

    TreeStats WorldRef::OverlapAABB(const AABB& aabb, const QueryFilter& filter,
                                    OverlapCallback callback) const noexcept
    {
        if (!detail::IsValid(aabb))
        {
            return {};
        }

        return detail::FromC(b2World_OverlapAABB(detail::ToC(m_Id), b2Pos_zero, detail::ToC(aabb), detail::ToC(filter),
                                                 &OverlapTrampoline, &callback));
    }

    TreeStats WorldRef::OverlapShape(const ShapeProxy& proxy, const QueryFilter& filter,
                                     OverlapCallback callback) const noexcept
    {
        const b2ShapeProxy cProxy = detail::ToC(proxy);
        return detail::FromC(b2World_OverlapShape(detail::ToC(m_Id), b2Pos_zero, &cProxy, detail::ToC(filter),
                                                  &OverlapTrampoline, &callback));
    }

    TreeStats WorldRef::CastRay(Vec2 origin, Vec2 translation, const QueryFilter& filter,
                                CastCallback callback) const noexcept
    {
        if (!IsValidRay(origin, translation))
        {
            return {};
        }

        return detail::FromC(b2World_CastRay(detail::ToC(m_Id), detail::ToC(origin), detail::ToC(translation),
                                             detail::ToC(filter), &CastTrampoline, &callback));
    }

    RayResult WorldRef::CastRayClosest(Vec2 origin, Vec2 translation, const QueryFilter& filter) const noexcept
    {
        if (!IsValidRay(origin, translation))
        {
            return {};
        }

        return detail::FromC(b2World_CastRayClosest(detail::ToC(m_Id), detail::ToC(origin), detail::ToC(translation),
                                                    detail::ToC(filter)));
    }

    TreeStats WorldRef::CastShape(const ShapeProxy& proxy, Vec2 translation, const QueryFilter& filter,
                                  CastCallback callback) const noexcept
    {
        if (!detail::IsValidVec2(translation))
        {
            return {};
        }

        const b2ShapeProxy cProxy = detail::ToC(proxy);
        return detail::FromC(b2World_CastShape(detail::ToC(m_Id), b2Pos_zero, &cProxy, detail::ToC(translation),
                                               detail::ToC(filter), &CastTrampoline, &callback));
    }
} // namespace jade::b2d
