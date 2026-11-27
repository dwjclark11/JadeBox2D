#include "jade/b2d/Mover.hpp"
#include "jade/b2d/World.hpp"

#include "ConvertMover.hpp"
#include "ConvertWorld.hpp"

#include <array>
#include <climits>
#include <vector>

namespace jade::b2d
{
    namespace
    {
        // A throwing callback terminates here, exceptions must not cross the C frames
        bool PlaneTrampoline(b2ShapeId shapeId, const b2PlaneResult* pPlane, void* pContext) noexcept
        {
            return (*static_cast<PlaneCallback*>(pContext))(detail::FromC(shapeId), detail::FromC(*pPlane));
        }

        // Box2D writes push back into the planes, so work on a copy with the C layout
        constexpr std::size_t StackPlaneCount{ 32 };

        struct PlaneBuffer
        {
            explicit PlaneBuffer(std::span<const CollisionPlane> planes)
            {
                if (planes.size() > StackPlaneCount)
                {
                    m_Heap.resize(planes.size());
                    m_pData = m_Heap.data();
                }

                for (std::size_t i = 0; i < planes.size(); ++i)
                {
                    m_pData[i] = detail::ToC(planes[i]);
                }
            }

            PlaneBuffer(const PlaneBuffer&) = delete;
            PlaneBuffer& operator=(const PlaneBuffer&) = delete;

            std::array<b2CollisionPlane, StackPlaneCount> m_Stack{};
            std::vector<b2CollisionPlane> m_Heap{};
            b2CollisionPlane* m_pData{ m_Stack.data() };
        };
    } // namespace

    PlaneSolverResult SolvePlanes(Vec2 targetDelta, std::span<CollisionPlane> planes) noexcept
    {
        if (!detail::IsValidVec2(targetDelta) || planes.size() > static_cast<std::size_t>(INT_MAX))
        {
            return { targetDelta, 0 };
        }

        PlaneBuffer buffer{ planes };
        const b2PlaneSolverResult result =
            b2SolvePlanes(detail::ToC(targetDelta), buffer.m_pData, static_cast<int>(planes.size()));

        for (std::size_t i = 0; i < planes.size(); ++i)
        {
            planes[i].push = buffer.m_pData[i].push;
        }

        return { detail::FromC(result.delta), result.iterationCount };
    }

    Vec2 ClipVector(Vec2 vector, std::span<const CollisionPlane> planes) noexcept
    {
        if (!detail::IsValidVec2(vector) || planes.size() > static_cast<std::size_t>(INT_MAX))
        {
            return vector;
        }

        PlaneBuffer buffer{ planes };
        return detail::FromC(b2ClipVector(detail::ToC(vector), buffer.m_pData, static_cast<int>(planes.size())));
    }

    float WorldRef::CastMover(const Capsule& mover, Vec2 translation, const QueryFilter& filter) const noexcept
    {
        if (!detail::IsValidMover(mover) || !detail::IsValidVec2(translation))
        {
            return 1.0f;
        }

        const b2Capsule cMover = detail::ToC(mover);
        return b2World_CastMover(detail::ToC(m_Id), b2Pos_zero, &cMover, detail::ToC(translation), detail::ToC(filter));
    }

    void WorldRef::CollideMover(const Capsule& mover, const QueryFilter& filter, PlaneCallback callback) const noexcept
    {
        if (!detail::IsValidMover(mover))
        {
            return;
        }

        const b2Capsule cMover = detail::ToC(mover);
        b2World_CollideMover(detail::ToC(m_Id), b2Pos_zero, &cMover, detail::ToC(filter), &PlaneTrampoline, &callback);
    }
} // namespace jade::b2d
