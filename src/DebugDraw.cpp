#include "jade/b2d/DebugDraw.hpp"

#include "jade/b2d/World.hpp"

#include "ConvertWorld.hpp"

#include <algorithm>

namespace jade::b2d
{
    static_assert(GraphColorCount == B2_GRAPH_COLOR_COUNT);

    HexColor GetGraphColor(int index) noexcept
    {
        return static_cast<HexColor>(b2GetGraphColor(std::clamp(index, 0, GraphColorCount - 1)));
    }

    void DebugDraw::DrawPolygon(const Transform&, std::span<const Vec2>, HexColor)
    {
    }

    void DebugDraw::DrawSolidPolygon(const Transform&, std::span<const Vec2>, float, HexColor)
    {
    }

    void DebugDraw::DrawCircle(Vec2, float, HexColor)
    {
    }

    void DebugDraw::DrawSolidCircle(const Transform&, Vec2, float, HexColor)
    {
    }

    void DebugDraw::DrawSolidCapsule(Vec2, Vec2, float, HexColor)
    {
    }

    void DebugDraw::DrawLine(Vec2, Vec2, HexColor)
    {
    }

    void DebugDraw::DrawTransform(const Transform&)
    {
    }

    void DebugDraw::DrawPoint(Vec2, float, HexColor)
    {
    }

    void DebugDraw::DrawString(Vec2, const char*, HexColor)
    {
    }

    void DebugDraw::DrawBounds(const AABB&, HexColor)
    {
    }

    namespace
    {
        DebugDraw& Target(void* pContext) noexcept
        {
            return *static_cast<DebugDraw*>(pContext);
        }

        std::span<const Vec2> Vertices(const b2Vec2* pVertices, int count) noexcept
        {
            return detail::MakeSpan<Vec2>(pVertices, count);
        }

        void DrawPolygonTrampoline(b2WorldTransform transform, const b2Vec2* pVertices, int count, b2HexColor color,
                                   void* pContext) noexcept
        {
            Target(pContext).DrawPolygon(detail::FromC(transform), Vertices(pVertices, count),
                                         static_cast<HexColor>(color));
        }

        void DrawSolidPolygonTrampoline(b2WorldTransform transform, const b2Vec2* pVertices, int count, float radius,
                                        b2HexColor color, void* pContext) noexcept
        {
            Target(pContext).DrawSolidPolygon(detail::FromC(transform), Vertices(pVertices, count), radius,
                                              static_cast<HexColor>(color));
        }

        void DrawCircleTrampoline(b2Pos center, float radius, b2HexColor color, void* pContext) noexcept
        {
            Target(pContext).DrawCircle(detail::FromC(center), radius, static_cast<HexColor>(color));
        }

        void DrawSolidCircleTrampoline(b2WorldTransform transform, b2Vec2 center, float radius, b2HexColor color,
                                       void* pContext) noexcept
        {
            Target(pContext).DrawSolidCircle(detail::FromC(transform), detail::FromC(center), radius,
                                             static_cast<HexColor>(color));
        }

        void DrawSolidCapsuleTrampoline(b2Pos p1, b2Pos p2, float radius, b2HexColor color, void* pContext) noexcept
        {
            Target(pContext).DrawSolidCapsule(detail::FromC(p1), detail::FromC(p2), radius,
                                              static_cast<HexColor>(color));
        }

        void DrawLineTrampoline(b2Pos p1, b2Pos p2, b2HexColor color, void* pContext) noexcept
        {
            Target(pContext).DrawLine(detail::FromC(p1), detail::FromC(p2), static_cast<HexColor>(color));
        }

        void DrawTransformTrampoline(b2WorldTransform transform, void* pContext) noexcept
        {
            Target(pContext).DrawTransform(detail::FromC(transform));
        }

        void DrawPointTrampoline(b2Pos p, float size, b2HexColor color, void* pContext) noexcept
        {
            Target(pContext).DrawPoint(detail::FromC(p), size, static_cast<HexColor>(color));
        }

        void DrawStringTrampoline(b2Pos p, const char* pText, b2HexColor color, void* pContext) noexcept
        {
            Target(pContext).DrawString(detail::FromC(p), pText, static_cast<HexColor>(color));
        }

        void DrawBoundsTrampoline(b2AABB aabb, b2HexColor color, void* pContext) noexcept
        {
            Target(pContext).DrawBounds(detail::FromC(aabb), static_cast<HexColor>(color));
        }
    } // namespace

    void WorldRef::Draw(DebugDraw& draw, const DebugDrawOptions& options) const noexcept
    {
        if (!detail::IsValid(options.drawingBounds))
        {
            return;
        }

        b2DebugDraw cDraw = b2DefaultDebugDraw();
        cDraw.DrawPolygonFcn = &DrawPolygonTrampoline;
        cDraw.DrawSolidPolygonFcn = &DrawSolidPolygonTrampoline;
        cDraw.DrawCircleFcn = &DrawCircleTrampoline;
        cDraw.DrawSolidCircleFcn = &DrawSolidCircleTrampoline;
        cDraw.DrawSolidCapsuleFcn = &DrawSolidCapsuleTrampoline;
        cDraw.DrawLineFcn = &DrawLineTrampoline;
        cDraw.DrawTransformFcn = &DrawTransformTrampoline;
        cDraw.DrawPointFcn = &DrawPointTrampoline;
        cDraw.DrawStringFcn = &DrawStringTrampoline;
        cDraw.DrawBoundsFcn = &DrawBoundsTrampoline;
        cDraw.drawingBounds = detail::ToC(options.drawingBounds);
        cDraw.forceScale = options.forceScale;
        cDraw.jointScale = options.jointScale;
        cDraw.drawShapes = options.drawShapes;
        cDraw.drawJoints = options.drawJoints;
        cDraw.drawJointExtras = options.drawJointExtras;
        cDraw.drawBounds = options.drawBounds;
        cDraw.drawMass = options.drawMass;
        cDraw.drawBodyNames = options.drawBodyNames;
        cDraw.drawContacts = options.drawContacts;
        cDraw.drawAnchorA = options.drawAnchorA;
        cDraw.drawContactNormals = options.drawContactNormals;
        cDraw.drawContactForces = options.drawContactForces;
        cDraw.drawFrictionForces = options.drawFrictionForces;
        cDraw.drawContactFeatures = options.drawContactFeatures;
        cDraw.drawGraphColors = options.drawGraphColors;
        cDraw.drawChainNormals = options.drawChainNormals;
        cDraw.drawIslands = options.drawIslands;
        cDraw.context = &draw;

        b2World_Draw(detail::ToC(m_Id), &cDraw);
    }
} // namespace jade::b2d
