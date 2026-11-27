#pragma once

#include "jade/b2d/AABB.hpp"
#include "jade/b2d/Transform.hpp"
#include "jade/b2d/Vec2.hpp"

#include <cfloat>
#include <cstdint>
#include <span>

namespace jade::b2d
{
    // 0xRRGGBB
    using HexColor = std::uint32_t;

    struct ColorRgb
    {
        float r{ 0.0f };
        float g{ 0.0f };
        float b{ 0.0f };
    };

    [[nodiscard]] constexpr ColorRgb ToRgb(HexColor color) noexcept
    {
        return { static_cast<float>((color >> 16) & 0xFFu) / 255.0f, static_cast<float>((color >> 8) & 0xFFu) / 255.0f,
                 static_cast<float>(color & 0xFFu) / 255.0f };
    }

    // Number of constraint graph color slots, the last one is the overflow color
    inline constexpr int GraphColorCount{ 24 };

    // Index outside [0, GraphColorCount) returns the overflow color
    [[nodiscard]] HexColor GetGraphColor(int index) noexcept;

    // Override the shapes you need, the rest draw nothing
    // Callbacks run on the thread that calls WorldRef::Draw and must not throw or touch the world
    class DebugDraw
    {
    public:
        virtual ~DebugDraw() = default;

        virtual void DrawPolygon(const Transform& transform, std::span<const Vec2> vertices, HexColor color);
        virtual void DrawSolidPolygon(const Transform& transform, std::span<const Vec2> vertices, float radius,
                                      HexColor color);
        virtual void DrawCircle(Vec2 center, float radius, HexColor color);
        virtual void DrawSolidCircle(const Transform& transform, Vec2 center, float radius, HexColor color);
        virtual void DrawSolidCapsule(Vec2 point1, Vec2 point2, float radius, HexColor color);
        virtual void DrawLine(Vec2 point1, Vec2 point2, HexColor color);
        virtual void DrawTransform(const Transform& transform);
        virtual void DrawPoint(Vec2 point, float size, HexColor color);
        // Text is only valid during the call
        virtual void DrawString(Vec2 point, const char* pText, HexColor color);
        virtual void DrawBounds(const AABB& bounds, HexColor color);
    };

    struct DebugDrawOptions
    {
        // Only things overlapping this box are drawn, must be valid or nothing is drawn
        AABB drawingBounds{ Vec2{ -FLT_MAX, -FLT_MAX }, Vec2{ FLT_MAX, FLT_MAX } };
        // Scale for contact force drawing
        float forceScale{ 1.0f };
        // Global scale for joint drawing
        float jointScale{ 1.0f };
        bool drawShapes{ true };
        bool drawJoints{ false };
        bool drawJointExtras{ false };
        bool drawBounds{ false };
        bool drawMass{ false };
        bool drawBodyNames{ false };
        bool drawContacts{ false };
        // Draw anchor A of contact points instead of anchor B
        bool drawAnchorA{ false };
        bool drawContactNormals{ false };
        bool drawContactForces{ false };
        bool drawFrictionForces{ false };
        bool drawContactFeatures{ false };
        bool drawGraphColors{ false };
        bool drawChainNormals{ false };
        // Draw islands as bounding boxes
        bool drawIslands{ false };

        [[nodiscard]] bool operator==(const DebugDrawOptions&) const noexcept = default;
    };
} // namespace jade::b2d
