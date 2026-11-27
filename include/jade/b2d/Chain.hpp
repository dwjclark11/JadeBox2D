#pragma once

#include "jade/b2d/Error.hpp"
#include "jade/b2d/Filter.hpp"
#include "jade/b2d/Ids.hpp"
#include "jade/b2d/Shape.hpp"
#include "jade/b2d/ShapeDef.hpp"
#include "jade/b2d/Vec2.hpp"

#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace jade::b2d
{
    // A chain of line segments that avoids ghost collisions, for static terrain
    // Segments are one sided and collide on the right of the point direction, so list terrain right to left
    // and a solid loop counter clockwise, chains must not self intersect and this is not validated
    struct ChainDef
    {
        // Opaque user pointer stored on every segment shape
        void* userData{ nullptr };
        // Chain points, copied on creation, at least 2 for an open chain and 3 for a loop
        std::span<const Vec2> points{};
        // Ghost point before the first point, required for an open chain, ignored for a loop
        Vec2 ghost1{ std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity() };
        // Ghost point after the last point, required for an open chain, ignored for a loop
        Vec2 ghost2{ std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity() };
        // Copied on creation, empty gives the default material, one entry covers all segments
        // Otherwise one entry per segment
        std::span<const SurfaceMaterial> materials{};
        // Collision category, mask and group
        Filter filter{};
        // Connect the last point back to the first
        bool isLoop{ false };
        // Sensors detect the segments, both shapes of a pair need sensor events on
        bool enableSensorEvents{ false };
    };

    class ChainRef
    {
    public:
        constexpr ChainRef() noexcept = default;

        constexpr explicit ChainRef(ChainId id) noexcept : m_Id{ id }
        {
        }

        [[nodiscard]] constexpr ChainId GetId() const noexcept
        {
            return m_Id;
        }

        [[nodiscard]] bool IsValid() const noexcept;
        [[nodiscard]] WorldId GetWorldId() const noexcept;

        [[nodiscard]] int GetSegmentCount() const noexcept;
        [[nodiscard]] std::vector<ShapeRef> GetSegments() const;

        void SetAllSurfaceMaterials(const SurfaceMaterial& material) const noexcept;
        // False if the index is out of range or the material is invalid
        bool SetSurfaceMaterial(int segmentIndex, const SurfaceMaterial& material) const noexcept;
        // Empty if the index is out of range
        [[nodiscard]] std::optional<SurfaceMaterial> GetSurfaceMaterial(int segmentIndex) const noexcept;

        // Destroys all segment shapes
        void Destroy() const noexcept;

        [[nodiscard]] constexpr bool operator==(const ChainRef&) const noexcept = default;

    protected:
        ChainId m_Id{};
    };

    // Move-only owner, destroys the chain on scope exit, destroying the body already destroys its chains
    class Chain : public ChainRef
    {
    public:
        Chain() noexcept = default;
        Chain(const Chain&) = delete;
        Chain& operator=(const Chain&) = delete;
        Chain(Chain&& other) noexcept;
        Chain& operator=(Chain&& other) noexcept;
        ~Chain();

        [[nodiscard]] static Chain Adopt(ChainRef ref) noexcept;

        [[nodiscard]] ChainRef Release() noexcept;
        void Destroy() noexcept;
    };
} // namespace jade::b2d
