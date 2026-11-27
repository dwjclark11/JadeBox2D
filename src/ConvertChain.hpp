#pragma once

#include "Convert.hpp"

#include "jade/b2d/Chain.hpp"
#include "jade/b2d/Geometry.hpp"

#include <cstddef>
#include <limits>
#include <vector>

namespace jade::b2d::detail
{
    static_assert(sizeof(ChainId) == sizeof(b2ChainId));

    [[nodiscard]] inline b2ChainId ToC(ChainId id) noexcept
    {
        return Cast<b2ChainId>(id);
    }

    [[nodiscard]] inline ChainId FromC(b2ChainId id) noexcept
    {
        return Cast<ChainId>(id);
    }

    // The parent chain index is internal to Box2D and left unset
    [[nodiscard]] inline b2ChainSegment ToC(const ChainSegment& s) noexcept
    {
        b2ChainSegment out{};
        out.ghost1 = ToC(s.ghost1);
        out.segment = ToC(s.segment);
        out.ghost2 = ToC(s.ghost2);
        return out;
    }

    [[nodiscard]] inline ChainSegment FromC(const b2ChainSegment& s) noexcept
    {
        return { FromC(s.ghost1), FromC(s.segment), FromC(s.ghost2) };
    }

    [[nodiscard]] inline bool IsValid(const ChainSegment& s) noexcept
    {
        return IsValidVec2(s.ghost1) && IsValidVec2(s.segment.point1) && IsValidVec2(s.segment.point2) &&
               IsValidVec2(s.ghost2) && IsLongEnough(s.segment.point1, s.segment.point2);
    }

    [[nodiscard]] inline int SegmentCount(const ChainDef& def) noexcept
    {
        const int count = static_cast<int>(def.points.size());
        return def.isLoop ? count : count - 1;
    }

    // Points that are bad or too close together, Box2D asserts on both
    [[nodiscard]] inline bool IsValidChainGeometry(const ChainDef& def) noexcept
    {
        const std::size_t count = def.points.size();
        if (count > static_cast<std::size_t>(std::numeric_limits<int>::max()) || count < (def.isLoop ? 3u : 2u))
        {
            return false;
        }

        for (const Vec2 p : def.points)
        {
            if (!IsValidVec2(p))
            {
                return false;
            }
        }

        for (std::size_t i = 0; i + 1 < count; ++i)
        {
            if (!IsLongEnough(def.points[i], def.points[i + 1]))
            {
                return false;
            }
        }

        if (def.isLoop)
        {
            return IsLongEnough(def.points[count - 1], def.points[0]);
        }

        return IsValidVec2(def.ghost1) && IsValidVec2(def.ghost2) && IsLongEnough(def.ghost1, def.points[0]) &&
               IsLongEnough(def.points[count - 1], def.ghost2);
    }

    // Empty materials means the default, otherwise one for the chain or one per segment
    [[nodiscard]] inline bool IsValidChainMaterials(const ChainDef& def) noexcept
    {
        const std::size_t count = def.materials.size();
        if (count != 0 && count != 1 && count != static_cast<std::size_t>(SegmentCount(def)))
        {
            return false;
        }

        for (const SurfaceMaterial& material : def.materials)
        {
            if (!IsValid(material))
            {
                return false;
            }
        }

        return true;
    }

    // Owns the cloned points and materials the C definition points at, keep it alive during the call
    struct ChainDefStorage
    {
        std::vector<b2Vec2> points;
        std::vector<b2SurfaceMaterial> materials;
        b2ChainDef def{};
    };

    [[nodiscard]] inline ChainDefStorage ToC(const ChainDef& def)
    {
        ChainDefStorage out;
        out.def = b2DefaultChainDef();
        out.def.userData = def.userData;
        out.def.ghost1 = ToC(def.ghost1);
        out.def.ghost2 = ToC(def.ghost2);
        out.def.filter = ToC(def.filter);
        out.def.isLoop = def.isLoop;
        out.def.enableSensorEvents = def.enableSensorEvents;

        out.points.reserve(def.points.size());
        for (const Vec2 p : def.points)
        {
            out.points.push_back(ToC(p));
        }

        out.def.points = out.points.data();
        out.def.pointCount = static_cast<int>(out.points.size());

        if (!def.materials.empty())
        {
            out.materials.reserve(def.materials.size());
            for (const SurfaceMaterial& material : def.materials)
            {
                out.materials.push_back(ToC(material));
            }

            out.def.materials = out.materials.data();
            out.def.materialCount = static_cast<int>(out.materials.size());
        }

        return out;
    }
} // namespace jade::b2d::detail
