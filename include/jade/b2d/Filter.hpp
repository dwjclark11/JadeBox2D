#pragma once

#include <cstdint>

namespace jade::b2d
{
    inline constexpr std::uint64_t DefaultCategoryBits{ 1 };
    inline constexpr std::uint64_t DefaultMaskBits{ ~std::uint64_t{ 0 } };

    struct Filter
    {
        std::uint64_t categoryBits{ DefaultCategoryBits };
        std::uint64_t maskBits{ DefaultMaskBits };
        int groupIndex{ 0 };

        [[nodiscard]] constexpr bool operator==(const Filter&) const noexcept = default;
    };

    struct QueryFilter
    {
        std::uint64_t categoryBits{ DefaultCategoryBits };
        std::uint64_t maskBits{ DefaultMaskBits };

        [[nodiscard]] constexpr bool operator==(const QueryFilter&) const noexcept = default;
    };
} // namespace jade::b2d
