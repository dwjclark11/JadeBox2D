#pragma once

#include <expected>

namespace jade::b2d
{
    enum class Error
    {
        InvalidDefinition,
        InvalidGeometry,
        InvalidHandle,
        CreationFailed
    };

    template <typename T>
    using Result = std::expected<T, Error>;

    [[nodiscard]] constexpr const char* ToString(Error error) noexcept
    {
        switch (error)
        {
            case Error::InvalidDefinition:
                return "InvalidDefinition";
            case Error::InvalidGeometry:
                return "InvalidGeometry";
            case Error::InvalidHandle:
                return "InvalidHandle";
            case Error::CreationFailed:
                return "CreationFailed";
        }

        return "Unknown";
    }
} // namespace jade::b2d
