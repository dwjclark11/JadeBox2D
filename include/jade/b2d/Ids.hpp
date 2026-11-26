#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

namespace jade::b2d
{
    class WorldId
    {
    public:
        constexpr WorldId() noexcept = default;

        [[nodiscard]] constexpr bool IsNull() const noexcept
        {
            return m_Index1 == 0;
        }

        [[nodiscard]] constexpr explicit operator bool() const noexcept
        {
            return m_Index1 != 0;
        }

        [[nodiscard]] constexpr bool operator==(const WorldId&) const noexcept = default;

        [[nodiscard]] constexpr std::uint32_t ToU32() const noexcept
        {
            return (static_cast<std::uint32_t>(m_Index1) << 16) | static_cast<std::uint32_t>(m_Generation);
        }

        [[nodiscard]] static constexpr WorldId FromU32(std::uint32_t value) noexcept
        {
            WorldId id;
            id.m_Index1 = static_cast<std::uint16_t>(value >> 16);
            id.m_Generation = static_cast<std::uint16_t>(value);
            return id;
        }

    private:
        std::uint16_t m_Index1{ 0 };
        std::uint16_t m_Generation{ 0 };
    };

    template <typename Tag>
    class Handle
    {
    public:
        constexpr Handle() noexcept = default;

        [[nodiscard]] constexpr bool IsNull() const noexcept
        {
            return m_Index1 == 0;
        }

        [[nodiscard]] constexpr explicit operator bool() const noexcept
        {
            return m_Index1 != 0;
        }

        [[nodiscard]] constexpr bool operator==(const Handle&) const noexcept = default;

        [[nodiscard]] constexpr std::uint64_t ToU64() const noexcept
        {
            return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(m_Index1)) << 32) |
                   (static_cast<std::uint64_t>(m_World0) << 16) | static_cast<std::uint64_t>(m_Generation);
        }

        [[nodiscard]] static constexpr Handle FromU64(std::uint64_t value) noexcept
        {
            Handle id;
            id.m_Index1 = static_cast<std::int32_t>(value >> 32);
            id.m_World0 = static_cast<std::uint16_t>(value >> 16);
            id.m_Generation = static_cast<std::uint16_t>(value);
            return id;
        }

    private:
        std::int32_t m_Index1{ 0 };
        std::uint16_t m_World0{ 0 };
        std::uint16_t m_Generation{ 0 };
    };

    struct BodyTag;
    struct ShapeTag;
    struct ChainTag;
    struct JointTag;

    using BodyId = Handle<BodyTag>;
    using ShapeId = Handle<ShapeTag>;
    using ChainId = Handle<ChainTag>;
    using JointId = Handle<JointTag>;

    class ContactId
    {
    public:
        constexpr ContactId() noexcept = default;

        [[nodiscard]] constexpr bool IsNull() const noexcept
        {
            return m_Index1 == 0;
        }

        [[nodiscard]] constexpr explicit operator bool() const noexcept
        {
            return m_Index1 != 0;
        }

        [[nodiscard]] constexpr bool operator==(const ContactId&) const noexcept = default;

    private:
        std::int32_t m_Index1{ 0 };
        std::uint16_t m_World0{ 0 };
        std::int16_t m_Padding{ 0 };
        std::uint32_t m_Generation{ 0 };
    };
} // namespace jade::b2d

template <>
struct std::hash<jade::b2d::WorldId>
{
    [[nodiscard]] std::size_t operator()(const jade::b2d::WorldId& id) const noexcept
    {
        return std::hash<std::uint32_t>{}(id.ToU32());
    }
};

template <typename Tag>
struct std::hash<jade::b2d::Handle<Tag>>
{
    [[nodiscard]] std::size_t operator()(const jade::b2d::Handle<Tag>& id) const noexcept
    {
        return std::hash<std::uint64_t>{}(id.ToU64());
    }
};
