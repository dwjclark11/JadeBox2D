#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace jade::b2d
{
    struct Version
    {
        int major{ 0 };
        int minor{ 0 };
        int revision{ 0 };

        [[nodiscard]] constexpr bool operator==(const Version&) const noexcept = default;
    };

    using AssertHandler = int(const char* condition, const char* fileName, int lineNumber);
    using LogHandler = void(const char* message);

    // Size is in bytes and alignment is a power of two, return null on failure
    using AllocHandler = void*(std::size_t size, int alignment);
    // Receives the size that was requested for the block
    using FreeHandler = void(void* pMemory, std::size_t size);

    [[nodiscard]] Version GetBox2DVersion() noexcept;

    // Replaces the allocator for everything Box2D allocates, call before creating any world, pass null for both to
    // restore the default
    void SetAllocator(AllocHandler* pAlloc, FreeHandler* pFree) noexcept;

    // Bytes currently allocated by Box2D
    [[nodiscard]] std::size_t GetByteCount() noexcept;

    // Always false, this wrapper is built for single precision Box2D
    [[nodiscard]] bool IsDoublePrecision() noexcept;
    [[nodiscard]] bool IsAvx2Available() noexcept;

    // Platform specific timer ticks, only differences are meaningful
    [[nodiscard]] std::uint64_t GetTicks() noexcept;
    [[nodiscard]] float GetMilliseconds(std::uint64_t startTicks) noexcept;

    // Returns milliseconds since startTicks and sets startTicks to now
    [[nodiscard]] float GetMillisecondsAndReset(std::uint64_t& startTicks) noexcept;

    // Hint for busy wait loops, not called Yield because windows.h defines a macro with that name
    void SpinWaitHint() noexcept;

    // djb2 hash for determinism tests, start from 5381
    [[nodiscard]] std::uint32_t Hash(std::uint32_t hash, std::span<const std::byte> data) noexcept;

    void SetLengthUnitsPerMeter(float lengthUnits) noexcept;
    [[nodiscard]] float GetLengthUnitsPerMeter() noexcept;

    void SetAssertHandler(AssertHandler* pHandler) noexcept;
    void SetLogHandler(LogHandler* pHandler) noexcept;

} // namespace jade::b2d
