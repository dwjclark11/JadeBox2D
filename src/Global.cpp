#include "jade/b2d/Global.hpp"

#include "Convert.hpp"

namespace jade::b2d
{
    Version GetBox2DVersion() noexcept
    {
        const b2Version version = b2GetVersion();
        return { version.major, version.minor, version.revision };
    }

    void SetAllocator(AllocHandler* pAlloc, FreeHandler* pFree) noexcept
    {
        // Half a pair would allocate with one allocator and free with another
        if ((pAlloc == nullptr) != (pFree == nullptr))
        {
            return;
        }

        b2SetAllocator(pAlloc, pFree);
    }

    std::size_t GetByteCount() noexcept
    {
        return b2GetByteCount();
    }

    bool IsDoublePrecision() noexcept
    {
        return b2IsDoublePrecision();
    }

    bool IsAvx2Available() noexcept
    {
        return b2IsAVX2Available();
    }

    std::uint64_t GetTicks() noexcept
    {
        return b2GetTicks();
    }

    float GetMilliseconds(std::uint64_t startTicks) noexcept
    {
        return b2GetMilliseconds(startTicks);
    }

    float GetMillisecondsAndReset(std::uint64_t& startTicks) noexcept
    {
        return b2GetMillisecondsAndReset(&startTicks);
    }

    void SpinWaitHint() noexcept
    {
        b2Yield();
    }

    std::uint32_t Hash(std::uint32_t hash, std::span<const std::byte> data) noexcept
    {
        return b2Hash(hash, reinterpret_cast<const std::uint8_t*>(data.data()), static_cast<int>(data.size()));
    }

    void SetLengthUnitsPerMeter(float lengthUnits) noexcept
    {
        b2SetLengthUnitsPerMeter(lengthUnits);
    }

    float GetLengthUnitsPerMeter() noexcept
    {
        return b2GetLengthUnitsPerMeter();
    }

    void SetAssertHandler(AssertHandler* pHandler) noexcept
    {
        b2SetAssertCallback(reinterpret_cast<b2AssertCallbackFcn*>(pHandler));
    }

    void SetLogHandler(LogHandler* pHandler) noexcept
    {
        b2SetLogCallback(reinterpret_cast<b2LogCallbackFcn*>(pHandler));
    }

} // namespace jade::b2d
