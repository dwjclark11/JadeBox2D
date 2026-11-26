#pragma once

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

    [[nodiscard]] Version GetBox2DVersion() noexcept;

    void SetLengthUnitsPerMeter(float lengthUnits) noexcept;
    [[nodiscard]] float GetLengthUnitsPerMeter() noexcept;

    void SetAssertHandler(AssertHandler* pHandler) noexcept;
    void SetLogHandler(LogHandler* pHandler) noexcept;

} // namespace jade::b2d
