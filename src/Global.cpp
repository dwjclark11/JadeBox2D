#include "jade/b2d/Global.hpp"

#include "Convert.hpp"

namespace jade::b2d
{
    Version GetBox2DVersion() noexcept
    {
        const b2Version version = b2GetVersion();
        return { version.major, version.minor, version.revision };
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
