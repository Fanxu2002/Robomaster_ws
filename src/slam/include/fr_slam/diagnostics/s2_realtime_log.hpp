#pragma once

#include <cstdlib>

namespace fr_s2
{

inline bool realtime_log_enabled() noexcept
{
    static const bool enabled = []() noexcept
    {
        const char *value =
            std::getenv("FR_REALTIME_MODE");

        return value != nullptr &&
               value[0] == '1' &&
               value[1] == '\0';
    }();

    return enabled;
}

} // namespace fr_s2
