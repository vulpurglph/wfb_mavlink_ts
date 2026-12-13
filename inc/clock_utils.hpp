#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace wfb_ts::time
{
    class ClockUtils
    {
    public:
        static int64_t uptime_ticks_ns() noexcept;
        static std::string_view format_uptime(int64_t ticks_ns, char* buf, size_t buf_size) noexcept;
    };

}  // namespace wfb_ts::time