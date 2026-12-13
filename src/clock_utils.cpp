#include "clock_utils.hpp"

#include <charconv>
#include <chrono>
#include <system_error>

namespace wfb_ts::time
{

    int64_t ClockUtils::uptime_ticks_ns() noexcept
    {
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    }

    std::string_view ClockUtils::format_uptime(int64_t ticks_ns, char* buf, size_t buf_size) noexcept
    {
        if (buf == nullptr || buf_size < 12)
        {
            return {};
        }

        const bool neg = ticks_ns < 0;
        const uint64_t abs_ns = neg
            ? static_cast<uint64_t>(-(ticks_ns + 1)) + 1ULL
            : static_cast<uint64_t>(ticks_ns);
        const uint64_t total_us = abs_ns / 1000ULL;
        const uint64_t sec = total_us / 1'000'000ULL;
        const uint64_t frac = total_us % 1'000'000ULL;

        char* ptr = buf;
        char* end = buf + buf_size;
        if (neg)
        {
            *ptr++ = '-';
        }

        const auto res = std::to_chars(ptr, end, sec);
        if (res.ec != std::errc{} || (end - res.ptr) < 8)
        {
            return {};
        }

        ptr = res.ptr;
        *ptr++ = '.';

        uint64_t div = 100'000ULL;
        for (int i = 0; i < 6; ++i)
        {
            *ptr++ = static_cast<char>('0' + ((frac / div) % 10ULL));
            div /= 10ULL;
        }
        *ptr++ = 's';

        return std::string_view(buf, static_cast<size_t>(ptr - buf));
    }

}  // namespace wfb_ts::time