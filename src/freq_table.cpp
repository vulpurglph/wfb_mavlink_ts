#include "freq_table.hpp"

#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstring>
#include <linux/wireless.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <system_error>
#include <unistd.h>

namespace wfb_ts::rf
{
    namespace table_data
    {

        /*
        // Previous 20-entry dual-band table (5.8 GHz / 2.4 GHz):
        constexpr std::array<FreqEntry, 20> kLegacyEntries20 =
        {{
            { 165, 5825, RadioBand::Band5G8 },
            {   6, 2437, RadioBand::Band2G4 },
            { 149, 5745, RadioBand::Band5G8 },
            {  11, 2462, RadioBand::Band2G4 },
            {  36, 5180, RadioBand::Band5G8 },
            {   1, 2412, RadioBand::Band2G4 },
            { 157, 5785, RadioBand::Band5G8 },
            {   9, 2452, RadioBand::Band2G4 },
            { 100, 5500, RadioBand::Band5G8 },
            {   4, 2427, RadioBand::Band2G4 },
            { 153, 5765, RadioBand::Band5G8 },
            {  13, 2472, RadioBand::Band2G4 },
            {  44, 5220, RadioBand::Band5G8 },
            {   2, 2417, RadioBand::Band2G4 },
            { 161, 5805, RadioBand::Band5G8 },
            {   8, 2447, RadioBand::Band2G4 },
            {  40, 5200, RadioBand::Band5G8 },
            {  12, 2467, RadioBand::Band2G4 },
            {  48, 5240, RadioBand::Band5G8 },
            {   7, 2442, RadioBand::Band2G4 }
        }};
        */

        // 24-entry 5 GHz / 5.8 GHz HT20 channel table (regdomain BO, no 2.4 GHz, no ch 144):
        // - Every channel is unique (zero duplicates)
        // - Minimum spacing between any adjacent entries (including wrap 23 -> 0) is >= 200 MHz
        // - Last entry [23] is channel 165 (5825 MHz)
        constexpr std::array<FreqEntry, FrequencyTable::TABLE_SIZE> kEntries =
        { {
            {  44, 5220, RadioBand::Band5G8 },
            { 108, 5540, RadioBand::Band5G8 },
            { 149, 5745, RadioBand::Band5G8 },
            { 104, 5520, RadioBand::Band5G8 },
            {  60, 5300, RadioBand::Band5G8 },
            { 132, 5660, RadioBand::Band5G8 },
            {  36, 5180, RadioBand::Band5G8 },
            { 153, 5765, RadioBand::Band5G8 },
            { 100, 5500, RadioBand::Band5G8 },
            { 140, 5700, RadioBand::Band5G8 },
            {  52, 5260, RadioBand::Band5G8 },
            { 128, 5640, RadioBand::Band5G8 },
            {  64, 5320, RadioBand::Band5G8 },
            { 112, 5560, RadioBand::Band5G8 },
            { 157, 5785, RadioBand::Band5G8 },
            { 116, 5580, RadioBand::Band5G8 },
            {  40, 5200, RadioBand::Band5G8 },
            { 120, 5600, RadioBand::Band5G8 },
            { 161, 5805, RadioBand::Band5G8 },
            {  56, 5280, RadioBand::Band5G8 },
            { 136, 5680, RadioBand::Band5G8 },
            {  48, 5240, RadioBand::Band5G8 },
            { 124, 5620, RadioBand::Band5G8 },
            { 165, 5825, RadioBand::Band5G8 }
        } };

    }  // namespace table_data

    namespace detail
    {

        static std::string_view resolve_iw_binary() noexcept
        {
            if (::access("/usr/sbin/iw", X_OK) == 0)
            {
                return "/usr/sbin/iw";
            }
            if (::access("/sbin/iw", X_OK) == 0)
            {
                return "/sbin/iw";
            }
            if (::access("/usr/bin/iw", X_OK) == 0)
            {
                return "/usr/bin/iw";
            }
            return "iw";
        }

        static bool parse_iw_info_output(
            std::string_view output,
            uint16_t& channel_out,
            uint16_t& freq_mhz_out) noexcept
        {
            size_t search_pos = 0;
            while (search_pos < output.size())
            {
                const size_t pos = output.find("channel ", search_pos);
                if (pos == std::string_view::npos)
                {
                    break;
                }

                const char* p = output.data() + pos + 8;
                const char* end = output.data() + output.size();

                uint16_t ch = 0;
                const auto ch_res = std::from_chars(p, end, ch);
                if (ch_res.ec == std::errc{} && ch > 0)
                {
                    const std::string_view rest(ch_res.ptr, static_cast<size_t>(end - ch_res.ptr));
                    const size_t open_paren = rest.find('(');
                    if (open_paren != std::string_view::npos && open_paren <= 2)
                    {
                        const char* mhz_ptr = rest.data() + open_paren + 1;
                        uint16_t mhz = 0;
                        const auto mhz_res = std::from_chars(mhz_ptr, end, mhz);
                        if (mhz_res.ec == std::errc{} && mhz > 0)
                        {
                            channel_out = ch;
                            freq_mhz_out = mhz;
                            return true;
                        }
                    }

                    channel_out = ch;
                    freq_mhz_out = 0;
                    return true;
                }

                search_pos = pos + 8;
            }

            return false;
        }

        static bool detect_via_iw_info(
            std::string_view iface,
            FreqEntry& entry_out,
            std::string& err_out)
        {
            char iface_buf[16]{};
            if (iface.empty() || iface.size() >= sizeof(iface_buf))
            {
                err_out = "Invalid interface name";
                return false;
            }
            std::memcpy(iface_buf, iface.data(), iface.size());
            iface_buf[iface.size()] = '\0';

            const std::string_view iw_sv = resolve_iw_binary();
            char iw_buf[32]{};
            if (iw_sv.size() >= sizeof(iw_buf))
            {
                err_out = "iw path too long";
                return false;
            }
            std::memcpy(iw_buf, iw_sv.data(), iw_sv.size());
            iw_buf[iw_sv.size()] = '\0';

            int pipefd[2]{ -1, -1 };
            if (::pipe(pipefd) < 0)
            {
                err_out = std::string("pipe() failed: ") + std::strerror(errno);
                return false;
            }

            char arg_dev[] = "dev";
            char arg_info[] = "info";
            char* const exec_argv[] = { iw_buf, arg_dev, iface_buf, arg_info, nullptr };

            const pid_t pid = ::fork();
            if (pid < 0)
            {
                const int saved = errno;
                ::close(pipefd[0]);
                ::close(pipefd[1]);
                err_out = std::string("fork() failed: ") + std::strerror(saved);
                return false;
            }

            if (pid == 0)
            {
                ::close(pipefd[0]);
                ::dup2(pipefd[1], STDOUT_FILENO);
                ::dup2(pipefd[1], STDERR_FILENO);
                ::close(pipefd[1]);
                ::execvp(exec_argv[0], exec_argv);
                ::_exit(127);
            }

            ::close(pipefd[1]);

            char out_buf[1024]{};
            size_t total_read = 0;
            while (total_read < sizeof(out_buf) - 1)
            {
                const ssize_t n = ::read(
                    pipefd[0],
                    out_buf + total_read,
                    sizeof(out_buf) - 1 - total_read);
                if (n < 0)
                {
                    if (errno == EINTR)
                    {
                        continue;
                    }
                    break;
                }
                if (n == 0)
                {
                    break;
                }
                total_read += static_cast<size_t>(n);
            }
            ::close(pipefd[0]);

            int status = 0;
            pid_t waited = -1;
            do
            {
                waited = ::waitpid(pid, &status, 0);
            } while (waited < 0 && errno == EINTR);

            if (waited < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
            {
                const int code = (waited >= 0 && WIFEXITED(status)) ? WEXITSTATUS(status) : -1;
                err_out = "iw dev info failed (exit code " + std::to_string(code) + ")";
                return false;
            }

            uint16_t ch = 0;
            uint16_t freq_mhz = 0;
            if (!parse_iw_info_output(std::string_view(out_buf, total_read), ch, freq_mhz))
            {
                err_out = "Channel/frequency not found in iw info output";
                return false;
            }

            entry_out.channel = ch;
            entry_out.freq_mhz = freq_mhz;
            entry_out.band = (freq_mhz > 0 && freq_mhz < 3000) || (freq_mhz == 0 && ch <= 14)
                ? RadioBand::Band2G4
                : RadioBand::Band5G8;
            return true;
        }

        static bool detect_via_wext_ioctl(
            std::string_view iface,
            FreqEntry& entry_out,
            std::string& err_out)
        {
            if (iface.empty() || iface.size() >= IFNAMSIZ)
            {
                err_out = "Invalid interface name";
                return false;
            }

            const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
            if (fd < 0)
            {
                err_out = std::string("socket() failed: ") + std::strerror(errno);
                return false;
            }

            iwreq wrq{};
            std::memset(&wrq, 0, sizeof(wrq));
            std::memcpy(wrq.ifr_name, iface.data(), iface.size());

            if (::ioctl(fd, SIOCGIWFREQ, &wrq) < 0)
            {
                const int saved = errno;
                ::close(fd);
                err_out = std::string("ioctl(SIOCGIWFREQ) failed: ") + std::strerror(saved);
                return false;
            }
            ::close(fd);

            const int32_t m = wrq.u.freq.m;
            const int16_t e = wrq.u.freq.e;
            if (m <= 0)
            {
                err_out = "Interface returned zero frequency";
                return false;
            }

            if (e == 0 && m <= 200)
            {
                entry_out.channel = static_cast<uint16_t>(m);
                entry_out.freq_mhz = 0;
                entry_out.band = (entry_out.channel <= 14) ? RadioBand::Band2G4 : RadioBand::Band5G8;
                return true;
            }

            if (e < 0 || e > 9)
            {
                err_out = "Unsupported iw_freq exponent";
                return false;
            }

            const double hz = static_cast<double>(m) * std::pow(10.0, static_cast<double>(e));
            const long long mhz = std::llround(hz / 1'000'000.0);
            if (mhz <= 0 || mhz > 65535)
            {
                err_out = "Frequency out of range";
                return false;
            }

            entry_out.freq_mhz = static_cast<uint16_t>(mhz);
            entry_out.channel = 0;
            entry_out.band = (entry_out.freq_mhz < 3000) ? RadioBand::Band2G4 : RadioBand::Band5G8;
            return true;
        }

    }  // namespace detail

    const std::array<FreqEntry, FrequencyTable::TABLE_SIZE>& FrequencyTable::entries() noexcept
    {
        return table_data::kEntries;
    }

    size_t FrequencyTable::next_index(size_t current_idx) noexcept
    {
        return (current_idx + 1) % TABLE_SIZE;
    }

    std::optional<size_t> FrequencyTable::find_index_by_freq_mhz(uint16_t freq_mhz) noexcept
    {
        if (freq_mhz == 0)
        {
            return std::nullopt;
        }

        for (size_t idx = 0; idx < TABLE_SIZE; ++idx)
        {
            if (table_data::kEntries[idx].freq_mhz == freq_mhz)
            {
                return idx;
            }
        }
        return std::nullopt;
    }

    std::optional<size_t> FrequencyTable::find_index_by_channel(uint16_t channel) noexcept
    {
        if (channel == 0)
        {
            return std::nullopt;
        }

        for (size_t idx = 0; idx < TABLE_SIZE; ++idx)
        {
            if (table_data::kEntries[idx].channel == channel)
            {
                return idx;
            }
        }
        return std::nullopt;
    }

    std::string_view FrequencyTable::band_name(RadioBand band) noexcept
    {
        if (band == RadioBand::Band2G4)
        {
            return "2.4 GHz";
        }
        return "5.8 GHz";
    }

    ChannelSwitcher::ChannelSwitcher(std::string_view iface, bool dry_run)
        : iface_(iface)
        , dry_run_(dry_run)
    {
    }

    bool ChannelSwitcher::detect_current(FreqEntry& entry_out, std::string& err_out) const
    {
        if (dry_run_)
        {
            entry_out = FrequencyTable::entries()[FrequencyTable::INITIAL_INDEX];
            return true;
        }

        std::string iw_err;
        if (detail::detect_via_iw_info(iface_, entry_out, iw_err))
        {
            return true;
        }

        std::string ioctl_err;
        if (detail::detect_via_wext_ioctl(iface_, entry_out, ioctl_err))
        {
            return true;
        }

        err_out = iw_err + "; " + ioctl_err;
        return false;
    }

    bool ChannelSwitcher::switch_to(const FreqEntry& entry, std::string& err_out) const
    {
        if (dry_run_)
        {
            return true;
        }

        char ch_buf[8]{};
        const auto res = std::to_chars(ch_buf, ch_buf + sizeof(ch_buf) - 1, entry.channel);
        if (res.ec != std::errc{})
        {
            err_out = "Failed to format channel number";
            return false;
        }
        *res.ptr = '\0';

        char iface_buf[16]{};
        if (iface_.empty() || iface_.size() >= sizeof(iface_buf))
        {
            err_out = "Invalid interface name";
            return false;
        }
        std::memcpy(iface_buf, iface_.data(), iface_.size());
        iface_buf[iface_.size()] = '\0';

        const std::string_view iw_sv = detail::resolve_iw_binary();
        char iw_buf[32]{};
        if (iw_sv.size() >= sizeof(iw_buf))
        {
            err_out = "iw path too long";
            return false;
        }
        std::memcpy(iw_buf, iw_sv.data(), iw_sv.size());
        iw_buf[iw_sv.size()] = '\0';

        char arg_sudo[] = "sudo";
        char arg_n[] = "-n";
        char arg_dev[] = "dev";
        char arg_set[] = "set";
        char arg_channel[] = "channel";
        char arg_ht20[] = "HT20";

        const bool is_root = (::geteuid() == 0);
        char* const argv_root[] =
        {
            iw_buf, arg_dev, iface_buf, arg_set, arg_channel, ch_buf, arg_ht20, nullptr
        };
        char* const argv_sudo[] =
        {
            arg_sudo, arg_n, iw_buf, arg_dev, iface_buf, arg_set, arg_channel, ch_buf, arg_ht20, nullptr
        };
        char* const* exec_argv = is_root ? argv_root : argv_sudo;

        const pid_t pid = ::fork();
        if (pid < 0)
        {
            err_out = std::string("fork() failed: ") + std::strerror(errno);
            return false;
        }

        if (pid == 0)
        {
            ::execvp(exec_argv[0], exec_argv);
            ::_exit(127);
        }

        int status = 0;
        pid_t waited = -1;
        do
        {
            waited = ::waitpid(pid, &status, 0);
        } while (waited < 0 && errno == EINTR);

        if (waited < 0)
        {
            err_out = std::string("waitpid() failed: ") + std::strerror(errno);
            return false;
        }

        if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
        {
            const int code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
            err_out = "Command failed (exit code " + std::to_string(code) +
                ") for ch " + std::string(ch_buf) + " on " + iface_;
            return false;
        }

        return true;
    }

}  // namespace wfb_ts::rf
