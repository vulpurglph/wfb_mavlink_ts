#include "freq_table.hpp"

#include <cerrno>
#include <charconv>
#include <cstring>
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

        // 30-entry 5 GHz / 5.8 GHz HT20 channel table (regdomain BO, no 2.4 GHz, no ch 144):
        // - Contains all 24 unique channels from 5180..5825 MHz excluding ch 144 (6 channels repeated to reach 30)
        // - Minimum spacing between any adjacent entries (including wrap 29 -> 0) is >= 205 MHz
        // - Last entry [29] is channel 165 (5825 MHz)
        constexpr std::array<FreqEntry, FrequencyTable::TABLE_SIZE> kEntries =
        { {
            { 108, 5540, RadioBand::Band5G8 },
            {  48, 5240, RadioBand::Band5G8 },
            { 136, 5680, RadioBand::Band5G8 },
            {  60, 5300, RadioBand::Band5G8 },
            { 153, 5765, RadioBand::Band5G8 },
            { 112, 5560, RadioBand::Band5G8 },
            {  36, 5180, RadioBand::Band5G8 },
            { 124, 5620, RadioBand::Band5G8 },
            { 165, 5825, RadioBand::Band5G8 },
            {  52, 5260, RadioBand::Band5G8 },
            { 153, 5765, RadioBand::Band5G8 },
            { 100, 5500, RadioBand::Band5G8 },
            {  40, 5200, RadioBand::Band5G8 },
            { 132, 5660, RadioBand::Band5G8 },
            {  64, 5320, RadioBand::Band5G8 },
            { 157, 5785, RadioBand::Band5G8 },
            { 116, 5580, RadioBand::Band5G8 },
            {  44, 5220, RadioBand::Band5G8 },
            { 128, 5640, RadioBand::Band5G8 },
            {  56, 5280, RadioBand::Band5G8 },
            { 149, 5745, RadioBand::Band5G8 },
            { 104, 5520, RadioBand::Band5G8 },
            {  48, 5240, RadioBand::Band5G8 },
            { 140, 5700, RadioBand::Band5G8 },
            {  36, 5180, RadioBand::Band5G8 },
            { 161, 5805, RadioBand::Band5G8 },
            { 120, 5600, RadioBand::Band5G8 },
            {  52, 5260, RadioBand::Band5G8 },
            { 100, 5500, RadioBand::Band5G8 },
            { 165, 5825, RadioBand::Band5G8 }
        } };

    }  // namespace table_data

    const std::array<FreqEntry, FrequencyTable::TABLE_SIZE>& FrequencyTable::entries() noexcept
    {
        return table_data::kEntries;
    }

    size_t FrequencyTable::next_index(size_t current_idx) noexcept
    {
        return (current_idx + 1) % TABLE_SIZE;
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

        char arg_sudo[] = "sudo";
        char arg_n[] = "-n";
        char arg_iw[] = "iw";
        char arg_dev[] = "dev";
        char arg_set[] = "set";
        char arg_channel[] = "channel";
        char arg_ht20[] = "HT20";

        const bool is_root = (::geteuid() == 0);
        char* const argv_root[] =
        {
            arg_iw, arg_dev, iface_buf, arg_set, arg_channel, ch_buf, arg_ht20, nullptr
        };
        char* const argv_sudo[] =
        {
            arg_sudo, arg_n, arg_iw, arg_dev, iface_buf, arg_set, arg_channel, ch_buf, arg_ht20, nullptr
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
