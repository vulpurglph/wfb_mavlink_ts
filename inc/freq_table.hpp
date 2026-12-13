#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace wfb_ts::rf
{

    enum class RadioBand
    {
        Band2G4,
        Band5G8
    };

    struct FreqEntry
    {
        uint16_t channel = 0;
        uint16_t freq_mhz = 0;
        RadioBand band = RadioBand::Band5G8;
    };

    class FrequencyTable
    {
    public:
        static constexpr size_t TABLE_SIZE = 30;
        static constexpr size_t INITIAL_INDEX = TABLE_SIZE - 1;

        static const std::array<FreqEntry, TABLE_SIZE>& entries() noexcept;
        static size_t next_index(size_t current_idx) noexcept;
        static std::string_view band_name(RadioBand band) noexcept;
    };

    class ChannelSwitcher
    {
    public:
        ChannelSwitcher(std::string_view iface, bool dry_run);

        bool switch_to(const FreqEntry& entry, std::string& err_out) const;

    private:
        std::string iface_;
        bool dry_run_ = false;
    };

}  // namespace wfb_ts::rf