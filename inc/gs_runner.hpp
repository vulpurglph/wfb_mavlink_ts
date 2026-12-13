#pragma once

#include "config.hpp"
#include "freq_table.hpp"
#include "mavlink_codec.hpp"
#include "udp_transport.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <unordered_map>

namespace wfb_ts::runner
{

    class GroundStationRunner
    {
    public:
        explicit GroundStationRunner(const cli::AppConfig& config);
        void run(const std::atomic<bool>& running);

    private:
        struct PendingEntry
        {
            std::chrono::steady_clock::time_point sent_at;
            uint8_t seq = 0;
        };

        void init_initial_frequency();
        void maybe_initiate_freq_switch(std::chrono::steady_clock::time_point now);
        void send_timestamp(const net::UdpTransport& transport, const net::UdpEndpoint& remote);
        void process_incoming(
            const uint8_t* data,
            size_t size,
            const net::UdpEndpoint& sender,
            mavlink::DecodeResult& decoded);
        void apply_freq_switch(size_t target_idx);
        void prune_expired(std::chrono::steady_clock::time_point now);

        cli::AppConfig config_;
        rf::ChannelSwitcher switcher_;
        uint8_t tx_seq_ = 0;
        uint64_t total_sent_ = 0;
        uint64_t total_acked_ = 0;
        uint64_t total_lost_ = 0;
        uint64_t total_freq_switches_ = 0;
        size_t current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
        bool freq_switch_pending_ = false;
        size_t pending_freq_idx_ = 0;
        std::chrono::steady_clock::time_point next_freq_switch_{};
        std::unordered_map<int64_t, PendingEntry> pending_;
    };

}  // namespace wfb_ts::runner
