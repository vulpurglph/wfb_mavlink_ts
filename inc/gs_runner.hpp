#pragma once

#include "config.hpp"
#include "freq_table.hpp"
#include "mavlink_codec.hpp"
#include "udp_transport.hpp"
#include "wfb_stats_client.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <unordered_map>
#include <vector>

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
        int compute_poll_timeout_ms(
            std::chrono::steady_clock::time_point now,
            std::chrono::steady_clock::time_point next_send) const noexcept;
        void maybe_initiate_test_freq_switch(std::chrono::steady_clock::time_point now);
        void send_timestamp(
            const net::UdpTransport& transport,
            const net::UdpEndpoint& remote,
            bool force_freq_cmd,
            uint16_t cmd_from_idx,
            uint16_t cmd_to_idx);
        void process_incoming(
            const uint8_t* data,
            size_t size,
            const net::UdpEndpoint& sender,
            mavlink::DecodeResult& decoded);
        void process_stats_samples(
            const std::vector<telemetry::LinkSignalSample>& samples,
            const net::UdpTransport& transport,
            const net::UdpEndpoint& remote,
            std::chrono::steady_clock::time_point& next_send);
        void trigger_auto_freq_on_red_zone(
            const telemetry::LinkSignalSample& sample,
            const net::UdpTransport& transport,
            const net::UdpEndpoint& remote,
            std::chrono::steady_clock::time_point& next_send);
        void process_auto_freq_timers(std::chrono::steady_clock::time_point now);
        void apply_freq_switch(size_t target_idx, std::string_view reason);
        void prune_expired(std::chrono::steady_clock::time_point now);

        cli::AppConfig config_;
        rf::ChannelSwitcher switcher_;
        telemetry::WfbStatsClient stats_client_;
        uint8_t tx_seq_ = 0;
        uint64_t total_sent_ = 0;
        uint64_t total_acked_ = 0;
        uint64_t total_lost_ = 0;
        uint64_t total_freq_switches_ = 0;
        size_t current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
        bool first_ack_received_ = false;

        // --test-freq state
        bool test_switch_pending_ = false;
        size_t test_pending_freq_idx_ = 0;
        std::chrono::steady_clock::time_point next_test_freq_switch_{};

        // --auto-freq state
        std::chrono::steady_clock::time_point last_ack_at_{};
        std::chrono::steady_clock::time_point auto_red_cooldown_until_{};
        bool auto_switch_scheduled_ = false;
        size_t auto_switch_target_idx_ = 0;
        std::chrono::steady_clock::time_point auto_switch_at_{};

        std::unordered_map<int64_t, PendingEntry> pending_;
    };

}  // namespace wfb_ts::runner
