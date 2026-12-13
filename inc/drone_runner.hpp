#pragma once

#include "config.hpp"
#include "freq_table.hpp"
#include "mavlink_codec.hpp"
#include "udp_transport.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace wfb_ts::runner
{

    class DroneRunner
    {
    public:
        explicit DroneRunner(const cli::AppConfig& config);
        void run(const std::atomic<bool>& running);

    private:
        void init_initial_frequency();
        int compute_poll_timeout_ms(std::chrono::steady_clock::time_point now) const noexcept;
        void process_timers(
            const net::UdpTransport& transport,
            std::chrono::steady_clock::time_point now);
        void handle_packet(
            const net::UdpTransport& transport,
            const uint8_t* data,
            size_t size,
            const net::UdpEndpoint& sender,
            mavlink::DecodeResult& decoded);

        cli::AppConfig config_;
        rf::ChannelSwitcher switcher_;
        uint8_t tx_seq_ = 0;
        uint64_t total_echoed_ = 0;
        uint64_t total_freq_switches_ = 0;
        size_t current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
        bool switch_scheduled_ = false;
        size_t scheduled_freq_idx_ = 0;
        std::chrono::steady_clock::time_point switch_exec_at_{};
        bool second_ack_pending_ = false;
        std::chrono::steady_clock::time_point second_ack_at_{};
        net::UdpEndpoint second_ack_target_{};
        std::array<uint8_t, mavlink::MavlinkCodec::TIMESYNC_V1_FRAME_LEN> second_ack_frame_{};
    };

}  // namespace wfb_ts::runner
