#include "drone_runner.hpp"

#include "clock_utils.hpp"

#include <algorithm>
#include <array>
#include <iostream>
#include <optional>

namespace wfb_ts::runner
{
    namespace drone_defaults
    {

        constexpr size_t RX_BUFFER_SIZE = 2048;
        constexpr int POLL_TIMEOUT_MS = 200;
        constexpr auto SECOND_ACK_DELAY = std::chrono::milliseconds(15);

    }  // namespace drone_defaults

    DroneRunner::DroneRunner(const cli::AppConfig& config)
        : config_(config)
        , switcher_(config.iface, config.dry_run_freq)
    {
    }

    void DroneRunner::init_initial_frequency()
    {
        const auto& table = rf::FrequencyTable::entries();

        if (config_.dry_run_freq)
        {
            current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
            const auto& entry = table[current_freq_idx_];
            std::cout << "[DRONE][FREQ] Dry-run mode: initial index [" << current_freq_idx_
                << "] ch=" << entry.channel << " (" << entry.freq_mhz << " MHz, "
                << rf::FrequencyTable::band_name(entry.band) << ")\n";
            return;
        }

        rf::FreqEntry detected{};
        std::string err;
        if (switcher_.detect_current(detected, err))
        {
            std::optional<size_t> idx;
            if (detected.freq_mhz > 0)
            {
                idx = rf::FrequencyTable::find_index_by_freq_mhz(detected.freq_mhz);
            }
            if (!idx.has_value() && detected.channel > 0)
            {
                idx = rf::FrequencyTable::find_index_by_channel(detected.channel);
            }

            if (idx.has_value())
            {
                current_freq_idx_ = *idx;
                const auto& entry = table[current_freq_idx_];
                std::cout << "[DRONE][FREQ] Detected " << config_.iface
                    << ": ch=" << entry.channel << " (" << entry.freq_mhz << " MHz, "
                    << rf::FrequencyTable::band_name(entry.band)
                    << ") -> table index [" << current_freq_idx_ << "]\n";
                return;
            }

            current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
            const auto& fallback = table[current_freq_idx_];
            std::cerr << "[DRONE][FREQ][WARN] Detected " << config_.iface
                << " on ch=" << detected.channel << " (" << detected.freq_mhz
                << " MHz), not in table; using fallback index [" << current_freq_idx_
                << "] ch=" << fallback.channel << " (" << fallback.freq_mhz << " MHz)\n";
            return;
        }

        current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
        const auto& fallback = table[current_freq_idx_];
        std::cerr << "[DRONE][FREQ][WARN] Could not detect current frequency on " << config_.iface
            << " (" << err << "); using default index [" << current_freq_idx_
            << "] ch=" << fallback.channel << " (" << fallback.freq_mhz << " MHz)\n";
    }

    void DroneRunner::run(const std::atomic<bool>& running)
    {
        net::UdpTransport transport;
        transport.open_and_bind(config_.local_host, config_.local_port);

        std::cout << "[DRONE] Starting airborne echo responder\n"
            << "[DRONE] Listening for MAVLink tunnel on "
            << config_.local_host << ":" << transport.bound_port() << "\n";

        init_initial_frequency();

        std::cout << "[DRONE][FREQ] Config: iface=" << config_.iface
            << ", switch_delay=" << config_.drone_switch_delay_ms << " ms"
            << (config_.dry_run_freq ? ", dry-run" : "") << "\n"
            << std::flush;

        std::array<uint8_t, drone_defaults::RX_BUFFER_SIZE> rx_buf{};
        mavlink::DecodeResult decoded;
        decoded.timesync_frames.reserve(8);

        while (running.load(std::memory_order_relaxed))
        {
            const int timeout_ms = compute_poll_timeout_ms(std::chrono::steady_clock::now());

            net::UdpEndpoint sender;
            const ssize_t n = transport.recv_from(rx_buf.data(), rx_buf.size(), sender, timeout_ms);
            if (n > 0)
            {
                handle_packet(transport, rx_buf.data(), static_cast<size_t>(n), sender, decoded);
            }

            process_timers(transport, std::chrono::steady_clock::now());
        }

        std::cout << "\n[DRONE] Stopped. Total confirmations sent: " << total_echoed_
            << ", freq_switches=" << total_freq_switches_ << "\n"
            << std::flush;
    }

    int DroneRunner::compute_poll_timeout_ms(std::chrono::steady_clock::time_point now) const noexcept
    {
        int timeout_ms = drone_defaults::POLL_TIMEOUT_MS;

        if (second_ack_pending_)
        {
            const auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(second_ack_at_ - now).count();
            timeout_ms = std::min(timeout_ms, std::max<int>(0, static_cast<int>(rem)));
        }

        if (switch_scheduled_)
        {
            const auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(switch_exec_at_ - now).count();
            timeout_ms = std::min(timeout_ms, std::max<int>(0, static_cast<int>(rem)));
        }

        return timeout_ms;
    }

    void DroneRunner::process_timers(
        const net::UdpTransport& transport,
        std::chrono::steady_clock::time_point now)
    {
        if (second_ack_pending_ && now >= second_ack_at_)
        {
            std::string err;
            if (!transport.send_to(second_ack_frame_.data(), second_ack_frame_.size(), second_ack_target_, err))
            {
                char ep_buf[32];
                std::cerr << "[DRONE][ERR] Failed to send duplicate FREQ ACK to "
                    << second_ack_target_.format_to(ep_buf, sizeof(ep_buf))
                    << ": " << err << "\n"
                    << std::flush;
            }
            second_ack_pending_ = false;
        }

        if (switch_scheduled_ && now >= switch_exec_at_)
        {
            const auto& table = rf::FrequencyTable::entries();
            const auto& next_entry = table[scheduled_freq_idx_];

            std::string err;
            if (switcher_.switch_to(next_entry, err))
            {
                current_freq_idx_ = scheduled_freq_idx_;
                ++total_freq_switches_;
                std::cout << "[DRONE][FREQ] Switched to [" << current_freq_idx_ << "] ch=" << next_entry.channel
                    << " (" << next_entry.freq_mhz << " MHz, "
                    << rf::FrequencyTable::band_name(next_entry.band) << ")\n"
                    << std::flush;
            }
            else
            {
                std::cerr << "[DRONE][FREQ][ERR] " << err << "\n" << std::flush;
            }

            switch_scheduled_ = false;
            second_ack_pending_ = false;
        }
    }

    void DroneRunner::handle_packet(
        const net::UdpTransport& transport,
        const uint8_t* data,
        size_t size,
        const net::UdpEndpoint& sender,
        mavlink::DecodeResult& decoded)
    {
        mavlink::MavlinkCodec::decode_buffer(data, size, decoded);

        char ep_buf[32];
        const std::string_view sender_sv = sender.format_to(ep_buf, sizeof(ep_buf));

        if (decoded.crc_errors > 0)
        {
            std::cerr << "[DRONE][WARN] CRC errors: " << decoded.crc_errors
                << " from " << sender_sv << "\n"
                << std::flush;
        }

        for (const auto& msg : decoded.timesync_frames)
        {
            const mavlink::TimesyncKind kind = mavlink::MavlinkCodec::classify_tc1(msg.tc1);

            if (kind == mavlink::TimesyncKind::TimestampReq)
            {
                int64_t drone_ticks = time::ClockUtils::uptime_ticks_ns();
                if (drone_ticks == 0)
                {
                    drone_ticks = 1;
                }

                const uint8_t reply_seq = tx_seq_++;
                const auto reply = mavlink::MavlinkCodec::encode_timesync_v1(
                    reply_seq, config_.sys_id, config_.comp_id, drone_ticks, msg.ts1);

                std::string err;
                if (!transport.send_to(reply.data(), reply.size(), sender, err))
                {
                    std::cerr << "[DRONE][ERR] Failed to echo back to " << sender_sv
                        << ": " << err << "\n"
                        << std::flush;
                    continue;
                }

                ++total_echoed_;

                if (config_.verbose || (total_echoed_ % 5 == 1))
                {
                    char uptime_buf[32];
                    std::cout << "[DRONE][ECHO] from " << sender_sv
                        << " | rx_seq=" << static_cast<int>(msg.seq)
                        << " | ts1=" << msg.ts1 << " ("
                        << time::ClockUtils::format_uptime(msg.ts1, uptime_buf, sizeof(uptime_buf)) << ")"
                        << " | tc1=" << drone_ticks
                        << " | total=" << total_echoed_ << "\n"
                        << std::flush;
                }
            }
            else if (kind == mavlink::TimesyncKind::FreqSwitchReq)
            {
                bool is_ack = false;
                uint16_t cmd_from_idx = 0;
                uint16_t cmd_to_idx = 0;
                mavlink::MavlinkCodec::decode_freq_ctrl_tc1(msg.tc1, is_ack, cmd_from_idx, cmd_to_idx);

                const bool cmd_valid =
                    (cmd_from_idx < rf::FrequencyTable::TABLE_SIZE) &&
                    (cmd_to_idx == rf::FrequencyTable::next_index(cmd_from_idx));

                const size_t local_next_idx = rf::FrequencyTable::next_index(current_freq_idx_);
                const size_t next_idx = switch_scheduled_
                    ? scheduled_freq_idx_
                    : (cmd_valid ? static_cast<size_t>(cmd_to_idx) : local_next_idx);

                if (!switch_scheduled_ && cmd_valid && cmd_to_idx != local_next_idx)
                {
                    std::cout << "[DRONE][FREQ] Resyncing index with GS: local [" << current_freq_idx_
                        << " -> " << local_next_idx << "], GS [" << cmd_from_idx
                        << " -> " << cmd_to_idx << "]\n"
                        << std::flush;
                }

                const uint16_t ack_from_idx = cmd_valid
                    ? cmd_from_idx
                    : static_cast<uint16_t>(current_freq_idx_);

                const int64_t ack_tc1 = mavlink::MavlinkCodec::encode_freq_ctrl_tc1(
                    true,
                    ack_from_idx,
                    static_cast<uint16_t>(next_idx));

                const uint8_t reply_seq = tx_seq_++;
                const auto reply = mavlink::MavlinkCodec::encode_timesync_v1(
                    reply_seq, config_.sys_id, config_.comp_id, ack_tc1, msg.ts1);

                std::string err;
                if (!transport.send_to(reply.data(), reply.size(), sender, err))
                {
                    std::cerr << "[DRONE][ERR] Failed to send FREQ ACK to " << sender_sv
                        << ": " << err << "\n"
                        << std::flush;
                    continue;
                }

                ++total_echoed_;

                const auto now = std::chrono::steady_clock::now();
                if (!switch_scheduled_)
                {
                    scheduled_freq_idx_ = next_idx;
                    switch_scheduled_ = true;
                    switch_exec_at_ = now + std::chrono::milliseconds(config_.drone_switch_delay_ms);

                    if (config_.drone_switch_delay_ms >= 30)
                    {
                        second_ack_pending_ = true;
                        second_ack_at_ = now + drone_defaults::SECOND_ACK_DELAY;
                        second_ack_target_ = sender;
                        second_ack_frame_ = reply;
                    }

                    const auto& table = rf::FrequencyTable::entries();
                    const auto& next_entry = table[scheduled_freq_idx_];
                    char uptime_buf[32];
                    std::cout << "[DRONE][FREQ] Received switch cmd with ts1=" << msg.ts1 << " ("
                        << time::ClockUtils::format_uptime(msg.ts1, uptime_buf, sizeof(uptime_buf)) << ")"
                        << " | ACK sent -> switching to [" << scheduled_freq_idx_ << "] ch=" << next_entry.channel
                        << " (" << next_entry.freq_mhz << " MHz, "
                        << rf::FrequencyTable::band_name(next_entry.band) << ")"
                        << " in " << config_.drone_switch_delay_ms << " ms\n"
                        << std::flush;
                }
            }
        }
    }

}  // namespace wfb_ts::runner
