#include "gs_runner.hpp"

#include "clock_utils.hpp"

#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <optional>

namespace wfb_ts::runner
{
    namespace gs_defaults
    {

        constexpr size_t RX_BUFFER_SIZE = 2048;
        constexpr size_t MAX_PENDING_ENTRIES = 1024;
        constexpr auto PENDING_TTL = std::chrono::seconds(5);

    }  // namespace gs_defaults

    GroundStationRunner::GroundStationRunner(const cli::AppConfig& config)
        : config_(config)
        , switcher_(config.iface, config.dry_run_freq)
    {
        pending_.reserve(64);
    }

    void GroundStationRunner::init_initial_frequency()
    {
        const auto& table = rf::FrequencyTable::entries();

        if (config_.dry_run_freq)
        {
            current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
            const auto& entry = table[current_freq_idx_];
            std::cout << "[GS][FREQ] Dry-run mode: initial index [" << current_freq_idx_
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
                std::cout << "[GS][FREQ] Detected " << config_.iface
                    << ": ch=" << entry.channel << " (" << entry.freq_mhz << " MHz, "
                    << rf::FrequencyTable::band_name(entry.band)
                    << ") -> table index [" << current_freq_idx_ << "]\n";
                return;
            }

            current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
            const auto& fallback = table[current_freq_idx_];
            std::cerr << "[GS][FREQ][WARN] Detected " << config_.iface
                << " on ch=" << detected.channel << " (" << detected.freq_mhz
                << " MHz), not in table; using fallback index [" << current_freq_idx_
                << "] ch=" << fallback.channel << " (" << fallback.freq_mhz << " MHz)\n";
            return;
        }

        current_freq_idx_ = rf::FrequencyTable::INITIAL_INDEX;
        const auto& fallback = table[current_freq_idx_];
        std::cerr << "[GS][FREQ][WARN] Could not detect current frequency on " << config_.iface
            << " (" << err << "); using default index [" << current_freq_idx_
            << "] ch=" << fallback.channel << " (" << fallback.freq_mhz << " MHz)\n";
    }

    void GroundStationRunner::run(const std::atomic<bool>& running)
    {
        net::UdpTransport transport;
        transport.open_and_bind(config_.local_host, config_.local_port);
        const net::UdpEndpoint remote = net::UdpTransport::make_endpoint(config_.remote_host, config_.remote_port);

        char remote_buf[32];
        std::cout << "[GS] Starting Ground Station\n"
            << "[GS] Local port: " << config_.local_host << ":" << transport.bound_port() << "\n"
            << "[GS] WFB-NG MAVLink tunnel: " << remote.format_to(remote_buf, sizeof(remote_buf)) << "\n"
            << "[GS] Send interval: " << config_.interval_ms << " ms\n";

        init_initial_frequency();

        if (config_.test_freq)
        {
            const auto& table = rf::FrequencyTable::entries();
            std::cout << "[GS][FREQ] Frequency hopping enabled (" << table.size() << " entries"
                << ", interval=" << config_.freq_interval_ms << " ms"
                << ", iface=" << config_.iface
                << (config_.dry_run_freq ? ", dry-run" : "") << ")\n";
        }
        std::cout << std::flush;

        using Clock = std::chrono::steady_clock;
        const auto interval = std::chrono::milliseconds(config_.interval_ms);
        auto next_send = Clock::now();
        next_freq_switch_ = next_send + std::chrono::milliseconds(config_.freq_interval_ms);

        std::array<uint8_t, gs_defaults::RX_BUFFER_SIZE> rx_buf{};
        mavlink::DecodeResult decoded;
        decoded.timesync_frames.reserve(8);

        while (running.load(std::memory_order_relaxed))
        {
            auto now = Clock::now();
            if (config_.test_freq)
            {
                maybe_initiate_freq_switch(now);
            }

            if (now >= next_send)
            {
                send_timestamp(transport, remote);
                prune_expired(now);

                next_send += interval;
                if (next_send <= now)
                {
                    next_send = now + interval;
                }
            }

            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(next_send - Clock::now()).count();
            const int timeout_ms = std::max<int>(0, static_cast<int>(remaining));

            net::UdpEndpoint sender;
            const ssize_t n = transport.recv_from(rx_buf.data(), rx_buf.size(), sender, timeout_ms);
            if (n > 0)
            {
                process_incoming(rx_buf.data(), static_cast<size_t>(n), sender, decoded);
            }
        }

        std::cout << "\n[GS] Stopped. Summary: sent=" << total_sent_
            << ", acked=" << total_acked_
            << ", lost(timeout)=" << total_lost_;
        if (config_.test_freq)
        {
            std::cout << ", freq_switches=" << total_freq_switches_;
        }
        std::cout << "\n" << std::flush;
    }

    void GroundStationRunner::maybe_initiate_freq_switch(std::chrono::steady_clock::time_point now)
    {
        if (freq_switch_pending_ || now < next_freq_switch_)
        {
            return;
        }

        const auto& table = rf::FrequencyTable::entries();
        pending_freq_idx_ = rf::FrequencyTable::next_index(current_freq_idx_);
        freq_switch_pending_ = true;

        const auto& cur = table[current_freq_idx_];
        const auto& nxt = table[pending_freq_idx_];
        std::cout << "[GS][FREQ] Initiating switch: [" << current_freq_idx_ << "] ch=" << cur.channel
            << " (" << cur.freq_mhz << " MHz) -> [" << pending_freq_idx_ << "] ch=" << nxt.channel
            << " (" << nxt.freq_mhz << " MHz, " << rf::FrequencyTable::band_name(nxt.band) << ")\n"
            << std::flush;
    }

    void GroundStationRunner::send_timestamp(const net::UdpTransport& transport, const net::UdpEndpoint& remote)
    {
        const int64_t ts1 = time::ClockUtils::uptime_ticks_ns();
        const uint8_t seq = tx_seq_++;
        const int64_t tc1 = freq_switch_pending_
            ? mavlink::MavlinkCodec::encode_freq_ctrl_tc1(
                false,
                static_cast<uint16_t>(current_freq_idx_),
                static_cast<uint16_t>(pending_freq_idx_))
            : 0;

        const auto frame = mavlink::MavlinkCodec::encode_timesync_v1(
            seq, config_.sys_id, config_.comp_id, tc1, ts1);

        std::string err;
        if (!transport.send_to(frame.data(), frame.size(), remote, err))
        {
            std::cerr << "[GS][ERR] Failed to send seq=" << static_cast<int>(seq)
                << ": " << err << "\n"
                << std::flush;
            return;
        }

        pending_[ts1] = PendingEntry{ std::chrono::steady_clock::now(), seq };
        ++total_sent_;

        if (config_.verbose)
        {
            char uptime_buf[32];
            std::cout << "[GS][TX] seq=" << static_cast<int>(seq)
                << " ts1=" << ts1 << " ("
                << time::ClockUtils::format_uptime(ts1, uptime_buf, sizeof(uptime_buf)) << ")";
            if (freq_switch_pending_)
            {
                std::cout << " [CMD_FREQ -> idx=" << pending_freq_idx_ << "]";
            }
            std::cout << "\n" << std::flush;
        }
    }

    void GroundStationRunner::process_incoming(
        const uint8_t* data,
        size_t size,
        const net::UdpEndpoint& sender,
        mavlink::DecodeResult& decoded)
    {
        const auto now = std::chrono::steady_clock::now();
        mavlink::MavlinkCodec::decode_buffer(data, size, decoded);

        if (decoded.crc_errors > 0)
        {
            char ep_buf[32];
            std::cerr << "[GS][WARN] CRC errors: " << decoded.crc_errors
                << " from " << sender.format_to(ep_buf, sizeof(ep_buf)) << "\n"
                << std::flush;
        }

        for (const auto& msg : decoded.timesync_frames)
        {
            const mavlink::TimesyncKind kind = mavlink::MavlinkCodec::classify_tc1(msg.tc1);
            if (kind == mavlink::TimesyncKind::TimestampReq || kind == mavlink::TimesyncKind::FreqSwitchReq)
            {
                continue;
            }

            auto it = pending_.find(msg.ts1);
            if (it == pending_.end())
            {
                if (config_.verbose)
                {
                    std::cout << "[GS][WARN] Unexpected/expired ACK ts1=" << msg.ts1
                        << " from sys=" << static_cast<int>(msg.sysid) << "\n"
                        << std::flush;
                }
                continue;
            }

            const auto rtt_us = std::chrono::duration_cast<std::chrono::microseconds>(
                now - it->second.sent_at).count();
            const double rtt_ms = static_cast<double>(rtt_us) / 1000.0;
            const uint8_t req_seq = it->second.seq;

            pending_.erase(it);
            ++total_acked_;

            char uptime_buf[32];
            if (kind == mavlink::TimesyncKind::FreqSwitchAck)
            {
                bool is_ack = false;
                uint16_t from_idx = 0;
                uint16_t to_idx = 0;
                mavlink::MavlinkCodec::decode_freq_ctrl_tc1(msg.tc1, is_ack, from_idx, to_idx);

                std::cout << std::fixed << std::setprecision(3)
                    << "[GS][ACK_FREQ] seq=" << static_cast<int>(req_seq)
                    << " ts1=" << msg.ts1 << " ("
                    << time::ClockUtils::format_uptime(msg.ts1, uptime_buf, sizeof(uptime_buf)) << ")"
                    << " | target_idx=" << to_idx
                    << " | RTT=" << rtt_ms << " ms"
                    << " | ok=" << total_acked_ << "/" << total_sent_ << "\n"
                    << std::flush;

                if (freq_switch_pending_ && to_idx == pending_freq_idx_)
                {
                    apply_freq_switch(pending_freq_idx_);
                }
            }
            else
            {
                std::cout << std::fixed << std::setprecision(3)
                    << "[GS][ACK] seq=" << static_cast<int>(req_seq)
                    << " ts1=" << msg.ts1 << " ("
                    << time::ClockUtils::format_uptime(msg.ts1, uptime_buf, sizeof(uptime_buf)) << ")"
                    << " | drone_tc1=" << msg.tc1
                    << " | RTT=" << rtt_ms << " ms"
                    << " | ok=" << total_acked_ << "/" << total_sent_ << "\n"
                    << std::flush;
            }
        }
    }

    void GroundStationRunner::apply_freq_switch(size_t target_idx)
    {
        const auto& table = rf::FrequencyTable::entries();
        const auto& next_entry = table[target_idx];

        std::string err;
        if (switcher_.switch_to(next_entry, err))
        {
            current_freq_idx_ = target_idx;
            ++total_freq_switches_;
            std::cout << "[GS][FREQ] Switched to [" << current_freq_idx_ << "] ch=" << next_entry.channel
                << " (" << next_entry.freq_mhz << " MHz, "
                << rf::FrequencyTable::band_name(next_entry.band) << ")\n"
                << std::flush;
        }
        else
        {
            std::cerr << "[GS][FREQ][ERR] " << err << "\n" << std::flush;
        }

        freq_switch_pending_ = false;
        next_freq_switch_ = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(config_.freq_interval_ms);
    }

    void GroundStationRunner::prune_expired(std::chrono::steady_clock::time_point now)
    {
        for (auto it = pending_.begin(); it != pending_.end();)
        {
            if ((now - it->second.sent_at) > gs_defaults::PENDING_TTL)
            {
                std::cerr << "[GS][TIMEOUT] No confirmation received for seq="
                    << static_cast<int>(it->second.seq)
                    << " ts1=" << it->first << "\n"
                    << std::flush;
                it = pending_.erase(it);
                ++total_lost_;
            }
            else
            {
                ++it;
            }
        }

        while (pending_.size() > gs_defaults::MAX_PENDING_ENTRIES)
        {
            auto oldest = std::min_element(
                pending_.begin(),
                pending_.end(),
                [](const auto& a, const auto& b) {
                    return a.second.sent_at < b.second.sent_at;
                });
            pending_.erase(oldest);
            ++total_lost_;
        }
    }

}  // namespace wfb_ts::runner
