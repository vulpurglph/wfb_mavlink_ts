#include "gs_runner.hpp"

#include "clock_utils.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <optional>
#include <poll.h>
#include <stdexcept>

namespace wfb_ts::runner
{
    namespace gs_defaults
    {

        constexpr size_t RX_BUFFER_SIZE = 2048;
        constexpr size_t MAX_PENDING_ENTRIES = 1024;
        constexpr auto PENDING_TTL = std::chrono::seconds(5);
        constexpr auto RED_ZONE_COOLDOWN = std::chrono::milliseconds(1500);

    }  // namespace gs_defaults

    GroundStationRunner::GroundStationRunner(const cli::AppConfig& config)
        : config_(config)
        , switcher_(config.iface, config.dry_run_freq)
        , stats_client_(config.stats_host, config.stats_port)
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
            std::cout << "[GS][FREQ] Test frequency hopping enabled (" << table.size() << " entries"
                << ", interval=" << config_.freq_interval_ms << " ms"
                << ", iface=" << config_.iface
                << (config_.dry_run_freq ? ", dry-run" : "") << ")\n"
                << "[GS][FREQ] Waiting for first ACK from drone before starting channel hopping\n";
        }
        else if (config_.auto_freq)
        {
            const auto& table = rf::FrequencyTable::entries();
            std::cout << "[GS][AUTO_FREQ] Anti-jamming mode enabled (" << table.size() << " entries"
                << ", timeout=" << config_.auto_timeout_ms << " ms"
                << ", red_zone=(RSSI < " << config_.rssi_red_dbm << " dBm or SNR < " << config_.snr_red_db << " dB)"
                << ", stats=" << config_.stats_host << ":" << config_.stats_port
                << ", gs_switch_delay=" << config_.gs_switch_delay_ms << " ms"
                << ", iface=" << config_.iface
                << (config_.dry_run_freq ? ", dry-run" : "") << ")\n"
                << "[GS][AUTO_FREQ] Waiting for first ACK from drone before arming frequency switches\n";
        }
        std::cout << std::flush;

        using Clock = std::chrono::steady_clock;
        const auto interval = std::chrono::milliseconds(config_.interval_ms);
        auto next_send = Clock::now();
        next_test_freq_switch_ = next_send + std::chrono::milliseconds(config_.freq_interval_ms);
        last_ack_at_ = next_send;
        auto_red_cooldown_until_ = next_send;

        std::array<uint8_t, gs_defaults::RX_BUFFER_SIZE> rx_buf{};
        mavlink::DecodeResult decoded;
        decoded.timesync_frames.reserve(8);

        std::vector<telemetry::LinkSignalSample> samples;
        samples.reserve(8);

        while (running.load(std::memory_order_relaxed))
        {
            auto now = Clock::now();

            if (config_.test_freq)
            {
                maybe_initiate_test_freq_switch(now);
            }

            if (config_.auto_freq)
            {
                stats_client_.ensure_connected(now);
                process_auto_freq_timers(now);
            }

            now = Clock::now();
            if (now >= next_send)
            {
                send_timestamp(
                    transport,
                    remote,
                    test_switch_pending_,
                    static_cast<uint16_t>(current_freq_idx_),
                    static_cast<uint16_t>(test_pending_freq_idx_));
                prune_expired(now);

                next_send += interval;
                if (next_send <= now)
                {
                    next_send = now + interval;
                }
            }

            const int timeout_ms = compute_poll_timeout_ms(Clock::now(), next_send);

            pollfd pfds[2]{};
            nfds_t nfds = 1;
            pfds[0].fd = transport.native_handle();
            pfds[0].events = POLLIN;
            pfds[0].revents = 0;

            if (config_.auto_freq && stats_client_.fd() >= 0)
            {
                pfds[1].fd = stats_client_.fd();
                pfds[1].events = stats_client_.poll_events();
                pfds[1].revents = 0;
                nfds = 2;
            }

            const int rc = ::poll(pfds, nfds, timeout_ms);
            if (rc < 0)
            {
                if (errno == EINTR)
                {
                    continue;
                }
                throw std::runtime_error(std::string("poll() failed: ") + std::strerror(errno));
            }

            if (rc > 0)
            {
                if ((pfds[0].revents & POLLIN) != 0)
                {
                    net::UdpEndpoint sender;
                    const ssize_t n = transport.recv_from(rx_buf.data(), rx_buf.size(), sender, 0);
                    if (n > 0)
                    {
                        process_incoming(rx_buf.data(), static_cast<size_t>(n), sender, decoded);
                    }
                }

                if (nfds == 2 && pfds[1].revents != 0)
                {
                    samples.clear();
                    stats_client_.handle_poll_events(pfds[1].revents, Clock::now(), samples);
                    if (!samples.empty())
                    {
                        process_stats_samples(samples, transport, remote, next_send);
                    }
                }
            }
        }

        std::cout << "\n[GS] Stopped. Summary: sent=" << total_sent_
            << ", acked=" << total_acked_
            << ", lost(timeout)=" << total_lost_;
        if (config_.test_freq || config_.auto_freq)
        {
            std::cout << ", freq_switches=" << total_freq_switches_;
        }
        std::cout << "\n" << std::flush;
    }

    int GroundStationRunner::compute_poll_timeout_ms(
        std::chrono::steady_clock::time_point now,
        std::chrono::steady_clock::time_point next_send) const noexcept
    {
        auto rem_send = std::chrono::duration_cast<std::chrono::milliseconds>(next_send - now).count();
        int timeout_ms = std::max<int>(0, static_cast<int>(rem_send));

        if (config_.auto_freq && first_ack_received_)
        {
            const auto ack_deadline = last_ack_at_ + std::chrono::milliseconds(config_.auto_timeout_ms);
            const auto rem_ack = std::chrono::duration_cast<std::chrono::milliseconds>(ack_deadline - now).count();
            timeout_ms = std::min(timeout_ms, std::max<int>(0, static_cast<int>(rem_ack)));

            if (auto_switch_scheduled_)
            {
                const auto rem_sw = std::chrono::duration_cast<std::chrono::milliseconds>(auto_switch_at_ - now).count();
                timeout_ms = std::min(timeout_ms, std::max<int>(0, static_cast<int>(rem_sw)));
            }
        }

        return timeout_ms;
    }

    void GroundStationRunner::maybe_initiate_test_freq_switch(std::chrono::steady_clock::time_point now)
    {
        if (!first_ack_received_ || test_switch_pending_ || now < next_test_freq_switch_)
        {
            return;
        }

        const auto& table = rf::FrequencyTable::entries();
        test_pending_freq_idx_ = rf::FrequencyTable::next_index(current_freq_idx_);
        test_switch_pending_ = true;

        const auto& cur = table[current_freq_idx_];
        const auto& nxt = table[test_pending_freq_idx_];
        std::cout << "[GS][FREQ] Initiating switch: [" << current_freq_idx_ << "] ch=" << cur.channel
            << " (" << cur.freq_mhz << " MHz) -> [" << test_pending_freq_idx_ << "] ch=" << nxt.channel
            << " (" << nxt.freq_mhz << " MHz, " << rf::FrequencyTable::band_name(nxt.band) << ")\n"
            << std::flush;
    }

    void GroundStationRunner::send_timestamp(
        const net::UdpTransport& transport,
        const net::UdpEndpoint& remote,
        bool force_freq_cmd,
        uint16_t cmd_from_idx,
        uint16_t cmd_to_idx)
    {
        const int64_t ts1 = time::ClockUtils::uptime_ticks_ns();
        const uint8_t seq = tx_seq_++;
        const int64_t tc1 = force_freq_cmd
            ? mavlink::MavlinkCodec::encode_freq_ctrl_tc1(false, cmd_from_idx, cmd_to_idx)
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
            if (force_freq_cmd)
            {
                std::cout << " [CMD_FREQ -> idx=" << cmd_to_idx << "]";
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

            if (!first_ack_received_)
            {
                first_ack_received_ = true;
                next_test_freq_switch_ = now + std::chrono::milliseconds(config_.freq_interval_ms);
                auto_red_cooldown_until_ = now;
                if (config_.test_freq || config_.auto_freq)
                {
                    std::cout << "[GS][FREQ] First ACK received from drone; frequency hopping armed\n"
                        << std::flush;
                }
            }

            // Reset 3-second link-loss timer on every confirmed timestamp ACK
            if (config_.auto_freq)
            {
                last_ack_at_ = now;
            }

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

                if (config_.test_freq && test_switch_pending_ && to_idx == test_pending_freq_idx_)
                {
                    apply_freq_switch(test_pending_freq_idx_, "FREQ");
                    test_switch_pending_ = false;
                    next_test_freq_switch_ = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(config_.freq_interval_ms);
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

    void GroundStationRunner::process_stats_samples(
        const std::vector<telemetry::LinkSignalSample>& samples,
        const net::UdpTransport& transport,
        const net::UdpEndpoint& remote,
        std::chrono::steady_clock::time_point& next_send)
    {
        if (!config_.auto_freq || !first_ack_received_ || auto_switch_scheduled_)
        {
            return;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now < auto_red_cooldown_until_)
        {
            return;
        }

        const auto& table = rf::FrequencyTable::entries();
        const uint16_t current_mhz = table[current_freq_idx_].freq_mhz;

        for (const auto& sample : samples)
        {
            // Ignore stale 1-second stats belonging to a previous frequency
            if (sample.freq_mhz > 0 && sample.freq_mhz != current_mhz)
            {
                continue;
            }

            const bool rssi_red = sample.has_rssi && (sample.rssi_dbm < static_cast<double>(config_.rssi_red_dbm));
            const bool snr_red = sample.has_snr && (sample.snr_db < static_cast<double>(config_.snr_red_db));

            if (rssi_red || snr_red)
            {
                trigger_auto_freq_on_red_zone(sample, transport, remote, next_send);
                break;
            }
        }
    }

    void GroundStationRunner::trigger_auto_freq_on_red_zone(
        const telemetry::LinkSignalSample& sample,
        const net::UdpTransport& transport,
        const net::UdpEndpoint& remote,
        std::chrono::steady_clock::time_point& next_send)
    {
        const auto now = std::chrono::steady_clock::now();
        const auto& table = rf::FrequencyTable::entries();
        const size_t next_idx = rf::FrequencyTable::next_index(current_freq_idx_);
        const auto& cur = table[current_freq_idx_];
        const auto& nxt = table[next_idx];

        std::cout << std::fixed << std::setprecision(1)
            << "[GS][AUTO_FREQ] Red-zone signal on " << sample.id
            << " (RSSI=" << sample.rssi_dbm << " dBm, SNR=" << sample.snr_db << " dB)"
            << " | [" << current_freq_idx_ << "] ch=" << cur.channel
            << " -> sending cmd to drone & switching to [" << next_idx << "] ch=" << nxt.channel
            << " (" << nxt.freq_mhz << " MHz)\n"
            << std::flush;

        send_timestamp(
            transport,
            remote,
            true,
            static_cast<uint16_t>(current_freq_idx_),
            static_cast<uint16_t>(next_idx));

        next_send = now + std::chrono::milliseconds(config_.interval_ms);

        if (config_.gs_switch_delay_ms == 0)
        {
            apply_freq_switch(next_idx, "AUTO_FREQ");
            const auto switched_at = std::chrono::steady_clock::now();
            last_ack_at_ = switched_at;
            auto_red_cooldown_until_ = switched_at + gs_defaults::RED_ZONE_COOLDOWN;
        }
        else
        {
            auto_switch_scheduled_ = true;
            auto_switch_target_idx_ = next_idx;
            auto_switch_at_ = now + std::chrono::milliseconds(config_.gs_switch_delay_ms);
        }
    }

    void GroundStationRunner::process_auto_freq_timers(std::chrono::steady_clock::time_point now)
    {
        if (!first_ack_received_)
        {
            return;
        }

        if (auto_switch_scheduled_)
        {
            if (now >= auto_switch_at_)
            {
                apply_freq_switch(auto_switch_target_idx_, "AUTO_FREQ");
                auto_switch_scheduled_ = false;
                const auto switched_at = std::chrono::steady_clock::now();
                last_ack_at_ = switched_at;
                auto_red_cooldown_until_ = switched_at + gs_defaults::RED_ZONE_COOLDOWN;
            }
            return;
        }

        const auto elapsed = now - last_ack_at_;
        if (elapsed >= std::chrono::milliseconds(config_.auto_timeout_ms))
        {
            const size_t next_idx = rf::FrequencyTable::next_index(current_freq_idx_);
            const auto& table = rf::FrequencyTable::entries();
            const auto& nxt = table[next_idx];

            std::cout << "[GS][AUTO_FREQ] No ACK from drone for " << config_.auto_timeout_ms
                << " ms -> auto-switching to [" << next_idx << "] ch=" << nxt.channel
                << " (" << nxt.freq_mhz << " MHz)\n"
                << std::flush;

            apply_freq_switch(next_idx, "AUTO_FREQ");
            const auto switched_at = std::chrono::steady_clock::now();
            last_ack_at_ = switched_at;
            auto_red_cooldown_until_ = switched_at + gs_defaults::RED_ZONE_COOLDOWN;
        }
    }

    void GroundStationRunner::apply_freq_switch(size_t target_idx, std::string_view reason)
    {
        const auto& table = rf::FrequencyTable::entries();
        const auto& next_entry = table[target_idx];

        std::string err;
        if (switcher_.switch_to(next_entry, err))
        {
            current_freq_idx_ = target_idx;
            ++total_freq_switches_;
            std::cout << "[GS][" << reason << "] Switched to [" << current_freq_idx_ << "] ch=" << next_entry.channel
                << " (" << next_entry.freq_mhz << " MHz, "
                << rf::FrequencyTable::band_name(next_entry.band) << ")\n"
                << std::flush;
        }
        else
        {
            std::cerr << "[GS][" << reason << "][ERR] " << err << "\n" << std::flush;
        }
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
