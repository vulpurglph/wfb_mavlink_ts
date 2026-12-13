#include "gs_runner.hpp"

#include "clock_utils.hpp"

#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>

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
    {
        pending_.reserve(64);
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
            << "[GS] Send interval: " << config_.interval_ms << " ms\n"
            << std::flush;

        using Clock = std::chrono::steady_clock;
        const auto interval = std::chrono::milliseconds(config_.interval_ms);
        auto next_send = Clock::now();

        std::array<uint8_t, gs_defaults::RX_BUFFER_SIZE> rx_buf{};
        mavlink::DecodeResult decoded;
        decoded.timesync_frames.reserve(8);

        while (running.load(std::memory_order_relaxed))
        {
            auto now = Clock::now();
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
            << ", lost(timeout)=" << total_lost_ << "\n"
            << std::flush;
    }

    void GroundStationRunner::send_timestamp(const net::UdpTransport& transport, const net::UdpEndpoint& remote)
    {
        const int64_t ts1 = time::ClockUtils::uptime_ticks_ns();
        const uint8_t seq = tx_seq_++;
        const auto frame = mavlink::MavlinkCodec::encode_timesync_v1(
            seq, config_.sys_id, config_.comp_id, 0, ts1);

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
                << time::ClockUtils::format_uptime(ts1, uptime_buf, sizeof(uptime_buf)) << ")\n"
                << std::flush;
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
            // Ignore unresponded requests (tc1 == 0) to prevent echo loops
            if (msg.tc1 == 0)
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