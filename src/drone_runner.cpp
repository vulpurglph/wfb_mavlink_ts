#include "drone_runner.hpp"

#include "clock_utils.hpp"

#include <array>
#include <iostream>

namespace wfb_ts::runner
{
    namespace drone_defaults
    {

        constexpr size_t RX_BUFFER_SIZE = 2048;
        constexpr int POLL_TIMEOUT_MS = 200;

    }  // namespace drone_defaults

    DroneRunner::DroneRunner(const cli::AppConfig& config)
        : config_(config)
    {
    }

    void DroneRunner::run(const std::atomic<bool>& running)
    {
        net::UdpTransport transport;
        transport.open_and_bind(config_.local_host, config_.local_port);

        std::cout << "[DRONE] Starting airborne echo responder\n"
            << "[DRONE] Listening for MAVLink tunnel on "
            << config_.local_host << ":" << transport.bound_port() << "\n"
            << std::flush;

        std::array<uint8_t, drone_defaults::RX_BUFFER_SIZE> rx_buf{};
        mavlink::DecodeResult decoded;
        decoded.timesync_frames.reserve(8);

        while (running.load(std::memory_order_relaxed))
        {
            net::UdpEndpoint sender;
            const ssize_t n = transport.recv_from(
                rx_buf.data(), rx_buf.size(), sender, drone_defaults::POLL_TIMEOUT_MS);
            if (n > 0)
            {
                handle_packet(transport, rx_buf.data(), static_cast<size_t>(n), sender, decoded);
            }
        }

        std::cout << "\n[DRONE] Stopped. Total confirmations sent: "
            << total_echoed_ << "\n"
            << std::flush;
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
            // Only respond to incoming requests (tc1 == 0)
            if (msg.tc1 != 0)
            {
                continue;
            }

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
    }

}  // namespace wfb_ts::runner