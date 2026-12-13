#pragma once

#include "config.hpp"
#include "mavlink_codec.hpp"
#include "udp_transport.hpp"

#include <atomic>
#include <cstdint>

namespace wfb_ts::runner
{

    class DroneRunner
    {
    public:
        explicit DroneRunner(const cli::AppConfig& config);
        void run(const std::atomic<bool>& running);

    private:
        void handle_packet(
            const net::UdpTransport& transport,
            const uint8_t* data,
            size_t size,
            const net::UdpEndpoint& sender,
            mavlink::DecodeResult& decoded);

        cli::AppConfig config_;
        uint8_t tx_seq_ = 0;
        uint64_t total_echoed_ = 0;
    };

}  // namespace wfb_ts::runner