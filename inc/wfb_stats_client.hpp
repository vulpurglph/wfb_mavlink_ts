#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace wfb_ts::telemetry
{

    struct LinkSignalSample
    {
        std::string id;
        uint16_t freq_mhz = 0;
        double rssi_dbm = 0.0;
        double snr_db = 0.0;
        bool has_rssi = false;
        bool has_snr = false;
    };

    class WfbStatsClient
    {
    public:
        WfbStatsClient(std::string_view host, uint16_t port);
        ~WfbStatsClient();

        WfbStatsClient(const WfbStatsClient&) = delete;
        WfbStatsClient& operator=(const WfbStatsClient&) = delete;

        void ensure_connected(std::chrono::steady_clock::time_point now);
        int fd() const noexcept;
        short poll_events() const noexcept;
        bool is_connected() const noexcept;

        void handle_poll_events(
            short revents,
            std::chrono::steady_clock::time_point now,
            std::vector<LinkSignalSample>& samples_out);

        static bool parse_rx_json_line(std::string_view line, LinkSignalSample& sample_out);

    private:
        void disconnect(std::chrono::steady_clock::time_point now) noexcept;
        void extract_complete_lines(std::vector<LinkSignalSample>& samples_out);

        std::string host_;
        uint16_t port_ = 8103;
        int socket_fd_ = -1;
        bool connecting_ = false;
        bool connected_ = false;
        std::chrono::steady_clock::time_point next_reconnect_at_{};
        std::string rx_buffer_;
    };

}  // namespace wfb_ts::telemetry
