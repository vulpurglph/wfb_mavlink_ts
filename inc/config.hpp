#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace wfb_ts::cli
{

    enum class AppRole
    {
        GroundStation,
        Drone
    };

    struct AppConfig
    {
        AppRole role = AppRole::GroundStation;
        std::string local_host = "0.0.0.0";
        uint16_t local_port = 0;
        std::string remote_host = "127.0.0.1";
        uint16_t remote_port = 14550;
        uint32_t interval_ms = 200;
        uint8_t sys_id = 255;
        uint8_t comp_id = 190;
        bool verbose = false;
        bool test_freq = false;
        std::string iface = "wlan1";
        uint32_t freq_interval_ms = 5000;
        uint32_t drone_switch_delay_ms = 120;
        bool dry_run_freq = false;
    };

    bool parse_args(int argc, const char* const argv[], AppConfig& out_config);
    void print_usage(std::string_view prog_name);

}  // namespace wfb_ts::cli
