#pragma once

#include "freq_table.hpp"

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
        bool auto_freq = false;
        std::string iface{ rf::DEFAULT_IFACE };
        uint32_t freq_interval_ms = 5000;
        uint32_t drone_switch_delay_ms = 120;
        uint32_t gs_switch_delay_ms = 20;
        uint32_t auto_timeout_ms = 3000;
        int32_t rssi_red_dbm = -82;
        int32_t snr_red_db = 8;
        std::string stats_host = "127.0.0.1";
        uint16_t stats_port = 8103;
        bool dry_run_freq = false;
    };

    bool parse_args(int argc, const char* const argv[], AppConfig& out_config);
    void print_usage(std::string_view prog_name);

}  // namespace wfb_ts::cli
