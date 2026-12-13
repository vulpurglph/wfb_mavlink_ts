#include "config.hpp"

#include <charconv>
#include <iostream>
#include <stdexcept>
#include <system_error>

namespace wfb_ts::cli
{
    namespace detail
    {

        static std::string build_msg(
            std::string_view a,
            std::string_view b = {},
            std::string_view c = {},
            std::string_view d = {})
        {
            std::string msg;
            msg.reserve(a.size() + b.size() + c.size() + d.size());
            msg.append(a);
            msg.append(b);
            msg.append(c);
            msg.append(d);
            return msg;
        }

        template <typename IntType>
        static IntType parse_int(std::string_view val, std::string_view flag)
        {
            if (val.empty())
            {
                throw std::invalid_argument(build_msg("Empty value for ", flag));
            }
            IntType num = 0;
            const char* begin = val.data();
            const char* end = val.data() + val.size();
            const auto res = std::from_chars(begin, end, num);
            if (res.ec != std::errc{} || res.ptr != end)
            {
                throw std::invalid_argument(build_msg("Invalid value for ", flag, ": ", val));
            }
            return num;
        }

        static uint16_t parse_port(std::string_view val, std::string_view flag)
        {
            return parse_int<uint16_t>(val, flag);
        }

        static uint32_t parse_positive_u32(std::string_view val, std::string_view flag)
        {
            const uint32_t num = parse_int<uint32_t>(val, flag);
            if (num == 0)
            {
                throw std::invalid_argument(build_msg("Value must be > 0 for ", flag, ": ", val));
            }
            return num;
        }

        static uint8_t parse_u8(std::string_view val, std::string_view flag)
        {
            return parse_int<uint8_t>(val, flag);
        }

        static int32_t parse_i32(std::string_view val, std::string_view flag)
        {
            return parse_int<int32_t>(val, flag);
        }

        static bool is_valid_iface(std::string_view iface) noexcept
        {
            if (iface.empty() || iface.size() > 15)
            {
                return false;
            }
            for (char ch : iface)
            {
                const bool ok =
                    (ch >= 'a' && ch <= 'z') ||
                    (ch >= 'A' && ch <= 'Z') ||
                    (ch >= '0' && ch <= '9') ||
                    ch == '-' || ch == '_' || ch == '.';
                if (!ok)
                {
                    return false;
                }
            }
            return true;
        }

    }  // namespace detail

    void print_usage(std::string_view prog_name)
    {
        std::cout
            << "Usage: " << prog_name << " --mode <gs|drone> [options]\n\n"
            << "Options:\n"
            << "  --mode <gs|drone>           Node role: gs (ground station) or drone (air unit) [required]\n"
            << "  --local-host <ip>           Local IP address to bind (default: 0.0.0.0)\n"
            << "  --local-port <port>         Local UDP port (gs: 0, drone: 14550)\n"
            << "  --remote-host <ip>          WFB-NG tunnel IP address (gs: 127.0.0.1)\n"
            << "  --remote-port <port>        WFB-NG tunnel UDP port (gs: 14550)\n"
            << "  --interval-ms <ms>          GS send interval in milliseconds (default: 200)\n"
            << "  --sys-id <id>               MAVLink System ID (gs: 255, drone: 1)\n"
            << "  --comp-id <id>              MAVLink Component ID (default: 190)\n"
            << "  --test-freq                 Periodic 5s channel hopping test (gs, mutually exclusive with --auto-freq)\n"
            << "  --auto-freq                 Anti-jamming automatic frequency hopping (gs/drone, mutually exclusive with --test-freq)\n"
            << "  --iface <name>              Wi-Fi monitor interface for iw (default: " << rf::DEFAULT_IFACE << ")\n"
            << "  --freq-interval-ms <ms>     Channel switch interval for --test-freq (default: 5000)\n"
            << "  --switch-delay-ms <ms>      Drone delay after ACK before iw switch in --test-freq (default: 120)\n"
            << "  --gs-switch-delay-ms <ms>   GS TX flush delay before iw switch in --auto-freq (default: 20)\n"
            << "  --auto-timeout-ms <ms>      Link-loss timeout before auto-switch in --auto-freq (default: 3000)\n"
            << "  --rssi-red <dbm>            Red-zone RSSI threshold (< value triggers switch, default: -82)\n"
            << "  --snr-red <db>              Red-zone SNR threshold (< value triggers switch, default: 8)\n"
            << "  --stats-host <ip>           WFB-NG JSON telemetry host (default: 127.0.0.1)\n"
            << "  --stats-port <port>         WFB-NG JSON telemetry TCP port (default: 8103)\n"
            << "  --dry-run-freq              Simulate channel switches without invoking iw\n"
            << "  --verbose                   Enable verbose per-packet logging\n"
            << "  --help                      Show this help message\n";
    }

    bool parse_args(int argc, const char* const argv[], AppConfig& out_config)
    {
        bool mode_set = false;
        bool local_port_set = false;
        bool sys_id_set = false;

        for (int i = 1; i < argc; ++i)
        {
            const std::string_view arg = argv[i];
            auto need_value = [&](std::string_view flag) -> std::string_view {
                if (i + 1 >= argc)
                {
                    throw std::invalid_argument(detail::build_msg("Missing value for flag ", flag));
                }
                return std::string_view(argv[++i]);
                };

            if (arg == "--help" || arg == "-h")
            {
                print_usage(argc > 0 ? std::string_view(argv[0]) : std::string_view("wfb_mavlink_ts"));
                return false;
            }
            else if (arg == "--mode")
            {
                const std::string_view mode = need_value(arg);
                if (mode == "gs")
                {
                    out_config.role = AppRole::GroundStation;
                }
                else if (mode == "drone")
                {
                    out_config.role = AppRole::Drone;
                }
                else
                {
                    throw std::invalid_argument(detail::build_msg("Unknown mode: ", mode, " (expected gs or drone)"));
                }
                mode_set = true;
            }
            else if (arg == "--local-host")
            {
                const std::string_view val = need_value(arg);
                out_config.local_host.assign(val.data(), val.size());
            }
            else if (arg == "--local-port")
            {
                out_config.local_port = detail::parse_port(need_value(arg), arg);
                local_port_set = true;
            }
            else if (arg == "--remote-host")
            {
                const std::string_view val = need_value(arg);
                out_config.remote_host.assign(val.data(), val.size());
            }
            else if (arg == "--remote-port")
            {
                out_config.remote_port = detail::parse_port(need_value(arg), arg);
            }
            else if (arg == "--interval-ms")
            {
                out_config.interval_ms = detail::parse_positive_u32(need_value(arg), arg);
            }
            else if (arg == "--sys-id")
            {
                out_config.sys_id = detail::parse_u8(need_value(arg), arg);
                sys_id_set = true;
            }
            else if (arg == "--comp-id")
            {
                out_config.comp_id = detail::parse_u8(need_value(arg), arg);
            }
            else if (arg == "--test-freq")
            {
                out_config.test_freq = true;
            }
            else if (arg == "--auto-freq")
            {
                out_config.auto_freq = true;
            }
            else if (arg == "--iface")
            {
                const std::string_view val = need_value(arg);
                if (!detail::is_valid_iface(val))
                {
                    throw std::invalid_argument(detail::build_msg("Invalid interface name: ", val));
                }
                out_config.iface.assign(val.data(), val.size());
            }
            else if (arg == "--freq-interval-ms")
            {
                out_config.freq_interval_ms = detail::parse_positive_u32(need_value(arg), arg);
            }
            else if (arg == "--switch-delay-ms")
            {
                out_config.drone_switch_delay_ms = detail::parse_int<uint32_t>(need_value(arg), arg);
            }
            else if (arg == "--gs-switch-delay-ms")
            {
                out_config.gs_switch_delay_ms = detail::parse_int<uint32_t>(need_value(arg), arg);
            }
            else if (arg == "--auto-timeout-ms")
            {
                out_config.auto_timeout_ms = detail::parse_positive_u32(need_value(arg), arg);
            }
            else if (arg == "--rssi-red")
            {
                out_config.rssi_red_dbm = detail::parse_i32(need_value(arg), arg);
            }
            else if (arg == "--snr-red")
            {
                out_config.snr_red_db = detail::parse_i32(need_value(arg), arg);
            }
            else if (arg == "--stats-host")
            {
                const std::string_view val = need_value(arg);
                out_config.stats_host.assign(val.data(), val.size());
            }
            else if (arg == "--stats-port")
            {
                out_config.stats_port = detail::parse_port(need_value(arg), arg);
                if (out_config.stats_port == 0)
                {
                    throw std::invalid_argument("Stats port must be > 0");
                }
            }
            else if (arg == "--dry-run-freq")
            {
                out_config.dry_run_freq = true;
            }
            else if (arg == "--verbose")
            {
                out_config.verbose = true;
            }
            else
            {
                throw std::invalid_argument(detail::build_msg("Unknown argument: ", arg));
            }
        }

        if (!mode_set)
        {
            throw std::invalid_argument("Missing required parameter --mode <gs|drone>");
        }

        if (out_config.test_freq && out_config.auto_freq)
        {
            throw std::invalid_argument("Options --test-freq and --auto-freq are mutually exclusive");
        }

        if (out_config.role == AppRole::Drone)
        {
            if (!local_port_set)
            {
                out_config.local_port = 14550;
            }
            if (!sys_id_set)
            {
                out_config.sys_id = 1;
            }
        }
        else
        {
            if (!local_port_set)
            {
                out_config.local_port = 0;
            }
            if (!sys_id_set)
            {
                out_config.sys_id = 255;
            }
        }

        return true;
    }

}  // namespace wfb_ts::cli
