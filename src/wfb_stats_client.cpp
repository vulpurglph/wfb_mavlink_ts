#include "wfb_stats_client.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace wfb_ts::telemetry
{
    namespace json_parser
    {

        constexpr size_t MAX_LINE_BUFFER_BYTES = 65536;
        constexpr int MAX_JSON_DEPTH = 32;
        constexpr auto RECONNECT_INTERVAL = std::chrono::seconds(1);

        struct Cursor
        {
            const char* p = nullptr;
            const char* end = nullptr;
        };

        static void skip_ws(Cursor& c) noexcept
        {
            while (c.p < c.end)
            {
                const char ch = *c.p;
                if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n')
                {
                    ++c.p;
                }
                else
                {
                    break;
                }
            }
        }

        static bool consume_char(Cursor& c, char expected) noexcept
        {
            skip_ws(c);
            if (c.p < c.end && *c.p == expected)
            {
                ++c.p;
                return true;
            }
            return false;
        }

        static bool parse_string(Cursor& c, std::string* out)
        {
            skip_ws(c);
            if (c.p >= c.end || *c.p != '"')
            {
                return false;
            }
            ++c.p;

            if (out != nullptr)
            {
                out->clear();
            }

            while (c.p < c.end)
            {
                const char ch = *c.p++;
                if (ch == '"')
                {
                    return true;
                }
                if (ch == '\\')
                {
                    if (c.p >= c.end)
                    {
                        return false;
                    }
                    const char esc = *c.p++;
                    if (out != nullptr)
                    {
                        out->push_back(esc);
                    }
                }
                else
                {
                    if (out != nullptr)
                    {
                        out->push_back(ch);
                    }
                }
            }
            return false;
        }

        static bool parse_number(Cursor& c, double& out) noexcept
        {
            skip_ws(c);
            if (c.p >= c.end)
            {
                return false;
            }

            const char* start = c.p;
            if (*c.p == '-')
            {
                ++c.p;
            }

            bool has_digits = false;
            while (c.p < c.end && *c.p >= '0' && *c.p <= '9')
            {
                has_digits = true;
                ++c.p;
            }
            if (!has_digits)
            {
                return false;
            }

            if (c.p < c.end && *c.p == '.')
            {
                ++c.p;
                bool frac_digits = false;
                while (c.p < c.end && *c.p >= '0' && *c.p <= '9')
                {
                    frac_digits = true;
                    ++c.p;
                }
                if (!frac_digits)
                {
                    return false;
                }
            }

            if (c.p < c.end && (*c.p == 'e' || *c.p == 'E'))
            {
                ++c.p;
                if (c.p < c.end && (*c.p == '+' || *c.p == '-'))
                {
                    ++c.p;
                }
                bool exp_digits = false;
                while (c.p < c.end && *c.p >= '0' && *c.p <= '9')
                {
                    exp_digits = true;
                    ++c.p;
                }
                if (!exp_digits)
                {
                    return false;
                }
            }

            const size_t len = static_cast<size_t>(c.p - start);
            char buf[64]{};
            if (len >= sizeof(buf))
            {
                return false;
            }
            std::memcpy(buf, start, len);
            buf[len] = '\0';

            char* end_ptr = nullptr;
            out = std::strtod(buf, &end_ptr);
            return end_ptr == buf + len;
        }

        static bool parse_literal(Cursor& c, std::string_view lit) noexcept
        {
            skip_ws(c);
            const size_t rem = static_cast<size_t>(c.end - c.p);
            if (rem < lit.size())
            {
                return false;
            }
            if (std::string_view(c.p, lit.size()) == lit)
            {
                c.p += lit.size();
                return true;
            }
            return false;
        }

        static bool skip_value(Cursor& c, int depth)
        {
            if (depth > MAX_JSON_DEPTH)
            {
                return false;
            }

            skip_ws(c);
            if (c.p >= c.end)
            {
                return false;
            }

            const char ch = *c.p;
            if (ch == '"')
            {
                return parse_string(c, nullptr);
            }
            if (ch == '{')
            {
                ++c.p;
                if (consume_char(c, '}'))
                {
                    return true;
                }
                while (true)
                {
                    if (!parse_string(c, nullptr) || !consume_char(c, ':') || !skip_value(c, depth + 1))
                    {
                        return false;
                    }
                    if (consume_char(c, '}'))
                    {
                        return true;
                    }
                    if (!consume_char(c, ','))
                    {
                        return false;
                    }
                }
            }
            if (ch == '[')
            {
                ++c.p;
                if (consume_char(c, ']'))
                {
                    return true;
                }
                while (true)
                {
                    if (!skip_value(c, depth + 1))
                    {
                        return false;
                    }
                    if (consume_char(c, ']'))
                    {
                        return true;
                    }
                    if (!consume_char(c, ','))
                    {
                        return false;
                    }
                }
            }
            if (ch == 't')
            {
                return parse_literal(c, "true");
            }
            if (ch == 'f')
            {
                return parse_literal(c, "false");
            }
            if (ch == 'n')
            {
                return parse_literal(c, "null");
            }

            double unused = 0.0;
            return parse_number(c, unused);
        }

        static bool parse_ant_object(
            Cursor& c,
            uint16_t& freq_out,
            double& rssi_out,
            bool& has_rssi_out,
            double& snr_out,
            bool& has_snr_out)
        {
            if (!consume_char(c, '{'))
            {
                return false;
            }
            if (consume_char(c, '}'))
            {
                return true;
            }

            std::string key;
            while (true)
            {
                if (!parse_string(c, &key) || !consume_char(c, ':'))
                {
                    return false;
                }

                if (key == "freq")
                {
                    double val = 0.0;
                    if (!parse_number(c, val))
                    {
                        return false;
                    }
                    if (val > 0.0 && val <= 65535.0)
                    {
                        freq_out = static_cast<uint16_t>(val);
                    }
                }
                else if (key == "rssi_avg")
                {
                    if (!parse_number(c, rssi_out))
                    {
                        return false;
                    }
                    has_rssi_out = true;
                }
                else if (key == "snr_avg")
                {
                    if (!parse_number(c, snr_out))
                    {
                        return false;
                    }
                    has_snr_out = true;
                }
                else
                {
                    if (!skip_value(c, 2))
                    {
                        return false;
                    }
                }

                if (consume_char(c, '}'))
                {
                    return true;
                }
                if (!consume_char(c, ','))
                {
                    return false;
                }
            }
        }

    }  // namespace json_parser

    WfbStatsClient::WfbStatsClient(std::string_view host, uint16_t port)
        : host_(host)
        , port_(port)
    {
        rx_buffer_.reserve(4096);
    }

    WfbStatsClient::~WfbStatsClient()
    {
        if (socket_fd_ >= 0)
        {
            ::close(socket_fd_);
            socket_fd_ = -1;
        }
    }

    int WfbStatsClient::fd() const noexcept
    {
        return socket_fd_;
    }

    short WfbStatsClient::poll_events() const noexcept
    {
        if (socket_fd_ < 0)
        {
            return 0;
        }
        if (connecting_)
        {
            return POLLOUT;
        }
        if (connected_)
        {
            return POLLIN;
        }
        return 0;
    }

    bool WfbStatsClient::is_connected() const noexcept
    {
        return connected_;
    }

    void WfbStatsClient::disconnect(std::chrono::steady_clock::time_point now) noexcept
    {
        if (socket_fd_ >= 0)
        {
            ::close(socket_fd_);
            socket_fd_ = -1;
        }
        connecting_ = false;
        connected_ = false;
        rx_buffer_.clear();
        next_reconnect_at_ = now + json_parser::RECONNECT_INTERVAL;
    }

    void WfbStatsClient::ensure_connected(std::chrono::steady_clock::time_point now)
    {
        if (socket_fd_ >= 0 || now < next_reconnect_at_)
        {
            return;
        }

        sockaddr_in sin{};
        sin.sin_family = AF_INET;
        sin.sin_port = htons(port_);
        if (::inet_pton(AF_INET, host_.c_str(), &sin.sin_addr) != 1)
        {
            next_reconnect_at_ = now + json_parser::RECONNECT_INTERVAL;
            return;
        }

        const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
        if (fd < 0)
        {
            next_reconnect_at_ = now + json_parser::RECONNECT_INTERVAL;
            return;
        }

        const int rc = ::connect(fd, reinterpret_cast<const sockaddr*>(&sin), sizeof(sin));
        if (rc == 0)
        {
            socket_fd_ = fd;
            connecting_ = false;
            connected_ = true;
            return;
        }

        if (errno == EINPROGRESS)
        {
            socket_fd_ = fd;
            connecting_ = true;
            connected_ = false;
            return;
        }

        ::close(fd);
        next_reconnect_at_ = now + json_parser::RECONNECT_INTERVAL;
    }

    void WfbStatsClient::handle_poll_events(
        short revents,
        std::chrono::steady_clock::time_point now,
        std::vector<LinkSignalSample>& samples_out)
    {
        if (socket_fd_ < 0)
        {
            return;
        }

        if (connecting_)
        {
            if ((revents & (POLLOUT | POLLERR | POLLHUP)) == 0)
            {
                return;
            }

            int so_err = 0;
            socklen_t len = sizeof(so_err);
            if (::getsockopt(socket_fd_, SOL_SOCKET, SO_ERROR, &so_err, &len) < 0 || so_err != 0)
            {
                disconnect(now);
                return;
            }

            connecting_ = false;
            connected_ = true;
            std::cout << "[GS][STATS] Connected to WFB-NG JSON telemetry at "
                << host_ << ":" << port_ << "\n" << std::flush;
        }

        if ((revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
        {
            disconnect(now);
            return;
        }

        if ((revents & POLLIN) == 0)
        {
            return;
        }

        char chunk[2048];
        while (true)
        {
            const ssize_t n = ::recv(socket_fd_, chunk, sizeof(chunk), 0);
            if (n > 0)
            {
                if (rx_buffer_.size() + static_cast<size_t>(n) > json_parser::MAX_LINE_BUFFER_BYTES)
                {
                    disconnect(now);
                    return;
                }
                rx_buffer_.append(chunk, static_cast<size_t>(n));
            }
            else if (n == 0)
            {
                disconnect(now);
                return;
            }
            else
            {
                if (errno == EINTR)
                {
                    continue;
                }
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    break;
                }
                disconnect(now);
                return;
            }
        }

        extract_complete_lines(samples_out);
    }

    void WfbStatsClient::extract_complete_lines(std::vector<LinkSignalSample>& samples_out)
    {
        size_t start = 0;
        while (start < rx_buffer_.size())
        {
            const size_t nl = rx_buffer_.find('\n', start);
            if (nl == std::string::npos)
            {
                break;
            }

            const std::string_view line(rx_buffer_.data() + start, nl - start);
            LinkSignalSample sample;
            if (parse_rx_json_line(line, sample))
            {
                samples_out.push_back(std::move(sample));
            }
            start = nl + 1;
        }

        if (start > 0)
        {
            rx_buffer_.erase(0, start);
        }
    }

    bool WfbStatsClient::parse_rx_json_line(std::string_view line, LinkSignalSample& sample_out)
    {
        if (line.empty())
        {
            return false;
        }

        json_parser::Cursor c{ line.data(), line.data() + line.size() };
        if (!json_parser::consume_char(c, '{'))
        {
            return false;
        }
        if (json_parser::consume_char(c, '}'))
        {
            return false;
        }

        std::string type_str;
        std::string id_str;
        uint16_t freq_mhz = 0;
        double max_rssi = -999.0;
        double max_snr = -999.0;
        bool has_rssi = false;
        bool has_snr = false;

        std::string key;
        while (true)
        {
            if (!json_parser::parse_string(c, &key) || !json_parser::consume_char(c, ':'))
            {
                return false;
            }

            if (key == "type")
            {
                if (!json_parser::parse_string(c, &type_str))
                {
                    return false;
                }
            }
            else if (key == "id")
            {
                if (!json_parser::parse_string(c, &id_str))
                {
                    return false;
                }
            }
            else if (key == "rx_ant_stats")
            {
                if (!json_parser::consume_char(c, '['))
                {
                    return false;
                }
                if (!json_parser::consume_char(c, ']'))
                {
                    while (true)
                    {
                        json_parser::skip_ws(c);
                        if (c.p < c.end && *c.p == '{')
                        {
                            uint16_t ant_freq = 0;
                            double ant_rssi = 0.0;
                            double ant_snr = 0.0;
                            bool ant_has_rssi = false;
                            bool ant_has_snr = false;

                            if (!json_parser::parse_ant_object(
                                c, ant_freq, ant_rssi, ant_has_rssi, ant_snr, ant_has_snr))
                            {
                                return false;
                            }

                            if (ant_freq > 0)
                            {
                                freq_mhz = ant_freq;
                            }
                            if (ant_has_rssi)
                            {
                                if (!has_rssi || ant_rssi > max_rssi)
                                {
                                    max_rssi = ant_rssi;
                                    has_rssi = true;
                                }
                            }
                            if (ant_has_snr)
                            {
                                if (!has_snr || ant_snr > max_snr)
                                {
                                    max_snr = ant_snr;
                                    has_snr = true;
                                }
                            }
                        }
                        else
                        {
                            if (!json_parser::skip_value(c, 2))
                            {
                                return false;
                            }
                        }

                        if (json_parser::consume_char(c, ']'))
                        {
                            break;
                        }
                        if (!json_parser::consume_char(c, ','))
                        {
                            return false;
                        }
                    }
                }
            }
            else
            {
                if (!json_parser::skip_value(c, 1))
                {
                    return false;
                }
            }

            if (json_parser::consume_char(c, '}'))
            {
                break;
            }
            if (!json_parser::consume_char(c, ','))
            {
                return false;
            }
        }

        if (type_str != "rx")
        {
            return false;
        }
        if (id_str != "mavlink rx" && id_str != "video rx")
        {
            return false;
        }
        if (!has_rssi && !has_snr)
        {
            return false;
        }

        sample_out.id = std::move(id_str);
        sample_out.freq_mhz = freq_mhz;
        sample_out.rssi_dbm = has_rssi ? max_rssi : 0.0;
        sample_out.snr_db = has_snr ? max_snr : 0.0;
        sample_out.has_rssi = has_rssi;
        sample_out.has_snr = has_snr;
        return true;
    }

}  // namespace wfb_ts::telemetry
