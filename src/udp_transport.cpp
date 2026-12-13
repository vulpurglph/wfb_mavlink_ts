#include "udp_transport.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <charconv>
#include <cstring>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace wfb_ts::net
{

    std::string_view UdpEndpoint::format_to(char* buf, size_t buf_size) const noexcept
    {
        if (buf == nullptr || buf_size == 0)
        {
            return {};
        }

        if (addr.ss_family != AF_INET)
        {
            constexpr std::string_view kUnknown = "unknown";
            if (buf_size < kUnknown.size())
            {
                return {};
            }
            std::memcpy(buf, kUnknown.data(), kUnknown.size());
            return std::string_view(buf, kUnknown.size());
        }

        const auto* sin = reinterpret_cast<const sockaddr_in*>(&addr);
        char ip_buf[INET_ADDRSTRLEN] = { 0 };
        if (::inet_ntop(AF_INET, &sin->sin_addr, ip_buf, sizeof(ip_buf)) == nullptr)
        {
            constexpr std::string_view kInvalid = "invalid";
            if (buf_size < kInvalid.size())
            {
                return {};
            }
            std::memcpy(buf, kInvalid.data(), kInvalid.size());
            return std::string_view(buf, kInvalid.size());
        }

        const std::string_view ip_sv(ip_buf);
        if (buf_size <= ip_sv.size() + 1)
        {
            return {};
        }

        std::memcpy(buf, ip_sv.data(), ip_sv.size());
        char* ptr = buf + ip_sv.size();
        *ptr++ = ':';

        const uint16_t port = ntohs(sin->sin_port);
        const auto res = std::to_chars(ptr, buf + buf_size, port);
        if (res.ec != std::errc{})
        {
            return {};
        }

        return std::string_view(buf, static_cast<size_t>(res.ptr - buf));
    }

    std::string UdpEndpoint::to_string() const
    {
        char buf[32];
        return std::string(format_to(buf, sizeof(buf)));
    }

    UdpTransport::~UdpTransport()
    {
        close_socket();
    }

    UdpTransport::UdpTransport(UdpTransport&& other) noexcept
        : socket_fd_(other.socket_fd_)
    {
        other.socket_fd_ = -1;
    }

    UdpTransport& UdpTransport::operator=(UdpTransport&& other) noexcept
    {
        if (this != &other)
        {
            close_socket();
            socket_fd_ = other.socket_fd_;
            other.socket_fd_ = -1;
        }
        return *this;
    }

    void UdpTransport::close_socket() noexcept
    {
        if (socket_fd_ >= 0)
        {
            ::close(socket_fd_);
            socket_fd_ = -1;
        }
    }

    void UdpTransport::open_and_bind(std::string_view host, uint16_t port)
    {
        close_socket();

        socket_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (socket_fd_ < 0)
        {
            throw std::runtime_error(std::string("socket() failed: ") + std::strerror(errno));
        }

        int reuse = 1;
        if (::setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0)
        {
            int saved = errno;
            close_socket();
            throw std::runtime_error(std::string("setsockopt(SO_REUSEADDR) failed: ") + std::strerror(saved));
        }

        UdpEndpoint local = make_endpoint(host, port);
        if (::bind(socket_fd_, reinterpret_cast<const sockaddr*>(&local.addr), local.len) < 0)
        {
            int saved = errno;
            close_socket();
            std::string msg = "bind(";
            msg.append(host);
            msg.push_back(':');
            msg.append(std::to_string(port));
            msg.append(") failed: ");
            msg.append(std::strerror(saved));
            throw std::runtime_error(msg);
        }
    }

    UdpEndpoint UdpTransport::make_endpoint(std::string_view host, uint16_t port)
    {
        if (host.empty() || host.size() >= INET_ADDRSTRLEN)
        {
            std::string msg = "Invalid IPv4 address: ";
            msg.append(host);
            throw std::invalid_argument(msg);
        }

        char ip_buf[INET_ADDRSTRLEN]{};
        std::memcpy(ip_buf, host.data(), host.size());
        ip_buf[host.size()] = '\0';

        UdpEndpoint ep;
        std::memset(&ep.addr, 0, sizeof(ep.addr));
        auto* sin = reinterpret_cast<sockaddr_in*>(&ep.addr);
        sin->sin_family = AF_INET;
        sin->sin_port = htons(port);

        if (::inet_pton(AF_INET, ip_buf, &sin->sin_addr) != 1)
        {
            std::string msg = "Invalid IPv4 address: ";
            msg.append(host);
            throw std::invalid_argument(msg);
        }

        ep.len = sizeof(sockaddr_in);
        return ep;
    }

    bool UdpTransport::send_to(
        const uint8_t* data,
        size_t size,
        const UdpEndpoint& dst,
        std::string& err_out) const
    {
        if (socket_fd_ < 0)
        {
            err_out = "Socket is not open";
            return false;
        }

        ssize_t sent = ::sendto(
            socket_fd_,
            data,
            size,
            0,
            reinterpret_cast<const sockaddr*>(&dst.addr),
            dst.len);

        if (sent < 0)
        {
            err_out = std::strerror(errno);
            return false;
        }
        if (static_cast<size_t>(sent) != size)
        {
            err_out = "Incomplete UDP packet sent";
            return false;
        }
        return true;
    }

    ssize_t UdpTransport::recv_from(
        uint8_t* buf,
        size_t max_len,
        UdpEndpoint& src_out,
        int timeout_ms) const
    {
        if (socket_fd_ < 0)
        {
            return -1;
        }

        pollfd pfd{};
        pfd.fd = socket_fd_;
        pfd.events = POLLIN;
        pfd.revents = 0;

        int rc = ::poll(&pfd, 1, timeout_ms);
        if (rc < 0)
        {
            if (errno == EINTR)
            {
                return 0;
            }
            throw std::runtime_error(std::string("poll() failed: ") + std::strerror(errno));
        }
        if (rc == 0)
        {
            return 0;
        }

        if ((pfd.revents & POLLIN) == 0)
        {
            return 0;
        }

        std::memset(&src_out.addr, 0, sizeof(src_out.addr));
        src_out.len = sizeof(src_out.addr);

        ssize_t n = ::recvfrom(
            socket_fd_,
            buf,
            max_len,
            0,
            reinterpret_cast<sockaddr*>(&src_out.addr),
            &src_out.len);

        if (n < 0)
        {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
            {
                return 0;
            }
            throw std::runtime_error(std::string("recvfrom() failed: ") + std::strerror(errno));
        }

        return n;
    }

    uint16_t UdpTransport::bound_port() const noexcept
    {
        if (socket_fd_ < 0)
        {
            return 0;
        }
        sockaddr_in sin{};
        socklen_t len = sizeof(sin);
        if (::getsockname(socket_fd_, reinterpret_cast<sockaddr*>(&sin), &len) < 0)
        {
            return 0;
        }
        return ntohs(sin.sin_port);
    }

}  // namespace wfb_ts::net