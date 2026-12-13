#pragma once

#include <cstddef>
#include <cstdint>
#include <netinet/in.h>
#include <string>
#include <string_view>
#include <sys/socket.h>

namespace wfb_ts::net
{

    struct UdpEndpoint
    {
        sockaddr_storage addr{};
        socklen_t len = sizeof(sockaddr_in);

        std::string_view format_to(char* buf, size_t buf_size) const noexcept;
        std::string to_string() const;
    };

    class UdpTransport
    {
    public:
        UdpTransport() = default;
        ~UdpTransport();

        UdpTransport(const UdpTransport&) = delete;
        UdpTransport& operator=(const UdpTransport&) = delete;

        UdpTransport(UdpTransport&& other) noexcept;
        UdpTransport& operator=(UdpTransport&& other) noexcept;

        void open_and_bind(std::string_view host, uint16_t port);
        static UdpEndpoint make_endpoint(std::string_view host, uint16_t port);

        bool send_to(const uint8_t* data, size_t size, const UdpEndpoint& dst, std::string& err_out) const;
        ssize_t recv_from(uint8_t* buf, size_t max_len, UdpEndpoint& src_out, int timeout_ms) const;

        uint16_t bound_port() const noexcept;
        int native_handle() const noexcept
        {
            return socket_fd_;
        }

    private:
        void close_socket() noexcept;
        int socket_fd_ = -1;
    };

}  // namespace wfb_ts::net
