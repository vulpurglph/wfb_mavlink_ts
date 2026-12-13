#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace wfb_ts::mavlink
{

    struct TimesyncMessage
    {
        int64_t tc1 = 0;
        int64_t ts1 = 0;
        uint8_t seq = 0;
        uint8_t sysid = 0;
        uint8_t compid = 0;
    };

    struct DecodeResult
    {
        std::vector<TimesyncMessage> timesync_frames;
        size_t other_valid_frames = 0;
        size_t crc_errors = 0;
    };

    class MavlinkCodec
    {
    public:
        static constexpr uint8_t MAVLINK_V1_STX = 0xFE;
        static constexpr uint8_t MAVLINK_V2_STX = 0xFD;
        static constexpr uint32_t MSG_ID_TIMESYNC = 111;
        static constexpr uint8_t TIMESYNC_PAYLOAD_LEN = 16;
        static constexpr uint8_t TIMESYNC_CRC_EXTRA = 34;
        static constexpr size_t TIMESYNC_V1_FRAME_LEN = 6 + TIMESYNC_PAYLOAD_LEN + 2;

        static std::array<uint8_t, TIMESYNC_V1_FRAME_LEN> encode_timesync_v1(
            uint8_t seq,
            uint8_t sysid,
            uint8_t compid,
            int64_t tc1,
            int64_t ts1) noexcept;

        static void decode_buffer(const uint8_t* data, size_t size, DecodeResult& out);

    private:
        static void crc_accumulate(uint8_t byte, uint16_t& crc) noexcept;
        static uint16_t crc_calculate(const uint8_t* data, size_t len, uint8_t crc_extra) noexcept;
        static void write_i64_le(uint8_t* dst, int64_t val) noexcept;
        static int64_t read_i64_le(const uint8_t* src) noexcept;
    };

}  // namespace wfb_ts::mavlink