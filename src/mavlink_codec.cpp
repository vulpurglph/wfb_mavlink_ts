#include "mavlink_codec.hpp"

#include <cstring>

namespace wfb_ts::mavlink
{
    namespace protocol
    {

        constexpr uint16_t X25_INIT_CRC = 0xFFFF;
        constexpr uint8_t V1_HEADER_LEN = 6;
        constexpr uint8_t V2_HEADER_LEN = 10;
        constexpr uint8_t V2_IFLAG_SIGNED = 0x01;
        constexpr size_t V2_SIGNATURE_LEN = 13;

    }  // namespace protocol

    void MavlinkCodec::crc_accumulate(uint8_t byte, uint16_t& crc) noexcept
    {
        uint8_t tmp = static_cast<uint8_t>(byte ^ static_cast<uint8_t>(crc & 0xFF));
        tmp = static_cast<uint8_t>(tmp ^ static_cast<uint8_t>(tmp << 4));
        crc = static_cast<uint16_t>(
            (crc >> 8) ^
            (static_cast<uint16_t>(tmp) << 8) ^
            (static_cast<uint16_t>(tmp) << 3) ^
            (static_cast<uint16_t>(tmp) >> 4));
    }

    uint16_t MavlinkCodec::crc_calculate(const uint8_t* data, size_t len, uint8_t crc_extra) noexcept
    {
        uint16_t crc = protocol::X25_INIT_CRC;
        for (size_t i = 0; i < len; ++i)
        {
            crc_accumulate(data[i], crc);
        }
        crc_accumulate(crc_extra, crc);
        return crc;
    }

    void MavlinkCodec::write_i64_le(uint8_t* dst, int64_t val) noexcept
    {
        uint64_t uval = 0;
        std::memcpy(&uval, &val, sizeof(uval));
        for (size_t i = 0; i < 8; ++i)
        {
            dst[i] = static_cast<uint8_t>((uval >> (i * 8)) & 0xFF);
        }
    }

    int64_t MavlinkCodec::read_i64_le(const uint8_t* src) noexcept
    {
        uint64_t uval = 0;
        for (size_t i = 0; i < 8; ++i)
        {
            uval |= (static_cast<uint64_t>(src[i]) << (i * 8));
        }
        int64_t val = 0;
        std::memcpy(&val, &uval, sizeof(val));
        return val;
    }

    std::array<uint8_t, MavlinkCodec::TIMESYNC_V1_FRAME_LEN> MavlinkCodec::encode_timesync_v1(
        uint8_t seq,
        uint8_t sysid,
        uint8_t compid,
        int64_t tc1,
        int64_t ts1) noexcept
    {
        std::array<uint8_t, TIMESYNC_V1_FRAME_LEN> frame{};

        frame[0] = MAVLINK_V1_STX;
        frame[1] = TIMESYNC_PAYLOAD_LEN;
        frame[2] = seq;
        frame[3] = sysid;
        frame[4] = compid;
        frame[5] = static_cast<uint8_t>(MSG_ID_TIMESYNC);

        write_i64_le(&frame[6], tc1);
        write_i64_le(&frame[14], ts1);

        const uint16_t crc = crc_calculate(&frame[1], 5 + TIMESYNC_PAYLOAD_LEN, TIMESYNC_CRC_EXTRA);
        frame[22] = static_cast<uint8_t>(crc & 0xFF);
        frame[23] = static_cast<uint8_t>((crc >> 8) & 0xFF);

        return frame;
    }

    void MavlinkCodec::decode_buffer(const uint8_t* data, size_t size, DecodeResult& out)
    {
        out.timesync_frames.clear();
        out.other_valid_frames = 0;
        out.crc_errors = 0;

        size_t offset = 0;
        while (offset < size)
        {
            const uint8_t stx = data[offset];

            if (stx == MAVLINK_V1_STX)
            {
                if (offset + protocol::V1_HEADER_LEN + 2 > size)
                {
                    break;
                }
                const uint8_t payload_len = data[offset + 1];
                const size_t total_len = protocol::V1_HEADER_LEN + static_cast<size_t>(payload_len) + 2;
                if (offset + total_len > size)
                {
                    break;
                }

                const uint8_t seq = data[offset + 2];
                const uint8_t sysid = data[offset + 3];
                const uint8_t compid = data[offset + 4];
                const uint8_t msgid = data[offset + 5];

                if (msgid == MSG_ID_TIMESYNC)
                {
                    if (payload_len == TIMESYNC_PAYLOAD_LEN)
                    {
                        const uint16_t expected_crc = crc_calculate(
                            &data[offset + 1], 5 + payload_len, TIMESYNC_CRC_EXTRA);
                        const uint16_t packet_crc = static_cast<uint16_t>(
                            data[offset + protocol::V1_HEADER_LEN + payload_len] |
                            (static_cast<uint16_t>(data[offset + protocol::V1_HEADER_LEN + payload_len + 1]) << 8));

                        if (expected_crc == packet_crc)
                        {
                            TimesyncMessage msg;
                            msg.tc1 = read_i64_le(&data[offset + 6]);
                            msg.ts1 = read_i64_le(&data[offset + 14]);
                            msg.seq = seq;
                            msg.sysid = sysid;
                            msg.compid = compid;
                            out.timesync_frames.push_back(msg);
                        }
                        else
                        {
                            ++out.crc_errors;
                        }
                    }
                }
                else
                {
                    ++out.other_valid_frames;
                }

                offset += total_len;
            }
            else if (stx == MAVLINK_V2_STX)
            {
                if (offset + protocol::V2_HEADER_LEN + 2 > size)
                {
                    break;
                }
                const uint8_t payload_len = data[offset + 1];
                const uint8_t incompat = data[offset + 2];
                const size_t sig_len = (incompat & protocol::V2_IFLAG_SIGNED) ? protocol::V2_SIGNATURE_LEN : 0;
                const size_t total_len = protocol::V2_HEADER_LEN + static_cast<size_t>(payload_len) + 2 + sig_len;
                if (offset + total_len > size)
                {
                    break;
                }

                const uint8_t seq = data[offset + 4];
                const uint8_t sysid = data[offset + 5];
                const uint8_t compid = data[offset + 6];
                const uint32_t msgid =
                    static_cast<uint32_t>(data[offset + 7]) |
                    (static_cast<uint32_t>(data[offset + 8]) << 8) |
                    (static_cast<uint32_t>(data[offset + 9]) << 16);

                if (msgid == MSG_ID_TIMESYNC)
                {
                    if (payload_len <= TIMESYNC_PAYLOAD_LEN)
                    {
                        const uint16_t expected_crc = crc_calculate(
                            &data[offset + 1], 9 + payload_len, TIMESYNC_CRC_EXTRA);
                        const uint16_t packet_crc = static_cast<uint16_t>(
                            data[offset + protocol::V2_HEADER_LEN + payload_len] |
                            (static_cast<uint16_t>(data[offset + protocol::V2_HEADER_LEN + payload_len + 1]) << 8));

                        if (expected_crc == packet_crc)
                        {
                            uint8_t padded[TIMESYNC_PAYLOAD_LEN] = { 0 };
                            std::memcpy(padded, &data[offset + protocol::V2_HEADER_LEN], payload_len);

                            TimesyncMessage msg;
                            msg.tc1 = read_i64_le(&padded[0]);
                            msg.ts1 = read_i64_le(&padded[8]);
                            msg.seq = seq;
                            msg.sysid = sysid;
                            msg.compid = compid;
                            out.timesync_frames.push_back(msg);
                        }
                        else
                        {
                            ++out.crc_errors;
                        }
                    }
                }
                else
                {
                    ++out.other_valid_frames;
                }

                offset += total_len;
            }
            else
            {
                ++offset;
            }
        }
    }

}  // namespace wfb_ts::mavlink