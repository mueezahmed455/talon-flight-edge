#include "mavlink_frame.hpp"

#include <stdexcept>

namespace talon {

// X.25 CRC-16 (CRC-16/MCRF4XX): init 0xFFFF, reflected poly 0x8408 (0x1021), no final XOR.
uint16_t crc16_mcrf4xx_accumulate(uint8_t byte, uint16_t crc) noexcept {
    crc ^= byte;
    for (int i = 0; i < 8; ++i) {
        if ((crc & 1u) != 0u) {
            crc = static_cast<uint16_t>((crc >> 1u) ^ 0x8408u);
        } else {
            crc = static_cast<uint16_t>(crc >> 1u);
        }
    }
    return crc;
}

uint16_t crc16_mcrf4xx(std::span<const uint8_t> data, uint16_t init) noexcept {
    uint16_t crc = init;
    for (uint8_t byte : data) {
        crc = crc16_mcrf4xx_accumulate(byte, crc);
    }
    return crc;
}

std::vector<uint8_t> encode_frame(const MavlinkFrame& frame, uint8_t crc_extra) {
    if (frame.payload.size() > kMavlinkV2MaxPayloadLen) {
        throw std::invalid_argument("MAVLink payload exceeds 255 bytes");
    }
    if (frame.msgid > kMavlinkV2MaxMsgId) {
        throw std::invalid_argument("MAVLink message ID exceeds 24 bits");
    }

    std::vector<uint8_t> out;
    out.reserve(kMavlinkV2HeaderLen + frame.payload.size() + kMavlinkV2CrcLen);
    out.push_back(kMavlinkV2Stx);
    out.push_back(static_cast<uint8_t>(frame.payload.size()));
    out.push_back(frame.incompat_flags);
    out.push_back(frame.compat_flags);
    out.push_back(frame.seq);
    out.push_back(frame.sysid);
    out.push_back(frame.compid);
    out.push_back(static_cast<uint8_t>(frame.msgid & 0xFFu));
    out.push_back(static_cast<uint8_t>((frame.msgid >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>((frame.msgid >> 16u) & 0xFFu));
    out.insert(out.end(), frame.payload.begin(), frame.payload.end());

    // CRC covers header bytes after STX plus payload, followed by CRC_EXTRA.
    uint16_t crc = crc16_mcrf4xx(std::span<const uint8_t>(out).subspan(1));
    crc = crc16_mcrf4xx_accumulate(crc_extra, crc);
    out.push_back(static_cast<uint8_t>(crc & 0xFFu));
    out.push_back(static_cast<uint8_t>((crc >> 8u) & 0xFFu));
    return out;
}

DecodeResult decode_frame(std::span<const uint8_t> raw,
                          uint8_t crc_extra,
                          std::size_t max_payload) {
    if (raw.empty()) {
        return {.error = DecodeError::Empty};
    }
    if (raw[0] != kMavlinkV2Stx) {
        return {.error = DecodeError::BadStartByte};
    }
    if (raw.size() < kMavlinkV2HeaderLen + kMavlinkV2CrcLen) {
        return {.error = DecodeError::Truncated};
    }

    const std::size_t payload_len = raw[1];
    if (payload_len > kMavlinkV2MaxPayloadLen || payload_len > max_payload) {
        return {.error = DecodeError::OversizedPayload};
    }

    const std::size_t expected_size = kMavlinkV2HeaderLen + payload_len + kMavlinkV2CrcLen;
    if (raw.size() < expected_size) {
        return {.error = DecodeError::Truncated};
    }
    if (raw.size() > expected_size) {
        return {.error = DecodeError::OversizedPayload};
    }

    const auto crc_region = raw.subspan(1, (kMavlinkV2HeaderLen - 1) + payload_len);
    uint16_t expected_crc = crc16_mcrf4xx(crc_region);
    expected_crc = crc16_mcrf4xx_accumulate(crc_extra, expected_crc);

    const std::size_t crc_offset = kMavlinkV2HeaderLen + payload_len;
    const auto received_crc = static_cast<uint16_t>(
        raw[crc_offset] | (static_cast<uint16_t>(raw[crc_offset + 1]) << 8u));
    if (received_crc != expected_crc) {
        return {.error = DecodeError::CrcMismatch};
    }

    MavlinkFrame frame{};
    frame.incompat_flags = raw[2];
    frame.compat_flags = raw[3];
    frame.seq = raw[4];
    frame.sysid = raw[5];
    frame.compid = raw[6];
    frame.msgid = static_cast<uint32_t>(raw[7]) |
                  (static_cast<uint32_t>(raw[8]) << 8u) |
                  (static_cast<uint32_t>(raw[9]) << 16u);
    frame.payload.assign(raw.begin() + static_cast<std::ptrdiff_t>(kMavlinkV2HeaderLen),
                         raw.begin() + static_cast<std::ptrdiff_t>(crc_offset));
    return {.frame = std::move(frame), .error = DecodeError::None};
}

const char* to_string(DecodeError err) noexcept {
    switch (err) {
        case DecodeError::None:
            return "NONE";
        case DecodeError::Empty:
            return "EMPTY";
        case DecodeError::BadStartByte:
            return "BAD_START_BYTE";
        case DecodeError::Truncated:
            return "TRUNCATED";
        case DecodeError::OversizedPayload:
            return "OVERSIZED_PAYLOAD";
        case DecodeError::CrcMismatch:
            return "CRC_MISMATCH";
    }
    return "UNKNOWN";
}

}  // namespace talon
