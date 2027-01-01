#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace talon {

inline constexpr uint8_t kMavlinkV2Stx = 0xFD;
inline constexpr std::size_t kMavlinkV2HeaderLen = 10;
inline constexpr std::size_t kMavlinkV2CrcLen = 2;
inline constexpr std::size_t kMavlinkV2MaxPayloadLen = 255;
inline constexpr uint32_t kMavlinkV2MaxMsgId = 0xFFFFFFu;

inline constexpr uint32_t kMsgIdHeartbeat = 0;
inline constexpr uint8_t kCrcExtraHeartbeat = 50;
inline constexpr uint32_t kMsgIdAttitude = 30;
inline constexpr uint8_t kCrcExtraAttitude = 39;

struct MavlinkFrame {
    uint8_t incompat_flags = 0;
    uint8_t compat_flags = 0;
    uint8_t seq = 0;
    uint8_t sysid = 1;
    uint8_t compid = 1;
    uint32_t msgid = 0;
    std::vector<uint8_t> payload;
};

enum class DecodeError {
    None,
    Empty,
    BadStartByte,
    Truncated,
    OversizedPayload,
    CrcMismatch,
};

struct DecodeResult {
    MavlinkFrame frame{};
    DecodeError error = DecodeError::None;

    [[nodiscard]] bool ok() const noexcept { return error == DecodeError::None; }
};

uint16_t crc16_mcrf4xx_accumulate(uint8_t byte, uint16_t crc) noexcept;
uint16_t crc16_mcrf4xx(std::span<const uint8_t> data, uint16_t init = 0xFFFFu) noexcept;

std::vector<uint8_t> encode_frame(const MavlinkFrame& frame, uint8_t crc_extra);
DecodeResult decode_frame(std::span<const uint8_t> raw,
                          uint8_t crc_extra,
                          std::size_t max_payload = kMavlinkV2MaxPayloadLen);

const char* to_string(DecodeError err) noexcept;

}  // namespace talon
