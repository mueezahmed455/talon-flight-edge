#include "fusion.hpp"
#include "mavlink_frame.hpp"
#include "safety.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>

using namespace talon;

static void test_crc16_known_vector() {
    const uint8_t sample[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const uint16_t crc = crc16_mcrf4xx(sample);
    assert(crc == 0x6F91u);

    const uint16_t with_extra = crc16_mcrf4xx_accumulate(kCrcExtraHeartbeat, crc);
    assert(with_extra != crc);
    std::cout << "[PASS] crc16_mcrf4xx known vector\n";
}

static void test_mavlink_roundtrip_and_rejections() {
    MavlinkFrame tx{
        .incompat_flags = 0,
        .compat_flags = 0,
        .seq = 42,
        .sysid = 7,
        .compid = 1,
        .msgid = kMsgIdHeartbeat,
        .payload = {0, 0, 0, 0, 2, 3, 81, 4, 3},
    };
    auto wire = encode_frame(tx, kCrcExtraHeartbeat);
    assert(wire.size() == kMavlinkV2HeaderLen + tx.payload.size() + kMavlinkV2CrcLen);
    assert(wire[0] == kMavlinkV2Stx);

    auto rx = decode_frame(wire, kCrcExtraHeartbeat);
    assert(rx.ok());
    assert(rx.frame.seq == tx.seq);
    assert(rx.frame.sysid == tx.sysid);
    assert(rx.frame.compid == tx.compid);
    assert(rx.frame.msgid == tx.msgid);
    assert(rx.frame.payload == tx.payload);

    // Empty input.
    assert(decode_frame({}, kCrcExtraHeartbeat).error == DecodeError::Empty);

    // Bad start byte.
    auto bad_stx = wire;
    bad_stx[0] = 0xFE;
    assert(decode_frame(bad_stx, kCrcExtraHeartbeat).error == DecodeError::BadStartByte);

    // Truncated header and payload.
    assert(decode_frame(std::span(wire).first(6), kCrcExtraHeartbeat).error == DecodeError::Truncated);
    assert(decode_frame(std::span(wire).first(wire.size() - 1), kCrcExtraHeartbeat).error == DecodeError::Truncated);

    // Oversized payload (via max_payload limit and trailing byte).
    assert(decode_frame(wire, kCrcExtraHeartbeat, 4).error == DecodeError::OversizedPayload);
    auto extra_byte = wire;
    extra_byte.push_back(0x00);
    assert(decode_frame(extra_byte, kCrcExtraHeartbeat).error == DecodeError::OversizedPayload);

    // Encode rejects >255 byte payload and >24-bit msgid.
    bool threw_payload = false;
    try {
        (void)encode_frame({.msgid = kMsgIdHeartbeat, .payload = std::vector<uint8_t>(256, 0)}, kCrcExtraHeartbeat);
    } catch (const std::invalid_argument&) {
        threw_payload = true;
    }
    assert(threw_payload);

    bool threw_msgid = false;
    try {
        (void)encode_frame({.msgid = 0x01000000u, .payload = {}}, kCrcExtraHeartbeat);
    } catch (const std::invalid_argument&) {
        threw_msgid = true;
    }
    assert(threw_msgid);

    // Bit-flip rejection in header, payload, CRC, and wrong CRC_EXTRA.
    auto flip_hdr = wire;
    flip_hdr[4] ^= 0x01u;
    assert(decode_frame(flip_hdr, kCrcExtraHeartbeat).error == DecodeError::CrcMismatch);

    auto flip_payload = wire;
    flip_payload[kMavlinkV2HeaderLen] ^= 0x80u;
    assert(decode_frame(flip_payload, kCrcExtraHeartbeat).error == DecodeError::CrcMismatch);

    auto flip_crc = wire;
    flip_crc.back() ^= 0x01u;
    assert(decode_frame(flip_crc, kCrcExtraHeartbeat).error == DecodeError::CrcMismatch);

    assert(decode_frame(wire, kCrcExtraAttitude).error == DecodeError::CrcMismatch);

    std::cout << "[PASS] mavlink roundtrip and rejections\n";
}

static void test_complementary_filter() {
    ComplementaryFilter clamped_hi(1.5);
    assert(clamped_hi.alpha() == 1.0);
    ComplementaryFilter clamped_lo(-0.2);
    assert(clamped_lo.alpha() == 0.0);

    bool threw_nan_alpha = false;
    try {
        ComplementaryFilter bad(std::numeric_limits<double>::quiet_NaN());
        (void)bad;
    } catch (const std::invalid_argument&) {
        threw_nan_alpha = true;
    }
    assert(threw_nan_alpha);

    ComplementaryFilter filter(0.90);
    const double target_roll = 20.0 * std::numbers::pi / 180.0;
    const double target_pitch = -10.0 * std::numbers::pi / 180.0;
    const ImuSample s{
        .gx_rad_s = 0.0,
        .gy_rad_s = 0.0,
        .gz_rad_s = 0.0,
        .ax = -std::sin(target_pitch),
        .ay = std::sin(target_roll) * std::cos(target_pitch),
        .az = std::cos(target_roll) * std::cos(target_pitch),
    };
    for (int i = 0; i < 100; ++i) {
        assert(filter.update(s, 0.02));
    }
    const Attitude att = filter.attitude();
    assert(std::abs(att.roll_rad - target_roll) < 0.02);
    assert(std::abs(att.pitch_rad - target_pitch) < 0.02);

    // Reject dt <= 0, NaN, Inf, and zero-magnitude accelerometer.
    const Attitude before = filter.attitude();
    assert(!filter.update(s, 0.0));
    assert(!filter.update(s, -0.01));
    assert(!filter.update(s, std::numeric_limits<double>::infinity()));
    ImuSample nan_s = s;
    nan_s.gx_rad_s = std::numeric_limits<double>::quiet_NaN();
    assert(!filter.update(nan_s, 0.02));
    ImuSample zero_accel{.gx_rad_s = 0.1, .gy_rad_s = 0.0, .gz_rad_s = 0.0, .ax = 0.0, .ay = 0.0, .az = 0.0};
    assert(!filter.update(zero_accel, 0.02));
    assert(filter.attitude().roll_rad == before.roll_rad);
    assert(filter.attitude().pitch_rad == before.pitch_rad);

    // Pure gyro step stays bounded within [-pi, pi].
    ComplementaryFilter gyro_only(1.0);
    gyro_only.reset({.roll_rad = 3.1, .pitch_rad = 0.0});
    assert(gyro_only.update({.gx_rad_s = 1.0, .gy_rad_s = 0.0, .gz_rad_s = 0.0, .ax = 0.0, .ay = 0.0, .az = 1.0}, 0.2));
    assert(gyro_only.attitude().roll_rad < 0.0);
    assert(std::abs(gyro_only.attitude().roll_rad) <= std::numbers::pi);

    std::cout << "[PASS] complementary filter convergence and guards\n";
}

static void test_geofence() {
    Geofence fence{
        .polygon = {{0.0, 0.0}, {0.0, 10.0}, {10.0, 10.0}, {10.0, 0.0}},
        .max_altitude_m = 100.0,
    };
    assert(fence.is_within({5.0, 5.0}, 0.0));
    assert(fence.is_within({5.0, 5.0}, 50.0));
    assert(fence.is_within({5.0, 5.0}, 100.0));
    assert(!fence.is_within({5.0, 5.0}, -0.1));
    assert(!fence.is_within({5.0, 5.0}, 100.1));
    assert(!fence.is_within({15.0, 5.0}, 50.0));
    assert(!fence.is_within({-1.0, 5.0}, 50.0));
    assert(!fence.is_within({std::numeric_limits<double>::quiet_NaN(), 5.0}, 50.0));

    // Degenerate or non-finite polygon fails closed.
    Geofence empty_fence{.polygon = {{0.0, 0.0}, {1.0, 1.0}}, .max_altitude_m = 100.0};
    assert(!empty_fence.is_within({0.5, 0.5}, 10.0));
    Geofence nan_fence{
        .polygon = {{0.0, 0.0}, {0.0, 10.0}, {std::numeric_limits<double>::quiet_NaN(), 10.0}},
        .max_altitude_m = 100.0,
    };
    assert(!nan_fence.is_within({5.0, 5.0}, 50.0));
    Geofence inf_fence{
        .polygon = {{0.0, 0.0}, {0.0, 10.0}, {10.0, std::numeric_limits<double>::infinity()}},
        .max_altitude_m = 100.0,
    };
    assert(!inf_fence.is_within({5.0, 5.0}, 50.0));

    std::cout << "[PASS] geofence ray-casting and altitude cap\n";
}

static void test_safety_state_machine() {
    SafetyConfig cfg{
        .heartbeat_timeout_s = 1.5,
        .low_battery_pct = 20.0,
        .geofence = {
            .polygon = {{0.0, 0.0}, {0.0, 10.0}, {10.0, 10.0}, {10.0, 0.0}},
            .max_altitude_m = 100.0,
        },
    };
    SafetySupervisor sup(cfg);
    TelemetrySnapshot ok_tel{.pos = {5.0, 5.0}, .altitude_m = 50.0, .battery_pct = 80.0};

    assert(sup.state() == FlightState::Disarmed);
    assert(!sup.reset());
    assert(sup.arm(0.0));
    assert(sup.state() == FlightState::Armed);
    assert(sup.reason() == SafetyReason::Ok);

    // Heartbeat keeps state ARMED until timeout; backwards timestamp cannot regress it.
    sup.on_heartbeat(1.0);
    sup.on_heartbeat(0.2);
    assert(sup.tick(2.4, ok_tel) == FlightState::Armed);
    assert(sup.tick(2.6, ok_tel) == FlightState::Rtl);
    assert(sup.reason() == SafetyReason::LostLink);

    // Cannot reset while airborne in RTL.
    assert(!sup.reset());

    // Low battery escalates RTL -> LAND.
    TelemetrySnapshot low_bat = ok_tel;
    low_bat.battery_pct = 15.0;
    assert(sup.tick(3.0, low_bat) == FlightState::Land);
    assert(sup.reason() == SafetyReason::LowBattery);

    // Land -> explicit operator reset -> DISARMED.
    assert(sup.mark_landed());
    assert(sup.state() == FlightState::Landed);
    assert(sup.reset());
    assert(sup.state() == FlightState::Disarmed);
    assert(sup.reason() == SafetyReason::Ok);

    // Re-arm and breach geofence -> RTL.
    assert(sup.arm(10.0));
    TelemetrySnapshot outside{.pos = {12.0, 5.0}, .altitude_m = 50.0, .battery_pct = 90.0};
    assert(sup.tick(10.5, outside) == FlightState::Rtl);
    assert(sup.reason() == SafetyReason::GeofenceBreach);

    // Altitude breach also triggers GEOFENCE_BREACH.
    assert(sup.mark_landed());
    assert(sup.reset());
    assert(sup.arm(20.0));
    TelemetrySnapshot too_high{.pos = {5.0, 5.0}, .altitude_m = 105.0, .battery_pct = 90.0};
    assert(sup.tick(20.5, too_high) == FlightState::Rtl);
    assert(sup.reason() == SafetyReason::GeofenceBreach);

    std::cout << "[PASS] safety heartbeat, geofence, battery, and reset\n";
}

int main() {
    test_crc16_known_vector();
    test_mavlink_roundtrip_and_rejections();
    test_complementary_filter();
    test_geofence();
    test_safety_state_machine();
    std::cout << "all tests passed\n";
    return 0;
}
