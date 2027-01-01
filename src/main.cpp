#include "fusion.hpp"
#include "mavlink_frame.hpp"
#include "safety.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <vector>

namespace {

std::vector<uint8_t> pack_attitude_payload(uint32_t time_ms, float roll, float pitch) {
    std::vector<uint8_t> p(28, 0);
    std::memcpy(p.data() + 0, &time_ms, sizeof(time_ms));
    std::memcpy(p.data() + 4, &roll, sizeof(roll));
    std::memcpy(p.data() + 8, &pitch, sizeof(pitch));
    return p;
}

void log_transition(double t,
                    talon::FlightState prev,
                    talon::FlightState next,
                    talon::SafetyReason reason) {
    if (prev != next) {
        std::cout << "[t=" << std::fixed << std::setprecision(1) << t << "s] "
                  << talon::to_string(prev) << " -> " << talon::to_string(next)
                  << " (" << talon::to_string(reason) << ")\n";
    }
}

}  // namespace

int main() {
    using namespace talon;

    SafetyConfig cfg{
        .heartbeat_timeout_s = 1.5,
        .low_battery_pct = 20.0,
        .geofence = {
            .polygon = {{37.400, -122.100}, {37.400, -122.090}, {37.410, -122.090}, {37.410, -122.100}},
            .max_altitude_m = 120.0,
        },
    };
    SafetySupervisor safety(cfg);
    ComplementaryFilter filter(0.95);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "talon-flight-edge host simulation\n";

    // Run 50 ticks of attitude fusion under a 15 deg roll tilt.
    const double target_roll = 15.0 * std::numbers::pi / 180.0;
    const ImuSample sample{
        .gx_rad_s = 0.0,
        .gy_rad_s = 0.0,
        .gz_rad_s = 0.0,
        .ax = 0.0,
        .ay = std::sin(target_roll),
        .az = std::cos(target_roll),
    };
    for (int i = 0; i < 50; ++i) {
        filter.update(sample, 0.02);
    }
    const Attitude att = filter.attitude();
    std::cout << "attitude roll=" << (att.roll_rad * 180.0 / std::numbers::pi)
              << "deg pitch=" << (att.pitch_rad * 180.0 / std::numbers::pi) << "deg\n";

    // Encode and decode MAVLink v2 HEARTBEAT and ATTITUDE frames.
    const auto hb_wire = encode_frame(
        {.seq = 1, .sysid = 1, .compid = 1, .msgid = kMsgIdHeartbeat, .payload = {0, 0, 0, 0, 2, 3, 81, 4, 3}},
        kCrcExtraHeartbeat);
    const auto hb_rx = decode_frame(hb_wire, kCrcExtraHeartbeat);
    const auto att_wire = encode_frame(
        {.seq = 2,
         .sysid = 1,
         .compid = 1,
         .msgid = kMsgIdAttitude,
         .payload = pack_attitude_payload(1000u, static_cast<float>(att.roll_rad), static_cast<float>(att.pitch_rad))},
        kCrcExtraAttitude);
    const auto att_rx = decode_frame(att_wire, kCrcExtraAttitude);
    std::cout << "mavlink heartbeat=" << (hb_rx.ok() ? "OK" : to_string(hb_rx.error))
              << " bytes=" << hb_wire.size()
              << " attitude=" << (att_rx.ok() ? "OK" : to_string(att_rx.error))
              << " bytes=" << att_wire.size() << "\n";

    // Scenario 1: arm, receive heartbeat, inject link timeout -> RTL -> landed -> reset.
    FlightState prev = safety.state();
    safety.arm(0.0);
    log_transition(0.0, prev, safety.state(), safety.reason());

    TelemetrySnapshot inside{.pos = {37.405, -122.095}, .altitude_m = 45.0, .battery_pct = 85.0};
    for (double t = 0.5; t <= 3.0; t += 0.5) {
        if (t <= 1.0) {
            safety.on_heartbeat(t);
            const auto frame = encode_frame(
                {.seq = static_cast<uint8_t>(t * 2), .msgid = kMsgIdHeartbeat, .payload = {0, 0, 0, 0, 2, 3, 0, 0, 3}},
                kCrcExtraHeartbeat);
            if (!decode_frame(frame, kCrcExtraHeartbeat).ok()) {
                std::cerr << "heartbeat decode failed\n";
                return 1;
            }
        }
        prev = safety.state();
        const FlightState next = safety.tick(t, inside);
        log_transition(t, prev, next, safety.reason());
    }
    prev = safety.state();
    safety.mark_landed();
    log_transition(3.5, prev, safety.state(), safety.reason());
    prev = safety.state();
    safety.reset();
    log_transition(4.0, prev, safety.state(), safety.reason());

    // Scenario 2: re-arm, exit geofence -> RTL -> landed -> reset.
    prev = safety.state();
    safety.arm(5.0);
    log_transition(5.0, prev, safety.state(), safety.reason());

    TelemetrySnapshot outside{.pos = {37.415, -122.095}, .altitude_m = 45.0, .battery_pct = 80.0};
    safety.on_heartbeat(5.5);
    prev = safety.state();
    log_transition(5.5, prev, safety.tick(5.5, outside), safety.reason());
    prev = safety.state();
    safety.mark_landed();
    log_transition(6.0, prev, safety.state(), safety.reason());
    prev = safety.state();
    safety.reset();
    log_transition(6.5, prev, safety.state(), safety.reason());

    return 0;
}
