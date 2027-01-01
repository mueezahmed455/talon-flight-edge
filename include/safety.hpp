#pragma once

#include <cmath>
#include <vector>

namespace talon {

struct GeoPoint {
    double lat = 0.0;
    double lon = 0.0;
};

struct Geofence {
    std::vector<GeoPoint> polygon;
    double max_altitude_m = 120.0;

    [[nodiscard]] bool contains(GeoPoint p) const noexcept {
        if (polygon.size() < 3 || !std::isfinite(p.lat) || !std::isfinite(p.lon)) {
            return false;
        }
        for (const GeoPoint& v : polygon) {
            if (!std::isfinite(v.lat) || !std::isfinite(v.lon)) {
                return false;
            }
        }
        bool inside = false;
        const std::size_t n = polygon.size();
        for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
            const GeoPoint& a = polygon[i];
            const GeoPoint& b = polygon[j];
            const bool crosses = (a.lat > p.lat) != (b.lat > p.lat);
            if (crosses) {
                const double x_intersect =
                    (b.lon - a.lon) * (p.lat - a.lat) / (b.lat - a.lat) + a.lon;
                if (p.lon < x_intersect) {
                    inside = !inside;
                }
            }
        }
        return inside;
    }

    [[nodiscard]] bool is_within(GeoPoint p, double altitude_m) const noexcept {
        return std::isfinite(altitude_m) && altitude_m >= 0.0 &&
               altitude_m <= max_altitude_m && contains(p);
    }
};

enum class FlightState {
    Disarmed,
    Armed,
    Rtl,
    Land,
    Landed,
};

enum class SafetyReason {
    Ok,
    LostLink,
    GeofenceBreach,
    LowBattery,
};

struct SafetyConfig {
    double heartbeat_timeout_s = 1.5;
    double low_battery_pct = 20.0;
    Geofence geofence{};
};

struct TelemetrySnapshot {
    GeoPoint pos{};
    double altitude_m = 0.0;
    double battery_pct = 100.0;
};

inline const char* to_string(FlightState s) noexcept {
    switch (s) {
        case FlightState::Disarmed:
            return "DISARMED";
        case FlightState::Armed:
            return "ARMED";
        case FlightState::Rtl:
            return "RTL";
        case FlightState::Land:
            return "LAND";
        case FlightState::Landed:
            return "LANDED";
    }
    return "UNKNOWN";
}

inline const char* to_string(SafetyReason r) noexcept {
    switch (r) {
        case SafetyReason::Ok:
            return "OK";
        case SafetyReason::LostLink:
            return "LOST_LINK";
        case SafetyReason::GeofenceBreach:
            return "GEOFENCE_BREACH";
        case SafetyReason::LowBattery:
            return "LOW_BATTERY";
    }
    return "UNKNOWN";
}

class SafetySupervisor {
public:
    explicit SafetySupervisor(SafetyConfig config) : config_(std::move(config)) {}

    bool arm(double now_s) noexcept {
        if (state_ != FlightState::Disarmed || !std::isfinite(now_s)) {
            return false;
        }
        state_ = FlightState::Armed;
        reason_ = SafetyReason::Ok;
        last_heartbeat_s_ = now_s;
        has_heartbeat_ = true;
        return true;
    }

    void on_heartbeat(double now_s) noexcept {
        if (!std::isfinite(now_s) || (has_heartbeat_ && now_s < last_heartbeat_s_)) {
            return;
        }
        last_heartbeat_s_ = now_s;
        has_heartbeat_ = true;
    }

    FlightState tick(double now_s, const TelemetrySnapshot& tel) noexcept {
        if (!std::isfinite(now_s) || state_ == FlightState::Disarmed ||
            state_ == FlightState::Landed) {
            return state_;
        }

        if (!std::isfinite(tel.battery_pct) || tel.battery_pct <= config_.low_battery_pct) {
            if (state_ != FlightState::Land) {
                state_ = FlightState::Land;
                reason_ = SafetyReason::LowBattery;
            }
            return state_;
        }

        if (state_ == FlightState::Armed) {
            if (!config_.geofence.is_within(tel.pos, tel.altitude_m)) {
                state_ = FlightState::Rtl;
                reason_ = SafetyReason::GeofenceBreach;
            } else if (!has_heartbeat_ ||
                       (now_s - last_heartbeat_s_) > config_.heartbeat_timeout_s) {
                state_ = FlightState::Rtl;
                reason_ = SafetyReason::LostLink;
            }
        }
        return state_;
    }

    bool mark_landed() noexcept {
        if (state_ == FlightState::Disarmed || state_ == FlightState::Landed) {
            return false;
        }
        state_ = FlightState::Landed;
        return true;
    }

    bool reset() noexcept {
        if (state_ != FlightState::Landed) {
            return false;
        }
        state_ = FlightState::Disarmed;
        reason_ = SafetyReason::Ok;
        has_heartbeat_ = false;
        last_heartbeat_s_ = 0.0;
        return true;
    }

    [[nodiscard]] FlightState state() const noexcept { return state_; }
    [[nodiscard]] SafetyReason reason() const noexcept { return reason_; }

private:
    SafetyConfig config_;
    FlightState state_ = FlightState::Disarmed;
    SafetyReason reason_ = SafetyReason::Ok;
    double last_heartbeat_s_ = 0.0;
    bool has_heartbeat_ = false;
};

}  // namespace talon
