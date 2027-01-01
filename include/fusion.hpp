#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace talon {

struct Attitude {
    double roll_rad = 0.0;
    double pitch_rad = 0.0;
};

struct ImuSample {
    double gx_rad_s = 0.0;
    double gy_rad_s = 0.0;
    double gz_rad_s = 0.0;
    double ax = 0.0;
    double ay = 0.0;
    double az = 0.0;
};

class ComplementaryFilter {
public:
    explicit ComplementaryFilter(double alpha = 0.98) {
        if (!std::isfinite(alpha)) {
            throw std::invalid_argument("alpha must be finite");
        }
        alpha_ = std::clamp(alpha, 0.0, 1.0);
    }

    bool update(const ImuSample& s, double dt_s) noexcept {
        if (!std::isfinite(dt_s) || dt_s <= 0.0) {
            return false;
        }
        if (!std::isfinite(s.gx_rad_s) || !std::isfinite(s.gy_rad_s) ||
            !std::isfinite(s.gz_rad_s) || !std::isfinite(s.ax) ||
            !std::isfinite(s.ay) || !std::isfinite(s.az)) {
            return false;
        }

        const double accel_norm_sq = s.ax * s.ax + s.ay * s.ay + s.az * s.az;
        if (accel_norm_sq < 1e-12) {
            return false;
        }

        const double accel_roll = std::atan2(s.ay, s.az);
        const double accel_pitch = std::atan2(-s.ax, std::hypot(s.ay, s.az));

        const double gyro_roll = state_.roll_rad + s.gx_rad_s * dt_s;
        const double gyro_pitch = state_.pitch_rad + s.gy_rad_s * dt_s;

        // Shortest-arc blend prevents discontinuities at the +/-pi roll wrap.
        const double blended_roll =
            gyro_roll + (1.0 - alpha_) * wrap_pi(accel_roll - gyro_roll);
        const double blended_pitch = alpha_ * gyro_pitch + (1.0 - alpha_) * accel_pitch;

        state_.roll_rad = wrap_pi(blended_roll);
        state_.pitch_rad = std::clamp(blended_pitch, -0.5 * std::numbers::pi, 0.5 * std::numbers::pi);
        return true;
    }

    [[nodiscard]] Attitude attitude() const noexcept { return state_; }
    [[nodiscard]] double alpha() const noexcept { return alpha_; }
    void reset(Attitude init = {}) noexcept { state_ = init; }

private:
    static double wrap_pi(double angle) noexcept {
        return std::remainder(angle, 2.0 * std::numbers::pi);
    }

    double alpha_ = 0.98;
    Attitude state_{};
};

}  // namespace talon
