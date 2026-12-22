// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cmath>
#include <cstdlib>

namespace xovium {

// One instance per simulated aircraft. Match the Gazebo Cessna's 50 N
// on a 1.5 kg body, scaling for the different native airframe masses.
class Catapult {
public:
    static bool requested() {
        const char* value = std::getenv("XOVIUM_CATAPULT");
        return value && value[0] == '1' && value[1] == '\0';
    }

    explicit Catapult(bool enabled = requested()) : enabled_(enabled) {}
    bool enabled() const { return enabled_; }

    // Fraction of this physics step under thrust. A disarm after the first
    // active step consumes the shot, even if the aircraft arms again.
    double step(bool armed, double dt) {
        if (!enabled_ || remaining_ <= 0.0) return 0.0;
        if (!armed) {
            if (remaining_ < duration) remaining_ = 0.0;
            return 0.0;
        }
        if (!(dt > 0.0) || !std::isfinite(dt)) return 0.0;
        const double active = dt < remaining_ ? dt : remaining_;
        remaining_ -= active;
        return active / dt;
    }

    // Body forward in newtons. Up is twice forward (negative Z in FRD).
    double forward(bool armed, double dt, double mass_kg) {
        return step(armed, dt) * (50.0 / 1.5) * mass_kg / std::sqrt(5.0);
    }

private:
    static constexpr double duration = 0.5;
    bool enabled_;
    double remaining_ = duration;
};

} // namespace xovium
