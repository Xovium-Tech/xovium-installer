#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace xovium {
// Renderer-independent simulation-time state. Geometry/pivots come from SDF.
struct VisualJoint {
    int control = 0;
    bool motor = false;
    double gain = 0, lower = 0, upper = 0, time_up = 0, time_down = 0;
    double angle = 0, velocity = 0;

    void step(const std::array<double, 4>& controls, bool armed, double dt) {
        if (!(dt > 0) || !std::isfinite(dt)) return;
        const double input = armed && control >= 0 && control < 4 && std::isfinite(controls[control])
            ? std::clamp(controls[control], motor ? 0.0 : -1.0, 1.0) : 0.0;
        const double target = gain * input;
        if (!motor) {
            angle = std::clamp(target, lower, upper);
            return;
        }
        const double tau = std::abs(target) > std::abs(velocity) ? time_up : time_down;
        const double decay = tau > 0 ? -std::expm1(-dt / tau) : 1;
        // Integrate the first-order motor response analytically, so visual
        // speed is independent of render rate and physics substep size.
        const double travel = tau > 0 ? target * dt + (velocity - target) * tau * decay : target * dt;
        velocity += (target - velocity) * decay;
        angle = std::remainder(angle + travel, 6.28318530717958647692);
    }
};
}
