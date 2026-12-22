#include "xovium_catapult.hpp"

#include <cassert>
#include <limits>

int main() {
    using xovium::Catapult;
    Catapult off(false);
    assert(off.forward(true, 0.1, 1.5) == 0.0);
    Catapult first(true), second(true);
    assert(first.step(false, 10.0) == 0.0);
    assert(first.step(true, 0.0) == 0.0);
    assert(first.step(true, -1.0) == 0.0);
    assert(first.step(true, std::numeric_limits<double>::quiet_NaN()) == 0.0);
    assert(first.step(true, std::numeric_limits<double>::infinity()) == 0.0);
    assert(first.step(true, 0.25) == 1.0);
    assert(first.step(true, 0.5) == 0.5);
    assert(first.step(false, 0.01) == 0.0);
    assert(first.step(true, 0.01) == 0.0);
    assert(second.step(true, 0.1) == 1.0);
    assert(second.step(false, 0.0) == 0.0);
    assert(second.step(true, 0.1) == 0.0);

    // Integrate over uneven physics steps, including the final partial step.
    const double masses[] = {0.3, 1.5, 5.4};
    const double steps[] = {0.02, 0.175, 0.15, 0.31, 1.0};
    for (double mass : masses) {
        Catapult motor(true);
        double deltaV = 0.0;
        for (double dt : steps) {
            double forward = motor.forward(true, dt, mass);
            deltaV += std::hypot(forward, 2.0 * forward) * dt / mass;
        }
        assert(std::abs(deltaV - 25.0 / 1.5) < 1e-10);
    }
}
