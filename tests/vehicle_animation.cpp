#include "vehicle_animation.hpp"
#include <cassert>
#include <limits>

int main() {
    xovium::VisualJoint left, right, elevator;
    for (auto* joint : {&left, &right, &elevator}) {
        joint->lower = -.78; joint->upper = .78; joint->gain = .7853981633974483;
    }
    left.gain *= -1;
    elevator.control = 1;
    const std::array<double, 4> input{1, -.5, .7, 1};
    for (auto* joint : {&left, &right, &elevator}) joint->step(input, true, .004);
    assert(left.angle == -.78 && right.angle == .78);
    assert(std::abs(elevator.angle + .392699081698724) < 1e-12);
    left.step(input, false, .004);
    assert(left.angle == 0);

    xovium::VisualJoint motor;
    motor.control = 3; motor.motor = true; motor.gain = -100;
    motor.time_up = .0125; motor.time_down = .025;
    auto fine = motor;
    for (int i = 0; i < 25; ++i) motor.step(input, true, .004);
    for (int i = 0; i < 100; ++i) fine.step(input, true, .001);
    assert(std::abs(motor.velocity + 100 * (1 - std::exp(-8))) < 1e-10);
    assert(std::abs(fine.velocity - motor.velocity) < 1e-10);
    assert(std::abs(fine.angle - motor.angle) < 1e-10);
    assert(std::abs(motor.angle) <= 3.141592653589794);
    const auto before = motor;
    motor.step(input, true, 0);
    assert(motor.angle == before.angle && motor.velocity == before.velocity);
    motor.step(input, false, .025);
    assert(std::abs(motor.velocity - before.velocity / std::exp(1.0)) < 1e-10);
    for (int i = 0; i < 250; ++i) motor.step(input, false, .004);
    assert(std::abs(motor.velocity) < 1e-12);
    auto invalid = input;
    invalid[3] = std::numeric_limits<double>::quiet_NaN();
    motor.step(invalid, true, .004);
    assert(std::isfinite(motor.angle));
}
