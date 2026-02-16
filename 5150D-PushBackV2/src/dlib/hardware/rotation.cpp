#include "dlib/hardware/rotation.hpp"

namespace dlib {

RotationConfig::RotationConfig(
    int8_t port, 
    double wheel_diameter, 
    double gear_ratio = 1
) : 
    port(port),
    wheel_diameter(wheel_diameter),
    gear_ratio(gear_ratio) {

}

Rotation::Rotation(RotationConfig config) : raw(config.port), 
    wheel_diameter(config.wheel_diameter), 
    gear_ratio(config.gear_ratio) {

}

void Rotation::initialize() {
    this->raw.reset_position();
}

double Rotation::get_position() const {
    auto position = this->raw.get_position();
    return position;
}

double Rotation::get_velocity() const {
    auto rpm = this->raw.get_velocity();
    return rpm;
}

double Rotation::get_linear_displacement() const {
    auto position = this->get_position();
    auto linear_displacement = 
        position * this->gear_ratio * wheel_diameter * std::numbers::pi;

    return linear_displacement;
}
// CONVERT TO RPS
double Rotation::get_linear_velocity() const {
    auto velocity = this->get_velocity();
    auto linear_velocity = 
        velocity/60 * this->gear_ratio * wheel_diameter * std::numbers::pi;

    return linear_velocity;
}

}