#include "dlib/hardware/motor.hpp"

namespace dlib {

MotorConfig::MotorConfig(int8_t port) : port(port) {

}

Motor::Motor(MotorConfig config) : raw(config.port) {

}

double Motor::get_position() const {
    auto revolutions = this->raw.get_position();
    return revolutions;
}

double Motor::get_velocity() const {
    auto rpm = this->raw.get_actual_velocity();
    return rpm;
}

}