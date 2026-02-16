#include "dlib/hardware/motor_group.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/motor_group.hpp"
#include <initializer_list>
#include <vector>


namespace dlib {

// TODO: Handle motor initialization with gearsets (currently only handled by Chassis)

MotorGroupConfig::MotorGroupConfig(
    std::initializer_list<int8_t> ports
) : 
    ports(ports)
{

}

MotorGroupConfig::MotorGroupConfig(const std::vector<int8_t>& ports) : ports(ports) {

}

MotorGroup::MotorGroup(MotorGroupConfig config) : raw(config.ports) {

}

void MotorGroup::move(double power) {
    this->raw.move(power);
}

void MotorGroup::move_voltage(double voltage) {
    auto millivolts = voltage;
    this->raw.move_voltage(millivolts);
}

double MotorGroup::get_position() const {
    auto positions = this->raw.get_position_all();
    double average = 0;

    for (auto position : positions) {
        average += position;
    }

    average /= positions.size();

    auto revolutions = average;
    return revolutions;
}

double MotorGroup::get_velocity() const {
    auto rpms = this->raw.get_actual_velocity_all();
    double average = 0;

    for (auto rpm : rpms) {
        average += rpm;
    }

    average /= rpms.size();

    auto rpm = average;
    return rpm;
}

}