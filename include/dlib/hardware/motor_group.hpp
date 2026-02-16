#pragma once
#include "pros/motor_group.hpp"
#include <initializer_list>

namespace dlib {

struct MotorGroupConfig {
    const std::vector<int8_t> ports;

    MotorGroupConfig(std::initializer_list<int8_t> ports);
    MotorGroupConfig(const std::vector<int8_t>& ports);
};

class MotorGroup {
public:
    /**
     * @brief Move the motorgroup with a joystick input
     * 
     * @param power the joystick input value
     */
    void move(double power);

    /**
     * @brief Move the MotorGroup with a given voltage
     * 
     * @param voltage the voltage to send to the motors
     */
    void move_voltage(double voltage);

    /**
     * @brief Get the MotorGroup average position in revolutions
     * 
     * @return revolutions
     */
    double get_position() const;

    /**
     * @brief Get the MotorGroup average velocity in rpm
     * 
     * @return rpm
     */
    double get_velocity() const;

    MotorGroup(MotorGroupConfig config);
    
    pros::MotorGroup raw;
};

}