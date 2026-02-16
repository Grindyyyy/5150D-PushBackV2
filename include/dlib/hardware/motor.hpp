#pragma once
#include "pros/motors.hpp"

// TODO: definitely missing some methods here...

namespace dlib {

struct MotorConfig {
    const int8_t port;

    MotorConfig(int8_t port);
};

class Motor {
public:
    /**
     * @brief Get the position of the Motor in revolutions
     * 
     * @return revolutions
     */
    double get_position() const;

    /**
     * @brief Get the velocity of the Motor in rpm
     * 
     * @return rpm
     */
    double get_velocity() const;

    Motor(MotorConfig config);

    pros::Motor raw;
};

}