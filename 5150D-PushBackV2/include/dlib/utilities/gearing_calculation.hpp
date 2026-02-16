#pragma once

#include "pros/abstract_motor.hpp"
namespace dlib {

/**
     * @brief Get the RPM of the robot
     * 
     * @param gearset the gearset of the robot
     * 
     * @return RPM
     */

double gearset_rpm(pros::MotorGearset gearset);

}