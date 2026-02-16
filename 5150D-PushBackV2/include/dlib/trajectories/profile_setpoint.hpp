#pragma once

namespace dlib {


/**
 * @brief 
 * a setpoint during a given time
 */
struct ProfileSetpoint {
    double position;
    double velocity;
    double acceleration;

    ProfileSetpoint(
        double position, 
        double velocity,
        double acceleration
    ) : 
        position(position), 
        velocity(velocity),
        acceleration(acceleration) {

    };

    /**
     * @brief Calculate the angle from the current position of the robot to a point
     * 
     * @param invert reverse
     * @return the setpoint at the given point
     */
    ProfileSetpoint direct(bool invert) const {
        if (invert) {
            return ProfileSetpoint(-position, -velocity, -acceleration);
        } else {
            return ProfileSetpoint(position, velocity, acceleration);
        }
    }
};


}