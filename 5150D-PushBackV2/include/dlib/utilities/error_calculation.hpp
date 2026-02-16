#pragma once


namespace dlib {

 /**
     * @brief Calculate linear error
     * 
     * @param target setpoint; where you want to end up
     * @param reading current displacement of your robot
     * 
     * @return error
     */
double linear_error(
    double target, 
    double reading
);

/**
     * @brief Make a clean angle that is more accurate
     * 
     * @param angle unsanitized angle
     * 
     * @return sanitized angle
     */
double sanitize_angle(
    double angle
);

/**
     * @brief Calculate angular error
     * 
     * @param target target heading
     * @param reading current heading of your robot
     * 
     * @return error
     */
double angular_error(
    double target, 
    double reading
);

/**
     * @brief Set a relative target
     * 
     * @param start start displacement of your robot
     * @param target target displacement of your robot
     * 
     * @return error
     */
double relative_target(
    double start,
    double target
);

}