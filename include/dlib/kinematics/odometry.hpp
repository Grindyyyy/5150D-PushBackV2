#pragma once
#include "pros/rtos.hpp"

namespace dlib {

/**
 * @brief A point in 2d space
 * 
 */
struct Vector2d {
    /** The x component of the point */
    double x;

    /** The y component of the point */
    double y;

    Vector2d(
        double x, 
        double y
    );
};

/**
 * @brief A pose in 2d space
 * 
 */
struct Pose2d {
    /** The x component of the pose */
    double x;

    /** The y component of the pose */
    double y;

    /** The heading of the pose */
    double theta;

    Pose2d(
        double x, 
        double y,
        double theta
    );
};

class Odometry {
public:
    Odometry(double horizontal_wheel_offset = 0);

    /**
     * @brief Update the odometry tracking state
     * 
     * @param left_displacement the linear displacement of the left side of the Chassis
     * @param right_displacement the linear displacement of the right side of the Chassis
     * @param horizontal_displacement the linear displacement from any horizontal tracking
     * @param heading the current heading
     */
    void update(
        double left_displacement,
        double right_displacement,
        double horizontal_displacement,
        double heading
    );

    /**
     * @brief Get the current position of the robot
     * 
     * @return Pose2d 
     */
    Pose2d get_position() const;

    /**
     * @brief Set the current position of the robot
     * 
     * @param pose 
     */
    void set_position(Pose2d pose);

    /**
     * @brief Calculate the displacement from the current position of the robot to a point
     * 
     * @param point the end point
     * @param reverse if the robot will move in reverse
     * @return the displacement to the point
     */
    double displacement_to(Vector2d point, bool reverse = false) const;

    /**
     * @brief Calculate the angle from the current position of the robot to a point
     * 
     * @param point the end point
     * @param reverse if the robot will move in reverse
     * @return the angle to the point
     */
    double angle_to(Vector2d point, bool reverse = false) const;

protected:
    Pose2d m_position = Pose2d(0, 0, 0);
    
    double m_prev_forward = 0;
    double m_prev_horizontal = 0;
    double m_prev_theta = 0;

    const double m_horizontal_wheel_offset = 0;

    pros::Mutex m_mutex{};
};

}