#include "dlib/kinematics/odometry.hpp"
#include <cmath>
#include <mutex>
#include <iostream>

namespace dlib {

Vector2d::Vector2d(
    double x, 
    double y
) : 
    x(x), 
    y(y) {

}

Pose2d::Pose2d(
    double x, 
    double y, 
    double theta
) : 
    x(x), 
    y(y), 
    theta(theta) {

}

Odometry::Odometry(
    double horizontal_wheel_offset
) : m_horizontal_wheel_offset(horizontal_wheel_offset) 
{

}

void Odometry::update(
    double left_displacement, 
    double right_displacement, 
    double horizontal_displacement,
    double rotation
) {
    std::lock_guard<pros::Mutex> guard(m_mutex);

    auto current_forward = (left_displacement + right_displacement) / 2;
    auto current_horizontal = horizontal_displacement;
    auto current_theta = rotation*3.14159265358979323846/180; // convert to radians

    auto delta_forward = current_forward - m_prev_forward;
    auto delta_horizontal = current_horizontal - m_prev_horizontal;
    auto delta_theta = current_theta - m_prev_theta;

    auto local_x = delta_forward;
    auto local_y = delta_horizontal;

    // if delta_theta is 0, the robot moved in a straight line
    if (delta_theta != (0)) {
        // arc_to_line * radius = chord_length
        double arc_to_line = 2 * std::sin(delta_theta / 2);
        local_x = arc_to_line * (local_x / delta_theta);
        local_y = arc_to_line * (local_y / delta_theta + m_horizontal_wheel_offset);
    }

    // the average heading of the movement, simplified from (self.theta + (self.theta + delta_theta)) / 2
    auto average_theta = m_position.theta + delta_theta / 2;

    // rotate the local movement into the global frame
    auto global_x = m_position.x + (local_x * std::cos(average_theta) - local_y * std::sin(average_theta));
    auto global_y = m_position.y + (local_y * std::cos(average_theta) + local_x * std::sin(average_theta));
    auto global_theta = m_position.theta + delta_theta;

    // update odometry state
    m_prev_forward = current_forward;
    m_prev_horizontal = current_horizontal;
    m_prev_theta = current_theta;

    m_position = Pose2d {global_x,global_y,global_theta}; // convert back to degrees
}

Pose2d Odometry::get_position() const {
    return m_position;
}

void Odometry::set_position(Pose2d position) {
    m_position = position;
}

double Odometry::displacement_to(Vector2d point, bool reverse) const {
    auto target_x = point.x;
    auto target_y = point.y;

    auto current_pose = m_position;
    auto current_x = current_pose.x;
    auto current_y = current_pose.y;
    
    // au does not include a hypot function unfortunately
    auto dist = std::sqrt(
        std::pow(target_x - current_x,2) + std::pow(target_y - current_y,2)
    );

    if (reverse) {
        dist = -dist;
    }

    return dist;
}

double Odometry::angle_to(Vector2d point, bool reverse) const {
    auto target_x = point.x;
    auto target_y = point.y;

    auto current_position = m_position;
    auto current_x = current_position.x;
    auto current_y = current_position.y;

    std::cout << "target x & y:" << target_x << "," << target_y << std::endl;
    std::cout << "current x & y:" << current_x << "," << current_y << std::endl;

    auto angle = std::atan2(target_y - current_y, target_x - current_x) * (180/3.14159265358979323846); // convert to degrees

    // if travelling in reverse we need the back of the robot to face the point
    if (reverse) {
        angle += (180);
    }

    // convert the angle to be within [-180, +180] degrees
    angle = std::fmod(angle, (360));
    std::cout << "post fmod " << angle << std::endl;

    if(angle > (180)){
        angle -= (360);
    }

    std::cout << "final angle (deg): " << angle << std::endl;

    return angle; // convert to degrees
}

}