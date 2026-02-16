#include "dlib/utilities/error_calculation.hpp"
#include <iostream>
#include <cmath>

namespace dlib {

double linear_error(
    double target, 
    double reading
) {
    return target - reading;
}

double sanitize_angle(
    double angle
) {
    return std::fmod(
        std::fmod(angle, (360)) + (360), 
        360
    );
}

double angular_error(
    double target, 
    double reading
) {
    return std::remainder(sanitize_angle(target) - reading, (360));
}

double relative_target(
    double start,
    double target
) {
    return start + target; }



}