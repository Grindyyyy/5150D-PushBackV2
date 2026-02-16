#include "dlib/utilities/gearing_calculation.hpp"

namespace dlib {
    double gearset_rpm(pros::MotorGearset gearset) {
        switch (gearset) {
            case pros::MotorGearset::red: return (100); break;
            case pros::MotorGearset::green: return (200); break;
            case pros::MotorGearset::blue: return (600); break;
            case pros::MotorGearset::invalid: return (0); break;
            default: return (0); break;
        }
    }
}