#include "dlib/hardware/timer.hpp"
#include "pros/rtos.hpp"

namespace dlib {

Timer::Timer() {
    this->start_time = pros::millis();
}

void Timer::reset() {
    this->start_time = (pros::millis());
}

double Timer::get_start_time() {
    return this->start_time;
}

double Timer::get_current_time() {
    return (pros::millis());
}

double Timer::get_elapsed_time() {
    return get_current_time() - get_start_time();
}

}