#pragma once

// timer is seconds

namespace dlib {

class Timer {
public:
    Timer();
    
    /**
     * @brief Reset the Timer
     * 
     */
    void reset();

    /**
     * @brief Get the start time of the Timer
     * 
     * @return start time
     */
    double get_start_time();

    /**
     * @brief Get the current time
     * 
     * @return the current time
     */
    double get_current_time();

    /**
     * @brief Get the elapsed time since the timer started
     * 
     * @return elapsed time
     */
    double get_elapsed_time();

protected:
    double start_time;
};


}