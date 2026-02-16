#pragma once
#include <iostream>

namespace dlib {

template<typename Units>
class ErrorTimeSettler {
public:
    ErrorTimeSettler(
        double error_threshold,    // the maximum error at which we can settle
        double settle_time   // the minimum time below the error threshold to settle
    ) :
        m_error_threshold(error_threshold),
        m_settle_time(settle_time) {

    }

    /**
     * @brief Check if controller has settled
     *
     * @param error distance from setpoint
     * @param period time since last settle iteration - current time - last time
     * @return if the controller has settled
     * 
     * @b Example
     * @code {.cpp}
     * 
     * dlib::Pid pid({1, 2, 3});

	 * // Construct a last_period period
	 * double last_period;

     * // Construct an TimeErrorSettler controller
     * dlib::TimeErrorSettler pid_settler {
     *    0.01,	    // the maximum error the pid can settle at
     *    0.250    // the time the Pid needs to remain below the error threshold
     * }
     * 
     * bool settled = pid_settler.is_settled(pid.get_error(), seconds(0.02));
     * 
     * @endcode
    */
    bool is_settled(
        double error, 
        double period
    ) {
        auto absolute_error = std::abs(error);

        if (m_is_settling) {
            // if we are settling, and we are still below the error add the period to the elapsed time 
            if (absolute_error <= m_error_threshold) {
                m_time_below_threshold += period;
            } else {
                // we went outside the error threshold; stop settling
                m_is_settling = false;
                m_time_below_threshold = 0;
            }
        }

        // if we aren't settling yet, and we are below the error threshold, start settling
        if (!m_is_settling && absolute_error <= m_error_threshold) {
            m_is_settling = true;
        }

        // we are settled iff:
        // - we have started settling
        // - we are below the error threshold
        // - we have been below the threshold for the settle time
        if (m_is_settling && m_time_below_threshold >= m_settle_time && absolute_error <= m_error_threshold) {
            return true;
        } else {
            return false;
        }
    }

    /**
     * @brief Reset all of the settler state
     * 
     */
    void reset() {
        m_is_settling = false;
        m_time_below_threshold = 0;
    }
protected:
    const double m_error_threshold;
    const double m_settle_time;

    bool m_is_settling;
    double m_time_below_threshold;
};

}