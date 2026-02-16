#pragma once
#include <iostream>
namespace dlib {

// Units is templated so that the user can config what units they want at object creation time
class ErrorDerivativeSettler {
public:
    // Constructor takes in error_threshold & derivative_threshold
    // Assigns it to error_threshold & derivative_threshold in object variables
    ErrorDerivativeSettler(
        double error_threshold,
        double derivative_threshold
    ) : 
        m_error_threshold(error_threshold), 
        m_derivative_threshold(derivative_threshold)  {
    }
    /**
     * @brief Check if controller has settled
     *
     * @param error distance from setpoint
     * @param derivative velocity
     * @return if the controller has settled
     * 
     * @b Example
     * @code {.cpp}
     * 
     * // Construct a PID controller
     * dlib::Pid pid({1, 2, 3});
     *
     * // Construct an ErrorDerivativeSettler controller
     * dlib::ErrorDerivativeSettler pid_settler {
	 *     0.1,		    // error threshold, the maximum error the pid can settle at
	 *     0.01  // derivative threshold, the maximum instantaneous error over time the pid can settle at
     * }
     *
     * bool settled = pid_settler.is_settled(pid.get_error(), pid.get_derivative());
     * 
     * @endcode
    */
    bool is_settled(
        double error, 
        double derivative
    ) {
        
        // if the error and derivative are both exactly zero it is almost certain the pid has not been called yet
        if (error == 0 && derivative == 0) {
            return false;
        }

        // user passes in error & derivative from the pid read methods
        // if it falls within the range given when the ErrorDerivativeSettler object is created
        // it will return true
        return std::abs(error) <= m_error_threshold && std::abs(derivative) <= m_derivative_threshold;
    }

    /**
     * @brief Reset all of the settler state
     * 
     */
    void reset() {
        
    }
protected:
    double m_error_threshold; // The error range that is acceptable
    double m_derivative_threshold; // The derivative that is acceptable (speed)
};


}