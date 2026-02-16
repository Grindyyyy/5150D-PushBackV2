#pragma once
#include "dlib/controllers/pid.hpp"
#include "pros/rtos.hpp"
#include <iostream>

namespace dlib {

/**
 * @brief The gains for a standard Pid controller
 * 
 */
struct PidGains {
    /** The porpotional gain: how aggresively the controller responds to error */
    double kp = 0;
    /** The integral gain: how much to increase the response if error persists too long */
    double ki = 0;
    /** The derivative gain: used to limit the speed of the controllers response */
    double kd = 0;
};

struct PidConfig {
    PidGains gains{};
    double max_voltage = 12000;
};

class Pid {
public:
    Pid(PidConfig config) : m_gains(config.gains), m_max_voltage(config.max_voltage) {};

    /**
     * @brief Reset the PID states
     * 
     */
    void reset() {
        m_p = 0;
        m_i = 0;
        m_d = 0;

        m_last_error = 0;
        m_last_derivative = 0;
    }

    /**
     * @brief Calculate Pid voltage
     *
     * @param reading the current sensor reading
     * @param period the interval at which the pid is updated
     * @return the voltage to send to your mechanism
     * 
     * @b Example
     * @code {.cpp}
     * 
     * // Construct a Pid controller
     * dlib::Pid pid({1, 2, 3});
     * 
     * // Calculate voltage with a test input
     * double voltage = pid.update(meters(0.05), seconds(0.02));
     * 
     * @endcode
    */
    double update(
        double error,
        double period
    ) {
        auto delta_time = period/1000;
        auto delta_error = error - m_last_error;

        auto derivative = (delta_error / delta_time);
        
        //std::cout << "DERIVATIVE: " << derivative << std::endl;

        // integral reset on sign flip
        if ((error < 0) != (m_last_error < 0)) {
            m_i = 0;
        }
        
        if (m_i > m_max_voltage) {
            m_i = m_max_voltage;
        } else if (m_i < -m_max_voltage) {
            m_i = -m_max_voltage;
        }
        
        // calculate Pid terms
        m_p = error * m_gains.kp;
        m_i = m_i + error * delta_time * m_gains.ki;
        m_d = (delta_error / delta_time) * m_gains.kd;

        // output a max voltage below a given +- threshold
        auto output = std::clamp(
            m_p + m_i + m_d, 
            -m_max_voltage, m_max_voltage
        );

        // update Pid state
        m_last_error      = error;
        m_last_derivative = derivative;
        
        return output;
    };

    /**
     * @brief Get Pid gains
     *
     * @return The current Pid gains
     * 
     * @b Example
     * @code {.cpp}
     * 
     * // Construct a Pid controller
     * dlib::Pid pid({1, 2, 3});
     * 
     * // Get the Pid gains
     * dlib::PidGains gains = pid.get_gains();
     * 
     * @endcode
    */
    PidGains get_gains() const {
        return m_gains;
    }

    /**
     * @brief Set Pid gains
     *
     * @param gains gains to set the Pid constructor to
     * 
     * @b Example
     * @code {.cpp}
     * 
     * // Construct a Pid controller
     * dlib::Pid pid({1, 2, 3});
     * 
     * // Set the Pid gains
     * pid.set_gains({4, 5, 6});
     * 
     * @endcode
    */
    void set_gains(PidGains gains) {
        m_gains = gains;
    }

    /**
     * @brief Get Pid error
     *
     * @return The current error (how far the controller is from the setpoint)
     * 
     * @b Example
     * @code {.cpp}
     * v
     * // Construct a Pid controller
     * dlib::Pid pid({1, 2, 3});
     * 
     * // Get Pid error
     * double error = pid.get_error();
     * 
     * @endcode
    */
    double get_error() const {
        return m_last_error;
    }

    /**
     * @brief Get Pid derivative
     *
     * @return The current derivative (how quickly the error is changing)
     * 
     * @b Example
     * @code {.cpp}
     *
     * // Construct a Pid controller
     * dlib::Pid pid({1, 2, 3});
     * 
     * // Get Pid derivative
     * double derivative = pid.get_derivative();
     * 
     * @endcode
    */
    double get_derivative() const {
        return m_last_derivative;
    }

    /**
     * @brief Get the P term of the Pid
     * 
     * @return double
     */
    double get_p() const {
        return m_p;
    }

    /**
     * @brief Get the I term of the Pid
     * 
     * @return double
     */
    double get_i() const {
        return m_i;
    }

    /**
     * @brief Get the D term of the Pid
     * 
     * @return double
     */
    double get_d() const {
        return m_d;
    }
protected:
    
    PidGains m_gains;
    const double m_max_voltage;

    double m_p = 0;
    double m_i = 0;
    double m_d = 0;

    double m_last_error;
    double m_last_derivative;
};

}
