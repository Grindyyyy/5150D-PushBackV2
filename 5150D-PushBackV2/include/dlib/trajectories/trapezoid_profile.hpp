#pragma once
#include <cmath>
#include "dlib/trajectories/profile_setpoint.hpp"

namespace dlib {

// trapezoid_profile.hpp

enum class TrapezoidProfileStage {
    Accelerating,
    Coasting,
    Decelerating,
    Done
};

class TrapezoidProfile {
protected:
    double m_max_acceleration;
    double m_max_deceleration;
    double m_max_velocity;
    double m_total_distance;

    double total_time;
    double accel_cutoff;
    double coast_cutoff;
    double decel_cutoff;

    bool invert = false;
public:
    TrapezoidProfile(
        double max_acceleration, 
        double max_deceleration,
        double max_velocity, 
        double total_distance
    )  : 
        m_max_acceleration(max_acceleration), 
        m_max_deceleration(max_deceleration),
        m_max_velocity(max_velocity), 
        m_total_distance(std::abs(total_distance)),
        invert(total_distance < 0)
    {   
        // get the time it takes to accelerate to max velocity
        auto accel_time = m_max_velocity / m_max_acceleration;

        // the deceleration time is the same
        auto decel_time = accel_time;

        // get the acceleration distance via x = 1/2at^2
        auto accel_distance = (m_max_acceleration * std::pow(accel_time,2)) / 2;

        // the deceleration distance is the same
        auto decel_distance = accel_distance;

        // gets coast distance by total - (accel + decel)
        auto coast_distance = m_total_distance - accel_distance - decel_distance;

        

        // if the coast distance is less than zero, compute the maximum acceleration we can reach in the time given
        if (coast_distance < 0) {
            // acquire accel time and decel time using transitional velocity (works asymmetrically)
            auto transition_velocity = std::sqrt((2 * m_total_distance * m_max_acceleration * m_max_deceleration) / (m_max_acceleration + m_max_deceleration));
            accel_time = transition_velocity / m_max_acceleration;
            decel_time = transition_velocity / m_max_deceleration;


            // no coast distance
            coast_distance = 0;
        } 

        // compute the amount of time we want to coast for
        auto coast_time = coast_distance / m_max_velocity;

        // total time is all segments added together
        total_time = accel_time + decel_time + coast_time;

        accel_cutoff = accel_time;
        coast_cutoff = accel_time + coast_time;
        decel_cutoff = accel_time + coast_time + decel_time;
    }

    double get_time() {
        return total_time;
    }

    TrapezoidProfileStage stage(const double elapsed_time) const {
        if (elapsed_time < accel_cutoff) {
            return TrapezoidProfileStage::Accelerating;
        } else if (elapsed_time < coast_cutoff) {
            return TrapezoidProfileStage::Coasting;
        } else if (elapsed_time < decel_cutoff) {
            return TrapezoidProfileStage::Decelerating;
        } else {
            return TrapezoidProfileStage::Done;
        }
    }

    ProfileSetpoint calculate(const double elapsed_time) const {
        // integration constant for the coasting segment
        double const_1 = 
            -m_max_velocity * accel_cutoff 
            + (m_max_acceleration / 2) * std::pow(accel_cutoff,2);
        
        // integration constant for the deceleration segment
        double const_2 = 
            -m_max_acceleration * total_time * coast_cutoff
            + (m_max_acceleration / 2) * std::pow(coast_cutoff,2)
            + m_max_velocity * coast_cutoff + const_1;
        
        ProfileSetpoint setpoint = ProfileSetpoint(0, 0, 0);

        switch (stage(elapsed_time)) {
            case TrapezoidProfileStage::Accelerating:
                setpoint = ProfileSetpoint(
                    (m_max_acceleration / 2) * std::pow(elapsed_time,2), 
                    m_max_acceleration * elapsed_time,
                    m_max_acceleration
                ); 
                break;
            case TrapezoidProfileStage::Coasting:
                setpoint =  ProfileSetpoint(
                    m_max_velocity * elapsed_time + const_1,
                    m_max_velocity,
                    m_max_acceleration - m_max_acceleration // long ass way to say 0 bc complier complains
                );
                break;
            case TrapezoidProfileStage::Decelerating:
                setpoint = ProfileSetpoint(
                    m_max_acceleration * total_time * elapsed_time 
                    - (m_max_acceleration / 2) * std::pow(elapsed_time,2) 
                    + const_2,
                    m_max_acceleration * (total_time - elapsed_time),
                    -m_max_acceleration
                );
                break;
            case TrapezoidProfileStage::Done:
                setpoint = ProfileSetpoint(m_total_distance, 0, 0);
                break;
            default:
                // to stop the compiler from complaining
                setpoint = ProfileSetpoint(m_total_distance, 0, 0);
        }

        return setpoint.direct(invert);
    }
};
}