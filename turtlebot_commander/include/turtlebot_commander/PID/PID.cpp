#include "PID.h"

PID::PID(float KP, float KI, float KD, float PMAX, float IMAX) {
    kp = KP;
    ki = KI;
    kd = KD;
    pmax = PMAX;
    imax = IMAX;
    last_t = 0.0;
    last_error = 0.0f;
    integrator = 0.0f;
}

float PID::get_pid(float error, float scalar, double current_time_seconds) {
    double t_now = current_time_seconds;
    double dt = t_now - last_t;
    float output = 0.0f;

    // Safety: If this is the first run or a huge time jump (e.g., sim reset)
    if (last_t <= 0.0 || dt > 1.0 || dt <= 0.0) {
        dt = 0.0;
        integrator = 0.0f;
    }
    
    float delta_time = static_cast<float>(dt);
    last_t = t_now;

    // 1. Proportional Term
    output += (error * kp);

    // 2. Derivative Term
    if (std::abs(kd) > 0.0f && delta_time > 0.0f) {
        float derivative = (error - last_error) / delta_time;
        last_error = error;
        output += (kd * derivative);
    }

    output *= scalar;

    // 3. Integral Term (with Anti-Windup)
    if (std::abs(ki) > 0.0f && delta_time > 0.0f) {
        // Only integrate if the output isn't already saturated
        if (std::abs(output) < pmax) {
            integrator += (error * ki) * scalar * delta_time;
            
            // Clamp integrator (IMAX)
            if (integrator < -imax) integrator = -imax;
            if (integrator > imax)  integrator = imax;
            
            output += integrator;
        }
    }

    // 4. Final Output Saturation (PMAX)
    if (output < -pmax) output = -pmax;
    if (output > pmax)  output = pmax;

    return output;
}

void PID::reset_I() {
    integrator = 0.0f;
    last_error = 0.0f;
    last_t = 0.0;
}