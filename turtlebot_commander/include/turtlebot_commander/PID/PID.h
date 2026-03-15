#ifndef PID_H
#define PID_H
#endif


#include <cmath>
class PID {
public:
    float kp, ki, kd;
    float imax, pmax;
    float output;

    PID(float KP, float KI, float KD, float PMAX, float IMAX);
    float get_pid(float error, float scaler);
    float get_pid(float error, float scalar, double current_time_seconds);
    void reset_I();

private:
    float last_error;
    float last_derivative, derivative;
    float integrator;
    float delta_time;
    float RC;
    unsigned long t_now, dt, last_t;
};
