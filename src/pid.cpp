#include "pid.h"

void PID_Init(PID_Controller* pid, float kp, float ki, float kd) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->error_sum = 0;
    pid->last_error = 0;
}

float PID_Calculate(PID_Controller* pid, float setpoint, float current_value) {
    float error = setpoint - current_value;
    
    // Proportional
    float p_out = pid->kp * error;
    
    // Integral
    pid->error_sum += error;
    float i_out = pid->ki * pid->error_sum;
    
    // Derivative
    float derivative = error - pid->last_error;
    float d_out = pid->kd * derivative;
    
    pid->last_error = error;
    
    return p_out + i_out + d_out;
}