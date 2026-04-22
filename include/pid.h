#ifndef PID_H
#define PID_H

typedef struct {
    float kp;
    float ki;
    float kd;
    float error_sum;
    float last_error;
} PID_Controller;

void PID_Init(PID_Controller* pid, float kp, float ki, float kd);
float PID_Calculate(PID_Controller* pid, float setpoint, float current_value);

#endif // PID_H