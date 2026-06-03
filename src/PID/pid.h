#ifndef PID_H
#define PID_H


#include <stdint.h>
#include <stdbool.h>

/* PID Controller Structure */
typedef struct{
    float kp;                   // Proportional gain
    float ki;                   // Integral gain
    float kd;                   // Derivative gain
    float out_min;              // Minimum output limit
    float out_max;              // Maximum output limit
    float integral;             // Cumulative error 
    float prev_measurement;     // Previous measurement for derivative calc
    float prev_error;           // For trapezoidal integration
    bool  have_previous;         // To handle calculations for the fist element
} PID_controller_t;

void    PID_init(PID_controller_t *pid, float kp, float ki, float kd, float min, float max);
float   PID_update(PID_controller_t *pid, float setpoint, float measurement, float dt);
void    PID_reset(PID_controller_t *pid);


#endif // PID_H