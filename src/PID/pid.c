#include "pid.h"

void PID_init(PID_controller_t *pid, float kp, float ki, float kd, float min, float max){
    pid->kp                 = kp;
    pid->ki                 = ki;
    pid->kd                 = kd;
    pid->out_min            = min;
    pid->out_max            = max;
    PID_reset(pid);
}

void PID_reset(PID_controller_t *pid){
    pid->integral            = 0.0f;
    pid->prev_measurement    = 0.0f;
    pid->prev_error          = 0.0f;
    pid->have_previous       = false;
}

/* Compute PID Output */
float PID_update(PID_controller_t *pid, float setpoint, float measurement, float dt){
        
    float error         = measurement - setpoint;   // Calculate error (Cooling system convention) (Hotter = positive error)
    float P_out         = pid->kp * error;          // Proportional term
    float D_out         = 0.0f;                     // Start with 0, only update if we have prvious measurement 
    float new_integral  = pid->integral;            // Initialize

    if (pid->have_previous){
        D_out         = pid->kd * (measurement - pid->prev_measurement) / dt;         // On measurement to account for sudden spikes (derivative kick)
        new_integral  = new_integral + 0.5f * dt * (error + pid->prev_error);         // Trapezoidal integration
    } else {
        new_integral        = pid->integral + error * dt;                                    // Rectangular for the very first measurement
        pid->have_previous  = true;                                                         // Set up for next calculation             
    }
    float I_out             = pid->ki * new_integral; 
    float out               = P_out + I_out + D_out;

    /* Anti wind up */
    if (out > pid->out_max){
        out = pid->out_max;
        // Only keep integral if it helps to reduce the output, do not otherwise 
        if (error < 0.0f){
            pid->integral = new_integral;
        }
    } else if (out < pid->out_min){
        out = pid->out_min;
        if(error > 0.0f){
            // Only keep integral if it helps to increase the output, do not otherwise 
            pid->integral = new_integral;
        }
    } else {
        pid->integral = new_integral; 
    }
    
    pid->prev_measurement = measurement;
    pid->prev_error = error;

    return out;
}