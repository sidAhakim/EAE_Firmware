#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "pid.h"
#include "can.h"
#include "cooling_control.h"

/* Get something similar to k_sleep in MCUs but here*/
#if defined(_WIN32) || defined (_WIN64)
    #include <Windows.h>
    #define sleep_ms(ms) Sleep(ms)
#else
    #include <unistd.h>
    #define sleep_ms(ms) usleep((ms) * 1000)
#endif

float step(float temp_c, uint16_t pump_rpm, uint8_t fan_duty,
                        bool load_on, float dt){
    // Please go over the README.md file for all calculations to this
    
    // Assume room temparature at starting point
    static float inverter_temp_c = 25.0f;
    float ambient_c = 25.0f;

    // Inverter heat output rate
    float Q_inv             = load_on ? 1.67f : 0.0f; // deg/s Explanation detailed in README.md // initially 4.17

    // Inverter surface -> coolant
    float q_h_inv           = 0.022f + 0.156 * ((float)pump_rpm / PUMP_RPM_MAX); // Read README.md // .156 previous was .08
    float Q_inv_to_coolant  = q_h_inv * (inverter_temp_c - temp_c);

    // Coolant -> ambient
    float q_h_rad           = 0.0107f + 0.0643f * (fan_duty / 100.0f); // Read README.md
    float Q_coolant_to_amb  = q_h_rad * (temp_c - ambient_c);

    inverter_temp_c = inverter_temp_c + (Q_inv - Q_inv_to_coolant) * dt;
    temp_c = temp_c + (Q_inv_to_coolant - Q_coolant_to_amb) * dt;

    return temp_c;


}


int main(int argc, char *argv[]){
    device_t dev;
    /* PID will only be used for the fan*/
    
    //Set default values 
    //TASK: UPDATE DEFAULT VALUES WITH PUMP RESEARCH
    float kp = 1.0f;
    float kd = 1.0f;
    float ki = 1.0f;
    float setpoint = 35.0f;
    float temp_c   = 25.0f;

    //Update if any values provided during build
    for (int i = 0; i<argc; i++){
        if (strcmp(argv[i], "--kp") == 0 && i+1 < argc){
            i++;
            kp = strtof(argv[i], NULL);
        } else if (strcmp(argv[i], "--ki") == 0 && i+1 < argc){
            i++;
            ki = strtof(argv[i], NULL);
        } else if (strcmp(argv[i], "--kd") == 0 && i+1 < argc){
            i++;
            kd = strtof(argv[i], NULL);
        } else if (strcmp(argv[i], "--setpoint") == 0 && i+1 < argc){
            i++;
            setpoint = strtof(argv[i], NULL);
        }
    }
    
    can_init();
    sys_init();
    PID_controller_t fan_pid;
    PID_init(&fan_pid, kp, ki, kd, 0.0f, 100.0f);
    static cooling_Outputs_t out = {0};
    static can_node_t main;
    static can_node_t pump;
    static can_node_t display;
    can_register_node(&main);
    can_register_node(&pump);
    can_register_node(&display);
    static can_frame_t received;
    const float dt = 0.1f;      // Time step: .1 seconds or 100 ms 
    static int tick = 0;        // 10 tick = 1 second
    static cooling_States_t previous_state = STATE_OFF;

    printf("  time  state  temp  pump-rpm  fan(%%)  derate  shutdown\n");
    printf("  ----  -----  ----  --------  -------  ------  --------\n");

    // Run the loop contineously
    while(1){
        bool ignition  = (tick >= 20 && tick < 800) || (tick >= 850);
        bool level_ok  = !(tick >= 600 && tick < 700);
        bool load_on = ignition && !out.shutdown;

        cooling_Inputs_t input = {
            .ignition = ignition,
            .level_ok = level_ok,
            .temperature = temp_c,
        };

        out = cooling_scan(&input);

        if (out.state != previous_state) {
            PID_reset(&fan_pid);
            previous_state = out.state;
        }

        if (out.state == STATE_RUNNING) {
            out.fan_duty_cycle = (uint8_t)(PID_update(&fan_pid, setpoint, temp_c, dt) + 0.5f);
        }
        uint16_t pump_rpm = duty_to_rpm(out.pump_duty_cycle);
        send_pump_speed(&dev, &main, pump_rpm);
        can_frame_t drain;
        can_receive(&dev, &pump, &drain);
        send_pump_status(&dev, &pump, pump_rpm, true);
        uint8_t flags = 0;
        uint16_t reported_rpm = 0;
        recv_pump_status(&dev,&main, &reported_rpm, &flags, &received);
        pump_rpm = reported_rpm;
        send_result_to_display(&dev, &main, temp_c, pump_rpm, &out);
        can_receive(&dev, &display, &drain);

        temp_c = step(temp_c, pump_rpm, out.fan_duty_cycle, load_on, dt);

        /* Print one row per second */
        if (tick % 10 == 0) {
            printf("  %4.1f  %-8s  %5.1f  %8u  %5u%%  %5s  %7s\n",
                   tick * dt,
                   state_name(out.state),
                   temp_c,
                   pump_rpm,
                   out.fan_duty_cycle,
                   out.derate   ? "YES" : "no",
                   out.shutdown ? "YES" : "no");
            fflush(stdout);
        }

        sleep_ms((int)(dt * 1000));
        tick++;

    }
    
    
    
    return 0;
}