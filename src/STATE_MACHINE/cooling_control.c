#include "cooling_control.h"

/* Global variables for this file */
static cooling_States_t current_State   = STATE_OFF;    // Starting state
static uint32_t current_errors          = ERROR_NONE;   // Error handling. Detailed further in the code
static uint32_t state_time_spent_ms     = 0;            // Time spent in the current state
static bool previous_ignition           = false;        // Boolean based igition switch input metric
static bool derate                      = false;        // Throttle the inverter and the DC-DC. Sticky

/*Initialization*/
uint8_t sys_init(void){
    current_State           = STATE_OFF;
    current_errors          = ERROR_NONE;
    state_time_spent_ms     = 0;
    previous_ignition       = false;
    derate           = false;

    return 0;
}

/* The next two helper functions are used to Calculate pump speed from temparature.
 * They perform a linear interpolation to convert a value from the input range (deg C)
 * to a value in the output range (PWM duty cycle). The forlmula - 
 * 
 * duty = duty_min +
 *         ((T - T_min) * (duty_max - duty_min)) /
 *          (T_max - T_min)
 * 
 * Linearly maps temperature to pump duty cycle.
 */

static uint8_t pump_duty(float temp_c){
    if(temp_c <= PUMP_MIN_DUTY_CYCLE_TEMP){
        return PUMP_MIN_DUTY_CYCLE;
    }
    if(temp_c >= PUMP_MAX_DUTY_CYCLE_TEMP){
        return PUMP_MAX_DUTY_CYCLE;
    }
    float out = PUMP_MIN_DUTY_CYCLE + 
            ((temp_c - PUMP_MIN_DUTY_CYCLE_TEMP) * 
                (PUMP_MAX_DUTY_CYCLE - PUMP_MIN_DUTY_CYCLE) / 
                    (PUMP_MAX_DUTY_CYCLE_TEMP - PUMP_MIN_DUTY_CYCLE_TEMP));
    return (uint8_t)out;
}

/* Calculate radiator fan speed from temparature*/
static uint8_t fan_duty(float temp_c){
    if(temp_c <= FAN_MIN_DUTY_CYCLE_TEMP){
        return FAN_MIN_DUTY_CYCLE;
    }
    if(temp_c >= FAN_MAX_DUTY_CYCLE_TEMP){
        return FAN_MAX_DUTY_CYCLE;
    }
    float out = FAN_MIN_DUTY_CYCLE + 
            ((temp_c - FAN_MIN_DUTY_CYCLE_TEMP) * 
                (FAN_MAX_DUTY_CYCLE - FAN_MIN_DUTY_CYCLE) / 
                    (FAN_MAX_DUTY_CYCLE_TEMP - FAN_MIN_DUTY_CYCLE_TEMP));
    return (uint8_t)out;
}


/*State handler functions. These resembles the drawing in the readme file exactly*/

static cooling_States_t handle_off(cooling_Events_t evt){
    if (evt==EVT_IGNITION_ON){
        return STATE_INIT;
    }
    return STATE_OFF;
}

static cooling_States_t handle_init(cooling_Events_t evt){
    switch (evt){
        case EVT_START_OPERATION:
            return STATE_RUNNING;
        case EVT_FAULT:
            return STATE_ERROR;
        case EVT_IGNITION_OFF:
            return STATE_OFF;
        default:
            return STATE_INIT;
    }
}

static cooling_States_t handle_running(cooling_Events_t evt){
    switch(evt){
        case EVT_COOLANT_HOT:
            return STATE_WARNING;
        case EVT_FAULT: 
            return STATE_ERROR;
        case EVT_IGNITION_OFF:
            return STATE_COOLDOWN;
        default:
            return STATE_RUNNING;
    }
}

static cooling_States_t handle_warning(cooling_Events_t evt){
    switch(evt){
        case EVT_COOLANT_COOL:
            return STATE_RUNNING;
        case EVT_FAULT:
            return STATE_ERROR;
        case EVT_IGNITION_OFF:
            return STATE_COOLDOWN;
        default:
            return STATE_WARNING;
    }
}

static cooling_States_t handle_cooldown(cooling_Events_t evt){
    switch(evt){
        case EVT_COOLANT_COOL:
            return STATE_OFF;
        case EVT_FAULT:
            return STATE_ERROR;
        case EVT_IGNITION_ON:
            return STATE_INIT;
        default:
            return STATE_COOLDOWN;
    }
}

static cooling_States_t handle_error(cooling_Events_t evt){
    switch(evt){
        case EVT_RESET:
            return STATE_INIT;
        case EVT_IGNITION_OFF:
            return STATE_OFF;
        default:
            return STATE_ERROR;   
    }
}

/* Function pointer to be used in the dispatch table*/
typedef cooling_States_t (*cooling_state_handler_fn) (cooling_Events_t);

// Dispatch table
static const cooling_state_handler_fn handlers[STATE_COUNT] = {
    [STATE_OFF]         = handle_off,
    [STATE_INIT]        = handle_init,
    [STATE_RUNNING]     = handle_running,
    [STATE_WARNING]     = handle_warning,
    [STATE_COOLDOWN]    = handle_cooldown,
    [STATE_ERROR]       = handle_error,
};

/* State entry exit functions */
static void on_state_enter(cooling_States_t s){
    state_time_spent_ms = 0;            // Reset timer that calculates the time spent in a state

    if (s == STATE_INIT || s == STATE_OFF){
        current_errors = ERROR_NONE;    // Reset errors upon entering these states. In a real system, this should be more robust 
    }

    return;
}

/* Nothing so far for this system, but available to be used later */
static void on_state_exit(cooling_States_t s){
    return;
}

/*Event dispatch. Changes state based on event*/
static void event_dispatch(cooling_Events_t evt){
    cooling_States_t next = handlers[current_State](evt);
    if(next != current_State){
        on_state_exit(current_State);
        current_State = next;
        on_state_enter(current_State);
    }
}

/* Generates events based on input data*/
static void event_generator(cooling_Inputs_t *input){
    
    /*Fault event generator*/
    bool temp_out_of_range = false;
    bool level_ok = true;
    bool temp_critical = false; 

    if (input->temperature < TEMP_SEN_MIN_C ||
            input->temperature > TEMP_SEN_MAX_C ){
                    temp_out_of_range = true;
                    current_errors |= ERROR_TEMP_OUT_OF_RANGE;
            }

    if (!input->level_ok){
        level_ok = false;
        current_errors |= ERROR_COOLANT_LOW;
    }

    if (!temp_out_of_range && input->temperature>=TEMP_CRITICAL_C){
        temp_critical = true;
        current_errors |= ERROR_TEMP_CRITICAL;
    }

    if (current_errors != ERROR_NONE && current_State != STATE_ERROR && current_State != STATE_OFF){
        event_dispatch(EVT_FAULT);
    }

    /*Ignition event generator*/
    if (input->ignition == true && previous_ignition == false){
        event_dispatch(EVT_IGNITION_ON);
    }
    if (input->ignition == false && previous_ignition == true){
        event_dispatch(EVT_IGNITION_OFF);
    }
    previous_ignition = input->ignition;

    /*Input data and timer specific state transitions*/
    switch(current_State){
        case STATE_INIT:
            if (state_time_spent_ms >= INIT_T_MS){
                event_dispatch(EVT_START_OPERATION);
            }
            break;
        case STATE_RUNNING:
            if (input->temperature > TEMP_WARNING_C){
                event_dispatch(EVT_COOLANT_HOT);
            }
            break;
        case STATE_WARNING:
            if (input->temperature <= TEMP_WARNING_CLEAR_C){
                event_dispatch(EVT_COOLANT_COOL);
            }
            break;
        case STATE_COOLDOWN:
            if (input->temperature <= TEMP_COOLDOWN || state_time_spent_ms>=COOLDOWN_T_MS){
                event_dispatch(EVT_COOLANT_COOL);
            }
            break;
        default:
            break;
    }
    
}

/* Generate system output */
static cooling_Outputs_t output_generator (cooling_Inputs_t *input){
    cooling_Outputs_t output = {0};
    output.errors = current_errors;
    output.state = current_State;

    switch(current_State){
        case STATE_OFF:
            break;
        case STATE_INIT:
            output.pump_duty_cycle = PUMP_MIN_DUTY_CYCLE;
            break;
        case STATE_RUNNING:
            output.pump_duty_cycle = pump_duty(input->temperature);
            output.fan_duty_cycle = fan_duty(input->temperature);
            break;
        case STATE_WARNING:
            output.pump_duty_cycle = PUMP_MAX_DUTY_CYCLE;
            output.fan_duty_cycle  = FAN_MAX_DUTY_CYCLE;
            if(input->temperature > TEMP_DERATE_C){
                derate = true;
            } else if (input->temperature <= TEMP_DERATE_CLEAR_C){
                derate = false;
            }
            output.derate = derate;
            break;
        case STATE_COOLDOWN:
            if (input->temperature <= TEMP_COOLDOWN){
                output.pump_duty_cycle = PUMP_MIN_DUTY_CYCLE;
            } else {
                output.pump_duty_cycle = pump_duty(input->temperature);
            }
            output.fan_duty_cycle  = fan_duty(input->temperature);
            break;
        case STATE_ERROR:
            output.derate = true; // Always derate
            if (input->temperature >= TEMP_CRITICAL_C){
                output.shutdown = true;
            }

            if (current_errors & ERROR_TEMP_CRITICAL | current_errors & ERROR_TEMP_OUT_OF_RANGE){
                output.pump_duty_cycle  = PUMP_MAX_DUTY_CYCLE;
                output.fan_duty_cycle   = FAN_MAX_DUTY_CYCLE;
            } else if (current_errors & ERROR_COOLANT_LOW){
                output.shutdown = true;
                if(state_time_spent_ms < LOW_COOLANT_RUNTIME_MS){
                    output.pump_duty_cycle  = PUMP_MIN_DUTY_CYCLE;
                } else{
                    output.pump_duty_cycle  = 0; // Turn pump off
                }
                output.fan_duty_cycle = FAN_MAX_DUTY_CYCLE;
            }
            break;

        default:
            break;

    }
    return output;
}

/* In a real system, this would run continously in a thread to monitor the input, and generate appropriate output*/
cooling_Outputs_t cooling_scan(const cooling_Inputs_t *input){
    state_time_spent_ms += CLOCK_CYCLE_100_MS;
    event_generator(input);
    return output_generator(input);
}

/* Helps with pritning the state names for demonstration */
const char* state_name(cooling_States_t s){
    switch(s){
        case STATE_OFF:         return "OFF";
        case STATE_INIT:        return "INIT";
        case STATE_RUNNING:     return "RUNNING";
        case STATE_WARNING:     return "WARNING";
        case STATE_COOLDOWN:    return "COOLDOWN";
        case STATE_ERROR:       return "ERROR";
        default:                return "UNKNOWN";
    }
}