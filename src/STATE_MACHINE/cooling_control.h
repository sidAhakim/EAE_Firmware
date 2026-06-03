#ifndef COOLING_CONTROL_H
#define COOLING_CONTROL_H


#include <stdbool.h>
#include <stdint.h>

/* Clock cycle */
#define CLOCK_CYCLE_100_MS      100


/*System times*/
#define INIT_T_MS               2000    // When in INIT, wait 2 seconds before starting the system
#define COOLDOWN_T_MS           60000   // When in cooldown, wait for a max of 1 minute before turning off system
#define LOW_COOLANT_RUNTIME_MS  30000   // When coolant is low, run pump for a max of 30s before turning off

/* Temparature sensor detection range. Error if value outside this range. Values taken from datasheet */
#define TEMP_SEN_MIN_C          (-20.0f)
#define TEMP_SEN_MAX_C          160.0f

/* Coolant temparature thresholds */
#define TEMP_WARNING_C          70.0f
#define TEMP_WARNING_CLEAR_C    67.0f
#define TEMP_DERATE_C           75.0f   
#define TEMP_DERATE_CLEAR_C     72.0f
#define TEMP_CRITICAL_C         80.0f
#define TEMP_COOLDOWN           50.0f   // Cooldown threshold

/* Pump. Speed ranges from 30 to 100% 
 * Here I assueme that they are both working with PWM. But later in 7.1, 
 * I upgrade the pump communication to CAN 
*/
#define PUMP_MIN_DUTY_CYCLE         22  // Pump does not turn off completely while working // .22*4600 roughly comes to pump minimum
#define PUMP_MAX_DUTY_CYCLE         100
#define PUMP_MAX_DUTY_CYCLE_TEMP    60.0f // If system temparature reaches above 60C, operate at max capacity
#define PUMP_MIN_DUTY_CYCLE_TEMP    20.0f // If system temparature reaches below 20C, operate minimally

/* Radiator Fan. Speed ranges from 0 to 100% */
#define FAN_MIN_DUTY_CYCLE          0
#define FAN_MAX_DUTY_CYCLE          100
#define FAN_MAX_DUTY_CYCLE_TEMP     60.0f // If system temparature reaches above 60C, operate at max capacity
#define FAN_MIN_DUTY_CYCLE_TEMP     20.0f // If system temparature reaches below 20C, turn off the fan

/* State machine States*/
typedef enum{
    STATE_OFF = 0,                      /* Ignition off */
    STATE_INIT,                         /* Ignition on, prepare for operation, reset on fault*/
    STATE_RUNNING,                      /* Normal operation, coolant within safe range */
    STATE_WARNING,                      /* Coolant hot, warn user, derate if needed */
    STATE_COOLDOWN,                     /* Ignition off , coolant still hot*/
    STATE_ERROR,                        /* If facing a fault, reset*/
    STATE_COUNT
}cooling_States_t;

/* State machine events */
typedef enum{
    EVT_IGNITION_ON,
    EVT_START_OPERATION,
    EVT_COOLANT_HOT,
    EVT_COOLANT_COOL,
    EVT_IGNITION_OFF,
    EVT_FAULT,
    EVT_RESET
} cooling_Events_t;

/* Error codes 
* Stored as a bitmask so that it is easily updateable.
* Multiple bits can be set at the same time
*/
typedef enum{
    ERROR_NONE = 0,
    ERROR_COOLANT_LOW = 1<<0,
    ERROR_TEMP_CRITICAL = 1<<1,
    ERROR_TEMP_OUT_OF_RANGE = 1<<2
}error_t;

/* System Inputs */
typedef struct{
    bool  ignition; 
    bool  level_ok;                         // True if coolant below sensor level
    float temperature; 
}cooling_Inputs_t;

/* System Outputs */
typedef struct{
    uint8_t pump_duty_cycle;                /*Pump speed control*/
    uint8_t fan_duty_cycle;                 /*Radiator fan speed control*/
    bool derate;                            /*Derate dc-dc and inverter*/
    bool shutdown;                          /*Stop dc-dc and inverter*/
    uint16_t errors;                        /*Error codes, can hold MAXIMUM 16 different errors*/
    cooling_States_t state;                 /*Current State*/
}cooling_Outputs_t;


/* Function definitions */
uint8_t sys_init(void);
cooling_Outputs_t cooling_scan(const cooling_Inputs_t *input);
const char* state_name(cooling_States_t s);  

#endif // COOLING_CONTROL_H