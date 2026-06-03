#ifndef CAN_H
#define CAN_H

#include <stdint.h>
#include <stdbool.h>
#include "cooling_control.h"

#define BUS_SIZE                    32      // The simulated CAN Bus can hold up to 32 messages
#define MAX_NODES                   5       // This CAN setup can support a maximum of 5 nodes           

/* This setup has 3 CAN nodes */
#define CAN_ADDR_PUMP               0x50
#define CAN_ADDR_DISPLAY            0x40
#define CAN_ADDR_DEVICE             0x30

/* Types of messages passed in this simulation:
 * In real J1939, the 29-bit CAN identifier is structured as:
 * - 3 bits Priority
 * - 1 bit Reserved
 * - 1 bit Data Page
 * - 8 bits PDU Format
 * - 8 bits PDU Specific
 * - 8 bits Source Address
 *
 * Here, I simplify all that by using arbitrary 16-bit message IDs.
 */
#define PGN_PUMP_SPEED_CMD          0xFFF2
#define PGN_PUMP_STATUS_CMD         0xFFF1
#define PGN_DISPLAY_OUT_CMD         0xFFE1

/* Values taken from datasheet when running with 24V */
#define PUMP_RPM_MIN                1000  
#define PUMP_RPM_MAX                4600

typedef struct {
   uint8_t dummy; // This is a dummy struct that can hold the CAN device identifier from the devicetree (Zephyr) or device bindings
}device_t;

/* J1939 Style CAN frame */
typedef struct{
    uint8_t flags;          // The flags are a nice to have idea that I got from https://docs.zephyrproject.org/latest/hardware/peripherals/can/controller.html. 
    uint16_t id;            // 16 bit While J1939 uses a complex Message ID that is 29 bit (extended) //
    uint8_t data[8];        // J1939 standard payload size 8 bytes
    uint8_t dlc;            // Data length code, tells how many bytes does this frame contain, 0-8 typical
}can_frame_t;


typedef struct{
    uint8_t flags;
    uint32_t target_id;    
    uint32_t mask;          // Masks the bits to match
}can_filter_t;

/*This is also unused in this simulation but here for when real system needs to configured */
typedef struct {
    int baud_rate;
    int sampling_point; //permille
}timing_t; 

// Node structure
typedef struct{
    can_frame_t rx[BUS_SIZE];
    int head;
    int tail;
    int count;
    can_filter_t filter;
}can_node_t;


// Not all the functions are developed in this simulation as not needed
void can_init(void);
bool can_register_node(can_node_t *node);
int can_send(device_t *dev, can_node_t *sender, const can_frame_t *frame);
int can_calc_timing(timing_t *timing);
int can_set_timing(timing_t *timing);
int can_stop(device_t *dev); //CAN needs to be stopped before timing changes
int can_start(device_t *dev); 
int can_receive(device_t *dev, can_node_t *node, can_frame_t *out);
uint16_t duty_to_rpm(uint8_t duty);
int send_pump_speed(device_t *dev, can_node_t *sender, uint16_t rpm);
int send_pump_status(device_t *dev, can_node_t *sender, uint16_t rpm, bool status_ok);
bool recv_pump_status(device_t *dev, can_node_t *node, uint16_t *reported_rpm, uint8_t *flags, can_frame_t *out);
int send_result_to_display(device_t *dev, can_node_t *sender, float display_temp, uint16_t display_pump_rpm, const cooling_Outputs_t *out);

#endif // CAN_H