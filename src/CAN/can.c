/*The bus will be a circular buffer, can_send() puts the message at the head, can_receive() reads from the tail.
 * In this example, sending an receiving is a polling process, but in a real 
 * Canbus, I would use interrupt based signalling, copy data interrupt -> thread using an interrput safe method,
 * and do heavier processing in the thread context 
*/

#include "can.h"
#include "cooling_control.h"
#include <stdbool.h>

static can_node_t *nodes[MAX_NODES];
static int node_count       = 0;

void can_init(void){
    node_count              = 0 ;
}

bool can_register_node(can_node_t *node){
    if (node_count >= MAX_NODES){
        return false;
    }
    node->head              = 0;
    node->tail              = 0;
    node->count             = 0;

    // Default filter setup: accept all messages until can_set_filter is explicitly called
    node->filter.target_id  = 0;
    node->filter.mask       = 0;

    nodes[node_count]       = node;
    node_count++;
    return true;
}

bool can_set_filter(can_node_t *node, uint32_t id, uint32_t mask){
    node->filter.target_id  = id;
    node->filter.mask       = mask;
    return true;
}

static bool filter_match(can_filter_t *filter, uint32_t id){
    if((id & filter->mask) == (filter->target_id & filter->mask)){
        return true;
    } else {
        return false;
    }
}

/*Can drivers*/
int can_send(device_t *dev, can_node_t *sender, const can_frame_t *frame){
    int delivery_count = 0;
    int matched_nodes  = 0;
    
    for (int i = 0; i < node_count; i++){
        can_node_t *node        = nodes[i];

        // Skip the sender node
        if (node == sender) {
            continue;
        }

        // Check if the message being sent matches the accepted messages of the node, dont send if it does not
        if (!filter_match(&node->filter, frame->id)){
            continue;
        }

        matched_nodes++;

        if (node->count >= BUS_SIZE){
            continue;
        }

        node->rx[node->head]    = *frame;
        node->head              = (node->head+1) % BUS_SIZE; // Wrap around
        node->count++;
        delivery_count++; 
    }

    if (matched_nodes > 0 && delivery_count == 0) {
        return -1; 
    }

    return 0;
}

int can_receive(device_t *dev, can_node_t *node, can_frame_t *out){
    if(node->count == 0){
        return -1;
    }

    *out                        = node->rx[node->tail];
    node->tail                  = (node->tail + 1) % BUS_SIZE;
    node->count--; 
    return 0;
}

/*Helper function to convert PUMP speed duty cycle (state machine's output)
 * to RPM values to be sent over CAN to the motor
 * rpm = rpm_min +
 *         ((duty - duty_min) * (rpm_max - rpm_min)) /
 *          (duty_max - duty_min)
 * Note: For this specific implementation, duty_min is assumed 0 and duty_max is 100.
*/

uint16_t duty_to_rpm(uint8_t duty){
    if (duty == 0) return 0;
    float rpm = ((duty/100.0f) * (PUMP_RPM_MAX));
    if (rpm < PUMP_RPM_MIN) rpm = PUMP_RPM_MIN;
    if (rpm > PUMP_RPM_MAX) rpm = PUMP_RPM_MAX;
    return (uint16_t) (rpm + 0.5f); // To account for the decimal value 
}


/*
 * Simualted communicaiton over CAN
 * 1. Controller -> Pump    - Setting motor speed
 * 2. Pump -> Controller    - Status (current speed, faults)
 * 3. Controller            - Receiving status message from pump
 * 4. Controller -> Display - Show system metrics on the display 
*/ 

int send_pump_speed(device_t *dev, can_node_t *sender, uint16_t rpm){
    can_frame_t frame   = {0};
    frame.flags         = 0; 
    frame.id            = PGN_PUMP_SPEED_CMD;
    frame.dlc           = 8;
    frame.data[0]       = (uint8_t) (rpm & 0xFF);
    frame.data[1]       = (uint8_t) ((rpm>>8) & 0xFF);

    can_send(dev, sender, &frame);
    return 0;
}

int send_pump_status(device_t *dev, can_node_t *sender, uint16_t rpm, bool status_ok){
    can_frame_t frame   = {0};
    frame.flags         = 0; 
    frame.id            = PGN_PUMP_STATUS_CMD;
    frame.dlc           = 8;
    frame.data[0]       = (uint8_t) (rpm & 0xFF);
    frame.data[1]       = (uint8_t) ((rpm>>8) & 0xFF);
    frame.data[2]       = status_ok? 0x01 : 0;

    can_send(dev, sender, &frame);
    return 0;
}

bool recv_pump_status(device_t *dev, can_node_t *node, uint16_t *reported_rpm, uint8_t *flags, can_frame_t *out){
    if (can_receive(dev, node, out) != 0)
        return false;
    if (out->id != PGN_PUMP_STATUS_CMD)
        return false;

    *reported_rpm       = (uint16_t)(out->data[0] | (out->data[1] << 8));
    *flags              = out->data[2];
    return true;
}

int send_result_to_display(device_t *dev, can_node_t *sender, float display_temp, uint16_t display_pump_rpm, const cooling_Outputs_t *out){
    can_frame_t frame               = {0};
    frame.id                        = PGN_DISPLAY_OUT_CMD;
    frame.dlc                       = 8;
    int16_t     int_display_temp    = (int16_t) (display_temp * 10.0f);                         // Converting floating point temp to int (for example 25.7 becomes 257)
    frame.data[0]                   = (uint8_t) (int_display_temp & 0xFF);
    frame.data[1]                   = (uint8_t) ((int_display_temp>>8) & 0xFF);
    frame.data[2]                   = (uint8_t) (display_pump_rpm & 0xFF);
    frame.data[3]                   = (uint8_t) ((display_pump_rpm>>8) & 0xFF);
    frame.data[4]                   = out->fan_duty_cycle;
    frame.data[5]                   = ((uint8_t)out->state & 0x3F) | 
                                      (out->derate ? 0x40 : 0) | 
                                      (out->shutdown ? 0x80 : 0);                               // First 6 bits - the state, 7th bit - derate or not, 8th bit - shutdown requested or not 
    frame.data[6]                   = (uint8_t) (out->errors & 0xFF);
    frame.data[7]                   = (uint8_t) ((out->errors >> 8) & 0xFF);

    can_send(dev, sender, &frame);
    return 0;
}