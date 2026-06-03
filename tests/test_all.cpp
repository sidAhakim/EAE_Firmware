extern "C" {
    #include "pid.h"
    #include "can.h"
    #include "cooling_control.h"
}

#include <gtest/gtest.h>

TEST(Pid, ZeroOutputZeroErr) {
    PID_controller_t p;
    PID_init(&p, 1.0f, 1.0f, 1.0f, 0.0f, 100.0f); // PID_controller_t, kp, ki, kd, min, max
    EXPECT_FLOAT_EQ(PID_update(&p, 35.0f, 35.0f, 0.1f), 0.0f); // (PID_controller_t, setpoint, measurement, dt). fucntion compares actual_output vs expected_output
}