// Author: Francis Le Blanc
// telemetry.cpp
// Periodic CAN telemetry transmitter for the ESP32 control node.
//
// This module schedules and sends status/telemetry frames from the control
// node to the PC interface at fixed update intervals using the current
// contents of live_data.

#include <Arduino.h>
#include "telemetry.h"
#include "can_control.h"
#include "can_protocol.h"
#include "system_data.h"

// Last transmit timestamps for periodic status/telemetry scheduling
static uint32_t s_last_status_ms = 0;
static uint32_t s_last_telemA_ms = 0;
static uint32_t s_last_telemB_ms = 0;

// Telemetry transmission frequency
static constexpr uint32_t STATUS_PERIOD_MS = 200;  // 5 Hz
static constexpr uint32_t TELEM_A_PERIOD_MS = 200; // 5 Hz
static constexpr uint32_t TELEM_B_PERIOD_MS = 200; // 5 Hz

// Initialize the periodic telemetry schedule so all frames begin from a common start time.
void telemetry_init()
{
    uint32_t now = millis();
    s_last_status_ms = now;
    s_last_telemA_ms = now;
    s_last_telemB_ms = now;
}

// Periodically pack and transmit control-node status/telemetry frames to the PC interface.
void telemetry_update()
{
    uint32_t now = millis();

    if (now - s_last_status_ms >= STATUS_PERIOD_MS)
    {
        s_last_status_ms = now;
        twai_message_t m;
        pack_ctrl_status(m, live_data);
        (void)can_send_message(m, 5);
    }

    if (now - s_last_telemA_ms >= TELEM_A_PERIOD_MS)
    {
        s_last_telemA_ms = now;
        twai_message_t m;
        pack_ctrl_telem_a(m, live_data);
        (void)can_send_message(m, 5);
    }

    if (now - s_last_telemB_ms >= TELEM_B_PERIOD_MS)
    {
        s_last_telemB_ms = now;
        twai_message_t m;
        pack_ctrl_telem_b(m, live_data);
        (void)can_send_message(m, 5);
    }
}